#include "cabot_dnn_controller/dnn_controller.hpp"

#include <filesystem>
#include <fstream>
#include <cstdio>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <iomanip>
#include <locale>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <opencv2/imgproc.hpp>
#include <opencv2/core.hpp>
#if __has_include(<cv_bridge/cv_bridge.hpp>)
  #include <cv_bridge/cv_bridge.hpp>
#elif __has_include(<cv_bridge/cv_bridge.h>)
  #include <cv_bridge/cv_bridge.h>
#else
  #error "cv_bridge header not found: expected cv_bridge/cv_bridge.hpp or cv_bridge/cv_bridge.h"
#endif
#include <NvInferPlugin.h>
#include <yaml-cpp/yaml.h>

#include "cabot_dnn_controller/classify_utils.hpp"
#include "cabot_dnn_controller/dnn_controller_constants.hpp"
#include "cabot_dnn_controller/tensorrt_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace cabot_dnn_controller
{

namespace
{

constexpr double kVisualizationRangeMeters = 10.0;
// Predicted actions are spaced at 5 Hz, independent of input augmentation.
constexpr double kActionStepSeconds = 1.0 / 5.0;
constexpr float kCabot3K4BodyLength = 0.36f;
constexpr float kCabot3K4BodyWidth = 0.24f;

using cabot_dnn_controller::dnn_controller_constants::ActionMode;

using cabot_dnn_controller::dnn_controller_constants::kScanLength;
using cabot_dnn_controller::dnn_controller_constants::kPeopleDim;
using cabot_dnn_controller::dnn_controller_constants::kPeopleDimWithVelocity;

using cabot_dnn_controller::dnn_controller_constants::kVMin;
using cabot_dnn_controller::dnn_controller_constants::kVMax;
using cabot_dnn_controller::dnn_controller_constants::kWMin;
using cabot_dnn_controller::dnn_controller_constants::kWMax;

using cabot_dnn_controller::dnn_controller_constants::kInputOdomName;
using cabot_dnn_controller::dnn_controller_constants::kInputPlanName;
using cabot_dnn_controller::dnn_controller_constants::kInputScanName;
using cabot_dnn_controller::dnn_controller_constants::kInputOffsetSignName;
using cabot_dnn_controller::dnn_controller_constants::kInputPeopleName;
using cabot_dnn_controller::dnn_controller_constants::kOutputCmdName;
using cabot_dnn_controller::dnn_controller_constants::kOutputVLogitsName;
using cabot_dnn_controller::dnn_controller_constants::kOutputWLogitsName;
using cabot_dnn_controller::dnn_controller_constants::kOutputPeopleAttentionName;
using cabot_dnn_controller::dnn_controller_constants::kOutputRobotPeopleAttentionName;

constexpr char kFootprintPublisherNodeName[] = "/footprint_publisher";

std::string commandAccelerationDiagnostic(
  const std_msgs::msg::Header & header, const std::string & controller,
  const std::array<double, 2> & normalized, const std::array<double, 2> & physical,
  const CommandAccelerationLimiter::Result & limited,
  const std::array<double, 2> & acceleration, const char * reset_reason)
{
  std::ostringstream json;
  json.imbue(std::locale::classic());
  json << std::setprecision(17) << std::boolalpha
       << "{\"header\":{\"stamp\":{\"sec\":" << header.stamp.sec
       << ",\"nanosec\":" << header.stamp.nanosec
       << "},\"frame_id\":" << std::quoted(header.frame_id) << "}"
       << ",\"controller\":" << std::quoted(controller)
       << ",\"normalized_linear\":" << normalized[0]
       << ",\"normalized_angular\":" << normalized[1]
       << ",\"physical_linear\":" << physical[0]
       << ",\"physical_angular\":" << physical[1]
       << ",\"limited_linear\":" << limited.linear
       << ",\"limited_angular\":" << limited.angular
       << ",\"dt\":" << limited.dt
       << ",\"max_linear_acceleration\":" << acceleration[0]
       << ",\"max_angular_acceleration\":" << acceleration[1]
       << ",\"limited\":" << limited.limited
       << ",\"reset\":" << limited.reset
       << ",\"reset_reason\":" << std::quoted(reset_reason) << "}";
  return json.str();
}

void initTensorRTPluginsOnce(nvinfer1::ILogger & logger)
{
  static std::once_flag init_flag;
  static bool initialized = false;

  std::call_once(init_flag, [&]() {
    // Required for TensorRT builtin plugins
    initialized = initLibNvInferPlugins(&logger, "");
  });

  if (!initialized) {
    throw std::runtime_error("Failed to initialize TensorRT plugins");
  }
}

bool hasIOTensor(const nvinfer1::ICudaEngine & engine, const char * tensor_name)
{
  for (int i = 0; i < engine.getNbIOTensors(); ++i) {
    if (std::string(engine.getIOTensorName(i)) == tensor_name) {
      return true;
    }
  }
  return false;
}

}  // namespace

void DnnController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  if (!node_) {
    throw std::runtime_error("Failed to lock node in DnnController::configure");
  }
  name_ = std::move(name);
  logger_ = node_->get_logger();
  clock_ = node_->get_clock();
  tf_ = tf;
  costmap_ros_ = costmap_ros;

  const std::string prefix = name_ + ".";
  node_->declare_parameter<std::string>(prefix + "trt_model", "");
  node_->get_parameter(prefix + "trt_model", trt_model_);
  node_->declare_parameter<double>(prefix + "max_linear_vel", 1.0);
  node_->get_parameter(prefix + "max_linear_vel", max_linear_vel_);
  node_->declare_parameter<double>(prefix + "max_angular_vel", 1.0);
  node_->get_parameter(prefix + "max_angular_vel", max_angular_vel_);
  node_->declare_parameter<double>(prefix + "max_linear_acceleration", 1.0);
  node_->get_parameter(prefix + "max_linear_acceleration", max_linear_acceleration_);
  node_->declare_parameter<double>(prefix + "max_angular_acceleration", 3.5);
  node_->get_parameter(prefix + "max_angular_acceleration", max_angular_acceleration_);
  if (!std::isfinite(max_linear_acceleration_) || max_linear_acceleration_ <= 0.0 ||
    !std::isfinite(max_angular_acceleration_) || max_angular_acceleration_ <= 0.0)
  {
    throw std::runtime_error("Command acceleration limits must be finite and positive");
  }
  const auto frequency = node_->get_parameter("controller_frequency").as_double();
  if (!std::isfinite(frequency) || frequency <= 0.0) {
    throw std::runtime_error("controller_frequency must be finite and positive");
  }
  control_period_ns_ = rclcpp::Duration::from_seconds(1.0 / frequency).nanoseconds();
  node_->declare_parameter<double>(prefix + "transform_tolerance", 0.1);
  node_->get_parameter(prefix + "transform_tolerance", transform_tolerance_);
  if (!std::isfinite(transform_tolerance_) || transform_tolerance_ <= 0.0) {
    throw std::runtime_error("transform_tolerance must be finite and positive");
  }
  node_->declare_parameter<std::string>(prefix + "base_link_frame", "");
  node_->get_parameter(prefix + "base_link_frame", base_link_frame_);
  node_->declare_parameter<std::string>(prefix + "map_frame", "");
  node_->get_parameter(prefix + "map_frame", map_frame_);
  node_->declare_parameter<std::string>(prefix + "scan_frame", "");
  node_->get_parameter(prefix + "scan_frame", scan_frame_);
  node_->declare_parameter<std::string>(prefix + "odom_topic", "");
  node_->get_parameter(prefix + "odom_topic", odom_topic_);
  node_->declare_parameter<std::string>(prefix + "scan_topic", "");
  node_->get_parameter(prefix + "scan_topic", scan_topic_);
  node_->declare_parameter<std::string>(prefix + "people_topic", "people");
  node_->get_parameter(prefix + "people_topic", people_topic_);
  node_->declare_parameter<std::string>(prefix + "debug_image_topic", "");
  node_->get_parameter(prefix + "debug_image_topic", debug_image_topic_);
  node_->declare_parameter<std::string>(
    prefix + "people_attention_topic", "debug/people_attention");
  node_->get_parameter(prefix + "people_attention_topic", people_attention_topic_);
  node_->declare_parameter<std::string>(
    prefix + "robot_people_attention_topic", "debug/robot_people_attention");
  node_->get_parameter(prefix + "robot_people_attention_topic", robot_people_attention_topic_);

  if (!trt_model_.empty()) {
    const std::filesystem::path model_path(trt_model_);
    if (!std::filesystem::exists(model_path)) {
      throw std::runtime_error("TensorRT model file not found: " + trt_model_);
    }

    const std::filesystem::path config_path = model_path.parent_path() / "config.yaml";
    if (!std::filesystem::exists(config_path)) {
      throw std::runtime_error("Model config file not found: " + config_path.string());
    }
    const YAML::Node config = YAML::LoadFile(config_path.string());
    action_length_ = tensorrt_utils::readActionLength(config["action"]);
    odom_length_ = config["odom_encoder"]["odom_length"].as<int>();
    plan_length_ = config["plan_encoder"]["plan_length"].as<int>();
    if (odom_length_ <= 0 || plan_length_ <= 0) {
      throw std::runtime_error("odom_length and plan_length must be positive");
    }
    people_encoder_enabled_ = false;
    input_velocity_ = false;
    num_people_ = 0;
    people_history_length_ = 0;
    people_dim_ = kPeopleDim;
    presence_index_ = kPeopleDim - 1;
    num_attention_heads_ = 0;
    const YAML::Node people_config = config["people_encoder"];
    if (people_config && people_config["enabled"]) {
      people_encoder_enabled_ = people_config["enabled"].as<bool>();
    }
    if (people_encoder_enabled_) {
      if (people_config["input_velocity"]) {
        input_velocity_ = people_config["input_velocity"].as<bool>();
      }
      people_dim_ = input_velocity_ ?
        kPeopleDimWithVelocity : kPeopleDim;
      presence_index_ = people_dim_ - 1;
      if (!people_config["num_people"]) {
        throw std::runtime_error("people_encoder.num_people is required when people_encoder is enabled");
      }
      num_people_ = people_config["num_people"].as<int>();
      if (num_people_ <= 0) {
        throw std::runtime_error("people_encoder.num_people must be > 0");
      }
      if (!people_config["history_length"]) {
        throw std::runtime_error("people_encoder.history_length is required when people_encoder is enabled");
      }
      people_history_length_ = people_config["history_length"].as<int>();
      if (people_history_length_ <= 0) {
        throw std::runtime_error("people_encoder.history_length must be > 0");
      }
      num_attention_heads_ = people_config["num_attention_heads"].as<int>();
      if (num_attention_heads_ <= 0) {
        throw std::runtime_error("people_encoder.num_attention_heads must be > 0");
      }
    }
    std::string action_mode_str = config["action"]["mode"].as<std::string>();
    if (action_mode_str == "reg") {
      action_mode_ = ActionMode::kReg;
    } else if (action_mode_str == "cls") {
      action_mode_ = ActionMode::kCls;
    } else if (action_mode_str == "cls-reg") {
      action_mode_ = ActionMode::kClsReg;
    } else if (action_mode_str == "mdn-reg") {
      action_mode_ = ActionMode::kMdnReg;
    } else {
      throw std::runtime_error("Invalid action mode: " + action_mode_str);
    }
    if ((action_mode_ == ActionMode::kCls) || (action_mode_ == ActionMode::kClsReg)) {
      v_num_bins_ = config["action"]["v_num_bins"].as<int>();
      w_num_bins_ = config["action"]["w_num_bins"].as<int>();
    }

    std::ifstream ifs(trt_model_, std::ios::binary);
    if (!ifs) {
      throw std::runtime_error("Failed to open TensorRT model file: " + trt_model_);
    }
    std::vector<char> trt_engine_data((std::istreambuf_iterator<char>(ifs)), {});
    if (trt_engine_data.empty()) {
      throw std::runtime_error("TensorRT model file is empty: " + trt_model_);
    }
    trt_logger_ = std::make_unique<TrtLogger>(logger_);
    // Required before deserializing engines that contain TensorRT plugins
    initTensorRTPluginsOnce(*trt_logger_);
    trt_runtime_.reset(nvinfer1::createInferRuntime(*trt_logger_));
    if (!trt_runtime_) {
      throw std::runtime_error("Failed to create TensorRT runtime");
    }
    trt_engine_.reset(trt_runtime_->deserializeCudaEngine(trt_engine_data.data(), trt_engine_data.size()));
    if (!trt_engine_) {
      throw std::runtime_error("Failed to deserialize TensorRT engine: " + trt_model_);
    }
    RCLCPP_INFO(logger_, "Loaded TensorRT engine: %s (%zu bytes, %d io tensors)",
      trt_model_.c_str(), trt_engine_data.size(), trt_engine_->getNbIOTensors());
    const bool engine_has_people = hasIOTensor(*trt_engine_, kInputPeopleName);
    if (people_encoder_enabled_ != engine_has_people) {
      throw std::runtime_error(
              people_encoder_enabled_ ?
              "people_encoder is enabled, but TensorRT engine has no people input" :
              "TensorRT engine has a people input, but people_encoder is disabled");
    }
    if (people_encoder_enabled_ &&
      (!hasIOTensor(*trt_engine_, kOutputPeopleAttentionName) ||
      !hasIOTensor(*trt_engine_, kOutputRobotPeopleAttentionName)))
    {
      throw std::runtime_error(
              "TensorRT engine has no attention outputs; re-export it with export_tensorrt.py");
    }

    trt_context_.reset(trt_engine_->createExecutionContext());
    if (!trt_context_) {
      throw std::runtime_error("Failed to create TensorRT execution context");
    }

    CUDA_CHECK(cudaStreamCreate(&trt_stream_));

    bool input_shapes_set =
      trt_context_->setInputShape(kInputOdomName, nvinfer1::Dims3{1, odom_length_, 2}) &&
      trt_context_->setInputShape(kInputPlanName, nvinfer1::Dims3{1, plan_length_, 2}) &&
      trt_context_->setInputShape(kInputScanName, nvinfer1::Dims2{1, kScanLength}) &&
      trt_context_->setInputShape(kInputOffsetSignName, nvinfer1::Dims2{1, 1});
    if (people_encoder_enabled_) {
      input_shapes_set = input_shapes_set &&
        trt_context_->setInputShape(
          kInputPeopleName,
          nvinfer1::Dims4{1, num_people_, people_history_length_, people_dim_});
    }
    if (!input_shapes_set) {
      throw std::runtime_error("Failed to set TensorRT input shapes");
    }
    if (people_encoder_enabled_) {
      const nvinfer1::Dims people_dims =
        trt_context_->getTensorShape(kInputPeopleName);
      if (people_dims.nbDims != 4 || people_dims.d[0] != 1 ||
        people_dims.d[1] != num_people_ ||
        people_dims.d[2] != people_history_length_ ||
        people_dims.d[3] != people_dim_)
      {
        throw std::runtime_error(
                "TensorRT people input shape does not match model config");
      }
    }

    tensorrt_utils::validateActionOutputShapes(
      trt_context_->getTensorShape(kOutputCmdName),
      trt_context_->getTensorShape(kOutputVLogitsName),
      trt_context_->getTensorShape(kOutputWLogitsName),
      config["action"], action_mode_, action_length_);

    auto allocTensor = [&](const char * name) -> void * {
      const nvinfer1::Dims dims = trt_context_->getTensorShape(name);
      const nvinfer1::DataType dt = trt_engine_->getTensorDataType(name);
      const size_t nbytes = tensorrt_utils::bytesFor(dims, dt);
      void * ptr = nullptr;
      cudaError_t status = cudaMalloc(&ptr, nbytes);
      if (status != cudaSuccess) {
        RCLCPP_ERROR(logger_, "cudaMalloc failed for %s: %s", name, cudaGetErrorString(status));
        std::fprintf(stderr, "[dnn_controller] cudaMalloc failed for %s: %s\n", name, cudaGetErrorString(status));
        std::fflush(stderr);
        ptr = nullptr;
      } else {
        RCLCPP_INFO(logger_, "Allocated %s: shape=[%d dims], bytes=%zu", name, dims.nbDims, nbytes);
      }
      return ptr;
    };

    d_odom_ = allocTensor(kInputOdomName);
    d_plan_ = allocTensor(kInputPlanName);
    d_scan_ = allocTensor(kInputScanName);
    d_offset_sign_ = allocTensor(kInputOffsetSignName);
    if (people_encoder_enabled_) {
      d_people_ = allocTensor(kInputPeopleName);
    }
    d_cmd_  = allocTensor(kOutputCmdName);
    d_v_logits_  = allocTensor(kOutputVLogitsName);
    d_w_logits_  = allocTensor(kOutputWLogitsName);
    if (people_encoder_enabled_) {
      d_people_attention_ = allocTensor(kOutputPeopleAttentionName);
      d_robot_people_attention_ = allocTensor(kOutputRobotPeopleAttentionName);
    }

    bool tensor_addresses_set =
      trt_context_->setTensorAddress(kInputOdomName, d_odom_) &&
      trt_context_->setTensorAddress(kInputPlanName, d_plan_) &&
      trt_context_->setTensorAddress(kInputScanName, d_scan_) &&
      trt_context_->setTensorAddress(kInputOffsetSignName, d_offset_sign_) &&
      trt_context_->setTensorAddress(kOutputCmdName, d_cmd_) &&
      trt_context_->setTensorAddress(kOutputVLogitsName, d_v_logits_) &&
      trt_context_->setTensorAddress(kOutputWLogitsName, d_w_logits_);
    if (people_encoder_enabled_) {
      tensor_addresses_set = tensor_addresses_set &&
        trt_context_->setTensorAddress(kInputPeopleName, d_people_) &&
        trt_context_->setTensorAddress(kOutputPeopleAttentionName, d_people_attention_) &&
        trt_context_->setTensorAddress(kOutputRobotPeopleAttentionName, d_robot_people_attention_);
    }
    if (!tensor_addresses_set) {
      throw std::runtime_error("Failed to set TensorRT tensor addresses");
    }

    trt_ready_ = true;
    RCLCPP_INFO(logger_, "TensorRT engine is ready (action_length=%d)", action_length_);
  } else {
    trt_ready_ = false;
    RCLCPP_WARN(logger_, "trt_model is empty; skipping TensorRT engine load");
  }

  offset_sign_.store(0.0f);
  if (trt_ready_) {
    offset_sign_client_ =
      std::make_shared<rclcpp::AsyncParametersClient>(node_, kFootprintPublisherNodeName);
    offset_sign_event_handler_ =
      std::make_shared<rclcpp::ParameterEventHandler>(node_);
    offset_sign_callback_handle_ = offset_sign_event_handler_->add_parameter_callback(
      kInputOffsetSignName,
      [this](const rclcpp::Parameter & parameter) {
        offset_sign_.store(static_cast<float>(parameter.as_double()));
      },
      kFootprintPublisherNodeName);
    const auto request_offset_sign = [this]() {
      if (!offset_sign_client_->service_is_ready()) {
        return;
      }
      offset_sign_request_timer_->cancel();
      offset_sign_client_->get_parameters(
        {kInputOffsetSignName},
        [this](std::shared_future<std::vector<rclcpp::Parameter>> future) {
          const float value = static_cast<float>(future.get().front().as_double());
          float expected = 0.0f;
          // Do not overwrite a newer value received from a parameter event.
          offset_sign_.compare_exchange_strong(expected, value);
        });
    };
    offset_sign_request_timer_ = node_->create_wall_timer(
      std::chrono::milliseconds(100), request_offset_sign);
    request_offset_sign();
  }

  auto scan_qos = rclcpp::SensorDataQoS();
  // A control cycle only needs the newest scan.  Keeping SensorDataQoS's default
  // history depth lets the controller drain obsolete scans after a load spike.
  scan_qos.keep_last(1);
  scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(scan_topic_, scan_qos,
    std::bind(&DnnController::scanCallback, this, std::placeholders::_1));
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(odom_topic_, rclcpp::SensorDataQoS(),
    std::bind(&DnnController::odomCallback, this, std::placeholders::_1));
  if (people_encoder_enabled_) {
    people_sub_ = node_->create_subscription<people_msgs::msg::People>(
      people_topic_, rclcpp::SensorDataQoS(),
      std::bind(&DnnController::peopleCallback, this, std::placeholders::_1));
  }
  debug_image_pub_ = node_->create_publisher<sensor_msgs::msg::Image>(debug_image_topic_, rclcpp::SystemDefaultsQoS());
  follow_path_status_sub_ = node_->create_subscription<action_msgs::msg::GoalStatusArray>(
    "follow_path/_action/status", rclcpp::QoS(1).reliable().transient_local(),
    std::bind(&DnnController::followPathStatusCallback, this, std::placeholders::_1));
  if (people_encoder_enabled_) {
    people_attention_pub_ = node_->create_publisher<cabot_dnn_controller::msg::AttentionWeights>(
      people_attention_topic_, rclcpp::SystemDefaultsQoS());
    robot_people_attention_pub_ = node_->create_publisher<cabot_dnn_controller::msg::AttentionWeights>(
      robot_people_attention_topic_, rclcpp::SystemDefaultsQoS());
  }
  param_change_callback_handle_ = node_->add_on_set_parameters_callback(
    std::bind(&DnnController::param_set_callback, this, std::placeholders::_1));
  velocity_parameters_dirty_.store(true);
}

void DnnController::cleanup()
{
  resetCommandLimiter("cleanup");
  follow_path_status_sub_.reset();
  {
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    has_follow_path_goal_ = false;
    follow_path_running_ = false;
  }
  if (param_change_callback_handle_) {
    node_->remove_on_set_parameters_callback(param_change_callback_handle_.get());
    param_change_callback_handle_.reset();
  }
  offset_sign_request_timer_.reset();
  offset_sign_callback_handle_.reset();
  offset_sign_event_handler_.reset();
  offset_sign_client_.reset();
  offset_sign_.store(0.0f);

  odom_sub_.reset();
  scan_sub_.reset();
  people_sub_.reset();
  people_attention_pub_.reset();
  robot_people_attention_pub_.reset();
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    observations_ = {};
    last_input_ns_ = 0;
  }

  trt_ready_ = false;
  if (d_odom_) { CUDA_CHECK(cudaFree(d_odom_)); d_odom_ = nullptr; }
  if (d_plan_) { CUDA_CHECK(cudaFree(d_plan_)); d_plan_ = nullptr; }
  if (d_scan_) { CUDA_CHECK(cudaFree(d_scan_)); d_scan_ = nullptr; }
  if (d_offset_sign_) { CUDA_CHECK(cudaFree(d_offset_sign_)); d_offset_sign_ = nullptr; }
  if (d_people_) { CUDA_CHECK(cudaFree(d_people_)); d_people_ = nullptr; }
  if (d_cmd_)  { CUDA_CHECK(cudaFree(d_cmd_));  d_cmd_  = nullptr; }
  if (d_w_logits_)  { CUDA_CHECK(cudaFree(d_w_logits_));  d_w_logits_  = nullptr; }
  if (d_v_logits_)  { CUDA_CHECK(cudaFree(d_v_logits_));  d_v_logits_  = nullptr; }
  if (d_people_attention_) { CUDA_CHECK(cudaFree(d_people_attention_)); d_people_attention_ = nullptr; }
  if (d_robot_people_attention_) { CUDA_CHECK(cudaFree(d_robot_people_attention_)); d_robot_people_attention_ = nullptr; }
  if (trt_stream_) { CUDA_CHECK(cudaStreamDestroy(trt_stream_)); trt_stream_ = nullptr; }
  trt_context_.reset();
  trt_engine_.reset();
  trt_runtime_.reset();
  trt_logger_.reset();

  costmap_ros_.reset();
  tf_.reset();
  clock_.reset();
  node_.reset();
  people_encoder_enabled_ = false;
  input_velocity_ = false;
  num_people_ = 0;
  people_history_length_ = 0;
  people_dim_ = kPeopleDim;
  presence_index_ = kPeopleDim - 1;
  num_attention_heads_ = 0;
}

void DnnController::activate()
{
  resetCommandLimiter("activate");
  std::lock_guard<std::mutex> command_lock(command_mutex_);
  has_follow_path_goal_ = false;
  follow_path_running_ = false;
}

void DnnController::deactivate()
{
  resetCommandLimiter("deactivate");
  std::lock_guard<std::mutex> command_lock(command_mutex_);
  has_follow_path_goal_ = false;
  follow_path_running_ = false;
}

rcl_interfaces::msg::SetParametersResult DnnController::param_set_callback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  bool velocity_changed = false;
  for (const auto & parameter : parameters) {
    if (parameter.get_name() != name_ + ".max_linear_vel" &&
      parameter.get_name() != name_ + ".max_angular_vel" &&
      parameter.get_name() != name_ + ".max_linear_acceleration" &&
      parameter.get_name() != name_ + ".max_angular_acceleration")
    {
      continue;
    }
    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
      !std::isfinite(parameter.as_double()) || parameter.as_double() <= 0.0)
    {
      result.successful = false;
      result.reason = "Velocity and acceleration limits must be finite, positive doubles";
      return result;
    }
    velocity_changed = true;
  }
  if (velocity_changed) {
    // Another callback may still reject this update; read committed values later.
    velocity_parameters_dirty_.store(true);
  }
  return result;
}

DnnController::CommandCycleGuard::~CommandCycleGuard()
{
  if (!completed) {
    try {
      controller.resetCommandLimiter("inference_failure");
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(controller.logger_, "Failed to record command reset: %s", ex.what());
    }
  }
}

void DnnController::setPreviousCommand(
  const geometry_msgs::msg::Twist & command, const rclcpp::Time & stamp)
{
  std::lock_guard<std::mutex> command_lock(command_mutex_);
  if (trt_ready_ && (!has_follow_path_goal_ || follow_path_running_)) {
    command_acceleration_limiter_.setPreviousCommand(
      command.linear.x, command.angular.z, stamp.nanoseconds());
  }
}

void DnnController::resetCommandLimiter(const char * reason)
{
  std::array<double, 2> acceleration;
  {
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    command_acceleration_limiter_.reset();
    acceleration = {max_linear_acceleration_, max_angular_acceleration_};
  }
  if (clock_) {
    std_msgs::msg::Header header;
    header.stamp = clock_->now();
    header.frame_id = base_link_frame_;
    const auto diagnostic = commandAccelerationDiagnostic(
      header, name_, {0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0, 0.0, false, true},
      acceleration, reason);
    RCLCPP_INFO(logger_, "[command_acceleration] %s", diagnostic.c_str());
  }
}

void DnnController::followPathStatusCallback(
  const action_msgs::msg::GoalStatusArray::SharedPtr msg)
{
  using GoalStatus = action_msgs::msg::GoalStatus;
  const GoalStatus * successor = nullptr;
  bool reset = false;
  {
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    bool interrupted = false;
    for (const auto & status : msg->status_list) {
      if (has_follow_path_goal_ && status.goal_info.goal_id.uuid == follow_path_goal_id_) {
        interrupted = status.status == GoalStatus::STATUS_CANCELING ||
          status.status == GoalStatus::STATUS_CANCELED ||
          status.status == GoalStatus::STATUS_SUCCEEDED;
      }
      if (status.status == GoalStatus::STATUS_ACCEPTED ||
        status.status == GoalStatus::STATUS_EXECUTING)
      {
        // An accepted successor can be present while Nav2 aborts the old handle
        // during a normal path update. Prefer the executing handle when available.
        if (!successor ||
          (status.status == GoalStatus::STATUS_EXECUTING &&
          successor->status != GoalStatus::STATUS_EXECUTING) ||
          (status.status == successor->status &&
          rclcpp::Time(status.goal_info.stamp) > rclcpp::Time(successor->goal_info.stamp)))
        {
          successor = &status;
        }
      }
    }
    reset = follow_path_running_ && (interrupted || !successor);
    if (successor) {
      follow_path_goal_id_ = successor->goal_info.goal_id.uuid;
      has_follow_path_goal_ = true;
      follow_path_running_ = true;
    } else if (reset) {
      follow_path_running_ = false;
    }
  }
  if (reset) {
    resetCommandLimiter("follow_path_interrupted");
  }
}

void DnnController::publishAttention(
  const std::vector<float> & people_attention,
  const std::vector<float> & robot_people_attention,
  const std_msgs::msg::Header & header) const
{
  const int people_rows = num_attention_heads_ * num_people_;
  const size_t expected_people =
    static_cast<size_t>(people_rows) * static_cast<size_t>(num_people_);
  const size_t expected_robot =
    static_cast<size_t>(num_attention_heads_) * static_cast<size_t>(num_people_);
  if (people_attention.size() != expected_people ||
    robot_people_attention.size() != expected_robot)
  {
    RCLCPP_ERROR(
      logger_, "Unexpected attention sizes: people=%zu (expected %zu), robot=%zu (expected %zu)",
      people_attention.size(), expected_people, robot_people_attention.size(), expected_robot);
    return;
  }

  cabot_dnn_controller::msg::AttentionWeights people_msg;
  people_msg.header = header;
  people_msg.num_heads = static_cast<uint32_t>(num_attention_heads_);
  people_msg.num_queries = static_cast<uint32_t>(num_people_);
  people_msg.num_keys = static_cast<uint32_t>(num_people_);
  people_msg.weights = people_attention;
  people_attention_pub_->publish(people_msg);

  cabot_dnn_controller::msg::AttentionWeights robot_msg;
  robot_msg.header = header;
  robot_msg.num_heads = static_cast<uint32_t>(num_attention_heads_);
  robot_msg.num_queries = 1;
  robot_msg.num_keys = static_cast<uint32_t>(num_people_);
  robot_msg.weights = robot_people_attention;
  robot_people_attention_pub_->publish(robot_msg);
}

geometry_msgs::msg::TwistStamped DnnController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped &,
  const geometry_msgs::msg::Twist &,
  nav2_core::GoalChecker *)
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = clock_->now();
  cmd.header.frame_id = base_link_frame_;
  cmd.twist.linear.x = 0.0;
  cmd.twist.angular.z = 0.0;
  CommandCycleGuard command_cycle{*this};

  if (!trt_ready_) {
    RCLCPP_INFO(logger_, "TensorRT is not ready, return 0 velocity command");
    return cmd;
  }
  const float h_offset_sign = offset_sign_.load();
  if (h_offset_sign == 0.0f) {
    RCLCPP_ERROR_THROTTLE(
      logger_, *clock_, 1000,
      "%s.%s has not been received, return 0 velocity command",
      kFootprintPublisherNodeName, kInputOffsetSignName);
    return cmd;
  }

  if (velocity_parameters_dirty_.exchange(false)) {
    // Clear before reading so a concurrent update is not lost.
    const auto velocity_params = node_->get_parameters(
      {name_ + ".max_linear_vel", name_ + ".max_angular_vel",
        name_ + ".max_linear_acceleration", name_ + ".max_angular_acceleration"});
    max_linear_vel_ = velocity_params[0].as_double();
    max_angular_vel_ = velocity_params[1].as_double();
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    max_linear_acceleration_ = velocity_params[2].as_double();
    max_angular_acceleration_ = velocity_params[3].as_double();
  }
  if (!std::isfinite(max_linear_vel_) || max_linear_vel_ <= 0.0 ||
    !std::isfinite(max_angular_vel_) || max_angular_vel_ <= 0.0)
  {
    RCLCPP_ERROR_THROTTLE(
      logger_, *clock_, 1000,
      "Velocity limits must be finite and positive, return 0 velocity command");
    return cmd;
  }
  {
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    if (has_follow_path_goal_ && !follow_path_running_) {
      RCLCPP_INFO(logger_, "FollowPath is inactive, return 0 velocity command");
      return cmd;
    }
  }

  const ObservationConfig config{
    base_link_frame_, map_frame_, scan_frame_,
    rclcpp::Duration::from_seconds(transform_tolerance_).nanoseconds(), control_period_ns_,
    odom_length_, plan_length_, num_people_, people_history_length_, input_velocity_,
    max_linear_vel_, max_angular_vel_};
  Observation input;
  {
    std::lock_guard<std::mutex> lock(input_mutex_);
    const auto control_time = inputTimeLocked();
    cmd.header.stamp = control_time;
    input = observations_.select(control_time.nanoseconds(), config);
    try {
      const char * error = tf_ ? input.lookup(*tf_, config) : "TF buffer unavailable";
      if (error) {
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "%s, return 0 velocity command", error);
        return cmd;
      }
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "Observation TF unavailable: %s", ex.what());
      return cmd;
    }
  }

  ObservationTensors tensors;
  if (!tensors.build(input, config)) {
    RCLCPP_ERROR_THROTTLE(logger_, *clock_, 1000, "Non-finite input, return 0 velocity command");
    return cmd;
  }
  const auto & h_odom = tensors.odom;
  const auto & h_plan = tensors.plan;
  const auto & h_scan = tensors.scan;
  const auto & h_people = tensors.people;

  const bool visualize_prediction =
    debug_image_pub_ && debug_image_pub_->get_subscription_count() > 0;
  const size_t prediction_length = visualize_prediction ? action_length_ : 1;
  std::vector<std::array<float, 2>> predicted_actions(prediction_length);
  std::vector<float> people_attention;
  std::vector<float> robot_people_attention;
  {
    std::lock_guard<std::mutex> lk(trt_mutex_);

    cabot_dnn_controller::tensorrt_utils::copyFloatHostToDevice(
      d_odom_, h_odom.data(), h_odom.size(),
      trt_engine_->getTensorDataType(kInputOdomName), trt_stream_);
    cabot_dnn_controller::tensorrt_utils::copyFloatHostToDevice(
      d_plan_, h_plan.data(), h_plan.size(),
      trt_engine_->getTensorDataType(kInputPlanName), trt_stream_);
    cabot_dnn_controller::tensorrt_utils::copyFloatHostToDevice(
      d_scan_, h_scan.data(), h_scan.size(),
      trt_engine_->getTensorDataType(kInputScanName), trt_stream_);
    cabot_dnn_controller::tensorrt_utils::copyFloatHostToDevice(
      d_offset_sign_, &h_offset_sign, 1,
      trt_engine_->getTensorDataType(kInputOffsetSignName), trt_stream_);
    if (people_encoder_enabled_) {
      cabot_dnn_controller::tensorrt_utils::copyFloatHostToDevice(
        d_people_, h_people.data(), h_people.size(),
        trt_engine_->getTensorDataType(kInputPeopleName), trt_stream_);
    }

    if (!trt_context_->enqueueV3(trt_stream_)) {
      RCLCPP_ERROR(logger_, "TensorRT enqueueV3 failed");
      CUDA_CHECK(cudaStreamSynchronize(trt_stream_));
      return cmd;
    }

    if (people_encoder_enabled_) {
      const size_t head_count = static_cast<size_t>(num_attention_heads_);
      const size_t person_count = static_cast<size_t>(num_people_);
      people_attention.resize(head_count * person_count * person_count);
      robot_people_attention.resize(head_count * person_count);
      cabot_dnn_controller::tensorrt_utils::copyDeviceToHostFloat(
        people_attention.data(), d_people_attention_, people_attention.size(),
        trt_engine_->getTensorDataType(kOutputPeopleAttentionName), trt_stream_);
      cabot_dnn_controller::tensorrt_utils::copyDeviceToHostFloat(
        robot_people_attention.data(), d_robot_people_attention_, robot_people_attention.size(),
        trt_engine_->getTensorDataType(kOutputRobotPeopleAttentionName), trt_stream_);
    }

    // Copy the full sequence for visualization, but execute only timestep 0
    // from the current inference; later predictions are never reused.
    if ((action_mode_ == ActionMode::kReg) || (action_mode_ == ActionMode::kMdnReg)) {
      std::vector<float> h_cmd(prediction_length * 2, 0.0f);
      cabot_dnn_controller::tensorrt_utils::copyDeviceToHostFloat(
        h_cmd.data(), d_cmd_, h_cmd.size(),
        trt_engine_->getTensorDataType(kOutputCmdName), trt_stream_);
      CUDA_CHECK(cudaStreamSynchronize(trt_stream_));

      for (size_t step = 0; step < prediction_length; ++step) {
        predicted_actions[step] = {h_cmd[2 * step], h_cmd[2 * step + 1]};
      }
    } else if (action_mode_ == ActionMode::kCls) {
      std::vector<float> v_logits(prediction_length * v_num_bins_, 0.0f);
      std::vector<float> w_logits(prediction_length * w_num_bins_, 0.0f);

      cabot_dnn_controller::tensorrt_utils::copyDeviceToHostFloat(
        v_logits.data(), d_v_logits_, v_logits.size(),
        trt_engine_->getTensorDataType(kOutputVLogitsName), trt_stream_);
      cabot_dnn_controller::tensorrt_utils::copyDeviceToHostFloat(
        w_logits.data(), d_w_logits_, w_logits.size(),
        trt_engine_->getTensorDataType(kOutputWLogitsName), trt_stream_);
      CUDA_CHECK(cudaStreamSynchronize(trt_stream_));

      for (size_t step = 0; step < prediction_length; ++step) {
        const auto v_begin = v_logits.begin() + step * v_num_bins_;
        const auto w_begin = w_logits.begin() + step * w_num_bins_;
        const std::vector<float> v_step(v_begin, v_begin + v_num_bins_);
        const std::vector<float> w_step(w_begin, w_begin + w_num_bins_);
        predicted_actions[step] = {
          cabot_dnn_controller::classify_utils::valueFromArgmaxLogits(v_step, kVMin, kVMax),
          cabot_dnn_controller::classify_utils::valueFromArgmaxLogits(w_step, kWMin, kWMax)};
      }
    } else {
      const size_t components = static_cast<size_t>(v_num_bins_) * w_num_bins_;
      std::vector<float> h_cmd(prediction_length * components * 2, 0.0f);
      std::vector<float> v_logits(prediction_length * v_num_bins_, 0.0f);
      std::vector<float> w_logits(prediction_length * w_num_bins_, 0.0f);

      cabot_dnn_controller::tensorrt_utils::copyDeviceToHostFloat(
        h_cmd.data(), d_cmd_, h_cmd.size(),
        trt_engine_->getTensorDataType(kOutputCmdName), trt_stream_);
      cabot_dnn_controller::tensorrt_utils::copyDeviceToHostFloat(
        v_logits.data(), d_v_logits_, v_logits.size(),
        trt_engine_->getTensorDataType(kOutputVLogitsName), trt_stream_);
      cabot_dnn_controller::tensorrt_utils::copyDeviceToHostFloat(
        w_logits.data(), d_w_logits_, w_logits.size(),
        trt_engine_->getTensorDataType(kOutputWLogitsName), trt_stream_);
      CUDA_CHECK(cudaStreamSynchronize(trt_stream_));

      for (size_t step = 0; step < prediction_length; ++step) {
        const auto v_begin = v_logits.begin() + step * v_num_bins_;
        const auto w_begin = w_logits.begin() + step * w_num_bins_;
        const size_t v_idx = std::distance(
          v_begin, std::max_element(v_begin, v_begin + v_num_bins_));
        const size_t w_idx = std::distance(
          w_begin, std::max_element(w_begin, w_begin + w_num_bins_));
        const size_t cmd_idx = step * components + v_idx * w_num_bins_ + w_idx;
        predicted_actions[step] = {h_cmd[2 * cmd_idx], h_cmd[2 * cmd_idx + 1]};
      }
    }
  }

  const float v_pred = predicted_actions.front()[0];
  const float w_pred = predicted_actions.front()[1];
  const double physical_linear = v_pred * max_linear_vel_;
  const double physical_angular = w_pred * max_angular_vel_;
  if (!std::isfinite(physical_linear) || !std::isfinite(physical_angular)) {
    RCLCPP_ERROR(logger_, "Non-finite model output, return 0 velocity command");
    return cmd;
  }
  std::string diagnostic;
  {
    std::lock_guard<std::mutex> command_lock(command_mutex_);
    const auto limited = command_acceleration_limiter_.limit(
      physical_linear, physical_angular, rclcpp::Time(cmd.header.stamp).nanoseconds(),
      max_linear_acceleration_, max_angular_acceleration_);
    cmd.twist.linear.x = limited.linear;
    cmd.twist.angular.z = limited.angular;
    diagnostic = commandAccelerationDiagnostic(
      cmd.header, name_, {v_pred, w_pred}, {physical_linear, physical_angular}, limited,
      {max_linear_acceleration_, max_angular_acceleration_},
      limited.reset ? "initial_or_clock_reset" : "");
  }
  RCLCPP_INFO(logger_, "[command_acceleration] %s", diagnostic.c_str());

  if (people_encoder_enabled_) {
    std_msgs::msg::Header attention_header;
    attention_header.stamp = cmd.header.stamp;
    attention_header.frame_id = base_link_frame_;
    publishAttention(people_attention, robot_people_attention, attention_header);
  }

  if (visualize_prediction) {
    constexpr int kImageSize = 400;
    constexpr double kMetersPerPixel =
      2.0 * kVisualizationRangeMeters / static_cast<double>(kImageSize);
    constexpr float kPeopleVelocityArrowSeconds = 1.0f;
    constexpr int kSubpixelShift = 4;
    constexpr int kSubpixelScale = 1 << kSubpixelShift;
    constexpr int kMaxSafePixelCoordinate = 1 << 20;
    constexpr double kMaxImageCoordinateMeters = kVisualizationRangeMeters;
    const cv::Scalar people_velocity_color(255, 0, 0);
    cv::Mat image(kImageSize, kImageSize, CV_8UC3, cv::Scalar(255, 255, 255));
    const int cx = kImageSize / 2;
    const int cy = kImageSize / 2;
    const auto safePixelCoordinate = [&](double value) {
        if (!std::isfinite(value)) {
          return -kMaxSafePixelCoordinate;
        }
        return static_cast<int>(std::clamp(
            value,
            -static_cast<double>(kMaxSafePixelCoordinate),
            static_cast<double>(kMaxSafePixelCoordinate)));
      };
    const auto toPixel = [&](double x, double y) -> cv::Point {
        return cv::Point(
          safePixelCoordinate(cx + x / kMetersPerPixel),
          safePixelCoordinate(cy - y / kMetersPerPixel));
      };
    const auto toSubpixel = [&](double x, double y) -> cv::Point {
        return cv::Point(
          safePixelCoordinate((cx + x / kMetersPerPixel) * kSubpixelScale),
          safePixelCoordinate((cy - y / kMetersPerPixel) * kSubpixelScale));
      };
    const auto pointIsVisible = [&](double x, double y) {
        return std::isfinite(x) && std::isfinite(y) &&
               std::abs(x) <= kMaxImageCoordinateMeters &&
               std::abs(y) <= kMaxImageCoordinateMeters;
      };
    const auto clipEndpointToImage = [&](double x, double y, double dx, double dy) {
        double scale = 1.0;
        if (dx > 0.0) {
          scale = std::min(scale, (kMaxImageCoordinateMeters - x) / dx);
        } else if (dx < 0.0) {
          scale = std::min(scale, (-kMaxImageCoordinateMeters - x) / dx);
        }
        if (dy > 0.0) {
          scale = std::min(scale, (kMaxImageCoordinateMeters - y) / dy);
        } else if (dy < 0.0) {
          scale = std::min(scale, (-kMaxImageCoordinateMeters - y) / dy);
        }
        scale = std::clamp(scale, 0.0, 1.0);
        return std::array<double, 2>{x + scale * dx, y + scale * dy};
    };

    for (size_t i = 0; i + 1 < h_plan.size(); i += 2) {
      const cv::Point px = toPixel(h_plan[i], h_plan[i + 1]);
      if (px.x >= 0 && px.x < kImageSize && px.y >= 0 && px.y < kImageSize) {
        image.at<cv::Vec3b>(px.y, px.x) = cv::Vec3b(0, 255, 0);
      }
    }

    std::vector<std::pair<cv::Point, cv::Point>> people_velocity_arrows;
    if (people_encoder_enabled_) {
      const size_t history_count = static_cast<size_t>(people_history_length_);
      for (size_t i = 0; i < static_cast<size_t>(num_people_); ++i) {
        for (size_t h = 0; h < history_count; ++h) {
          if (h + 1 != history_count) {
            continue;
          }
          const size_t offset =
            (i * history_count + h) * static_cast<size_t>(people_dim_);
          if (h_people[offset + static_cast<size_t>(presence_index_)] <= 0.0f) {
            continue;
          }

          const cv::Scalar color(0, 0, 255);

          const float x = h_people[offset + 0];
          const float y = h_people[offset + 1];
          if (!pointIsVisible(x, y)) {
            continue;
          }
          const cv::Point px = toPixel(x, y);

          cv::circle(image, px, 4, color, -1, cv::LINE_AA);
          if (input_velocity_) {
            const float velocity_x = h_people[offset + 2];
            const float velocity_y = h_people[offset + 3];
            if (std::isfinite(velocity_x) && std::isfinite(velocity_y) &&
              (velocity_x != 0.0f || velocity_y != 0.0f))
            {
              const double velocity_dx =
                kPeopleVelocityArrowSeconds * static_cast<double>(velocity_x);
              const double velocity_dy =
                kPeopleVelocityArrowSeconds * static_cast<double>(velocity_y);
              const auto velocity_end = clipEndpointToImage(
                x, y, velocity_dx, velocity_dy);
              people_velocity_arrows.emplace_back(
                toSubpixel(x, y),
                toSubpixel(velocity_end[0], velocity_end[1]));
            }
          }
        }
      }
    }

    const auto & scan = *input.scan.message;
    for (size_t i = 0; i < h_scan.size(); ++i) {
      const double angle = scan.angle_min + i * static_cast<double>(scan.angle_increment);
      const auto point = input.base_from_sensor *
        tf2::Vector3(h_scan[i] * std::cos(angle), h_scan[i] * std::sin(angle), 0);
      const cv::Point px = toPixel(point.x(), point.y());
      if (px.x >= 0 && px.x < kImageSize && px.y >= 0 && px.y < kImageSize) {
        image.at<cv::Vec3b>(px.y, px.x) = cv::Vec3b(128, 128, 128);
      }
    }

    if (people_encoder_enabled_ && !people_attention.empty()) {
      cv::Mat people_matrix(
        num_attention_heads_ * num_people_, num_people_, CV_32FC1,
        people_attention.data());
      cv::Mat robot_matrix(
        num_attention_heads_, num_people_, CV_32FC1,
        robot_people_attention.data());
      cv::Mat people_mean = cv::Mat::zeros(num_people_, num_people_, CV_32FC1);
      cv::Mat robot_mean = cv::Mat::zeros(1, num_people_, CV_32FC1);
      for (int head = 0; head < num_attention_heads_; ++head) {
        people_mean += people_matrix.rowRange(head * num_people_, (head + 1) * num_people_);
        robot_mean += robot_matrix.row(head);
      }
      people_mean /= static_cast<float>(num_attention_heads_);
      robot_mean /= static_cast<float>(num_attention_heads_);

      const size_t history_count = static_cast<size_t>(people_history_length_);
      std::vector<cv::Point> person_pixels(static_cast<size_t>(num_people_));
      std::vector<bool> person_present(static_cast<size_t>(num_people_), false);
      for (int person = 0; person < num_people_; ++person) {
        const size_t offset =
          (static_cast<size_t>(person) * history_count + history_count - 1) *
          static_cast<size_t>(people_dim_);
        const float person_x = h_people[offset];
        const float person_y = h_people[offset + 1];
        person_present[person] =
          h_people[offset + static_cast<size_t>(presence_index_)] > 0.0f &&
          pointIsVisible(person_x, person_y);
        if (person_present[person]) {
          person_pixels[person] = toPixel(person_x, person_y);
        }
      }

      const auto thicknessForWeight = [](float weight) {
          return std::max(1, static_cast<int>(std::lround(weight * 5.0f)));
        };
      constexpr float kMinVisibleWeight = 0.01f;
      const cv::Scalar people_attention_color(0, 255, 255);
      const cv::Scalar robot_attention_color(255, 255, 0);

      // Draw directed person-person attention as slightly offset parallel
      // arrows. Line width is the only encoding of the attention magnitude.
      for (int query = 0; query < num_people_; ++query) {
        if (!person_present[query]) {
          continue;
        }
        for (int key = 0; key < num_people_; ++key) {
          if (!person_present[key]) {
            continue;
          }
          const float weight = people_mean.at<float>(query, key);
          if (weight < kMinVisibleWeight) {
            continue;
          }
          if (query == key) {
            cv::circle(image, person_pixels[query], 8, people_attention_color,
              thicknessForWeight(weight), cv::LINE_AA);
            continue;
          }
          const cv::Point delta = person_pixels[key] - person_pixels[query];
          const double length = std::hypot(delta.x, delta.y);
          if (length < 1.0) {
            continue;
          }
          const cv::Point offset(
            static_cast<int>(std::lround(-delta.y * 3.0 / length)),
            static_cast<int>(std::lround(delta.x * 3.0 / length)));
          cv::arrowedLine(image, person_pixels[query] + offset, person_pixels[key] + offset,
            people_attention_color, thicknessForWeight(weight), cv::LINE_AA, 0, 0.08);
        }
      }

      // Robot-person attention originates at the robot center.
      const cv::Point robot_pixel = toPixel(0.0f, 0.0f);
      for (int key = 0; key < num_people_; ++key) {
        if (!person_present[key]) {
          continue;
        }
        const float weight = robot_mean.at<float>(0, key);
        if (weight >= kMinVisibleWeight) {
          cv::line(image, robot_pixel, person_pixels[key], robot_attention_color,
            thicknessForWeight(weight), cv::LINE_AA);
        }
      }

      // Keep people positions visible above the attention lines.
      for (int person = 0; person < num_people_; ++person) {
        if (person_present[person]) {
          cv::circle(image, person_pixels[person], 4, cv::Scalar(0, 0, 255), -1, cv::LINE_AA);
        }
      }
    }

    for (const auto & [start, end] : people_velocity_arrows) {
      if (start == end) {
        continue;
      }
      cv::arrowedLine(
        image, start, end, people_velocity_color, 1,
        cv::LINE_AA, kSubpixelShift, 0.2);
    }

    double footprint_radius = 0.0;
    for (const auto & point : costmap_ros_->getUnpaddedRobotFootprint()) {
      const double radius = std::hypot(point.x, point.y);
      if (std::isfinite(radius)) {
        footprint_radius = std::max(footprint_radius, radius);
      }
    }
    if (footprint_radius > 0.0) {
      cv::circle(
        image, toPixel(0.0, 0.0),
        static_cast<int>(std::lround(footprint_radius / kMetersPerPixel)),
        cv::Scalar(255, 0, 255), 2, cv::LINE_AA);
    }

    try {
      const auto tf_base_link_robot = tf_->lookupTransform(
        base_link_frame_, "base_link", tf2::TimePointZero);
      const float half_length = kCabot3K4BodyLength / 2.0f;
      const float half_width = kCabot3K4BodyWidth / 2.0f;
      const auto & robot = tf_base_link_robot.transform.translation;
      cv::rectangle(
        image,
        toPixel(robot.x - half_length, robot.y + half_width),
        toPixel(robot.x + half_length, robot.y - half_width),
        cv::Scalar(255, 0, 0), 2, cv::LINE_AA);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 1000,
        "Failed to lookup physical robot transform for debug image: %s", ex.what());
    }

    {
      const float segment_offset = -0.3f;
      const float line_len = 2.0f;
      cv::line(image, toPixel(0.0f, segment_offset),
        toPixel(line_len * h_odom[h_odom.size() - 2], segment_offset),
        cv::Scalar(40, 39, 214), 1, cv::LINE_AA);

      const float odom_yaw_vel = h_odom.back();
      const float arc_span =
        std::max(20.0f, std::min(140.0f, std::abs(odom_yaw_vel) * 60.0f));
      const float start_deg = (odom_yaw_vel >= 0.0f) ? 0.0f : -arc_span;
      const float end_deg = (odom_yaw_vel >= 0.0f) ? arc_span : 0.0f;
      const float radius = 0.8f;
      const int steps = 32;
      std::vector<cv::Point> arc_points;
      arc_points.reserve(steps + 1);
      for (int i = 0; i <= steps; ++i) {
        const float t = static_cast<float>(i) / static_cast<float>(steps);
        const float deg = start_deg + (end_deg - start_deg) * t;
        const float rad = deg * static_cast<float>(M_PI) / 180.0f;
        arc_points.push_back(toPixel(radius * std::cos(rad), radius * std::sin(rad)));
      }
      if (arc_points.size() >= 2) {
        cv::polylines(
          image, arc_points, false, cv::Scalar(40, 39, 214), 1, cv::LINE_AA);
      }
    }
    {
      double x = 0.0;
      double y = 0.0;
      double yaw = 0.0;
      std::vector<std::array<double, 2>> predicted_points{{footprint_radius, 0.0}};
      std::array<double, 2> min_point = predicted_points.front();
      std::array<double, 2> max_point = predicted_points.front();
      for (const auto & action : predicted_actions) {
        const double v = action[0] * max_linear_vel_;
        const double half_turn = action[1] * max_angular_vel_ * kActionStepSeconds / 2.0;
        if (!std::isfinite(v) || !std::isfinite(half_turn)) {
          break;
        }
        // Integrate constant linear/angular velocity over this action step.
        const double distance = v * kActionStepSeconds *
          (half_turn == 0.0 ? 1.0 : std::sin(half_turn) / half_turn);
        const double next_x = x + distance * std::cos(yaw + half_turn);
        const double next_y = y + distance * std::sin(yaw + half_turn);
        const double next_yaw = yaw + 2.0 * half_turn;
        // Follow the front tip of the footprint as the robot translates and turns.
        const std::array<double, 2> next_front{
          next_x + footprint_radius * std::cos(next_yaw),
          next_y + footprint_radius * std::sin(next_yaw)};
        const cv::Point start = toSubpixel(predicted_points.back()[0], predicted_points.back()[1]);
        const cv::Point end = toSubpixel(next_front[0], next_front[1]);
        if (start != end) {
          cv::arrowedLine(image, start, end, cv::Scalar(189, 103, 148), 1,
            cv::LINE_AA, kSubpixelShift, 0.35);
        }
        x = next_x;
        y = next_y;
        yaw = next_yaw;
        predicted_points.push_back(next_front);
        for (size_t axis = 0; axis < 2; ++axis) {
          min_point[axis] = std::min(min_point[axis], predicted_points.back()[axis]);
          max_point[axis] = std::max(max_point[axis], predicted_points.back()[axis]);
        }
      }

      // Keep individual steps legible when the main view spans 20 meters.
      constexpr int kInsetSize = 144;
      constexpr int kInsetPlotSize = 112;
      const double span = std::max({
          0.5, 1.25 * (max_point[0] - min_point[0]),
          1.25 * (max_point[1] - min_point[1])});
      const double center_x = (min_point[0] + max_point[0]) / 2.0;
      const double center_y = (min_point[1] + max_point[1]) / 2.0;
      cv::Mat inset(kInsetSize, kInsetSize, CV_8UC3, cv::Scalar(255, 255, 255));
      cv::rectangle(inset, cv::Point(0, 0), cv::Point(kInsetSize - 1, kInsetSize - 1),
        cv::Scalar(160, 160, 160));
      cv::rectangle(inset, cv::Point(16, 16), cv::Point(128, 128),
        cv::Scalar(230, 230, 230));
      const auto toInsetSubpixel = [&](const std::array<double, 2> & point) {
          return cv::Point(
            safePixelCoordinate((kInsetSize / 2.0 + (point[0] - center_x) / span *
              kInsetPlotSize) * kSubpixelScale),
            safePixelCoordinate((kInsetSize / 2.0 - (point[1] - center_y) / span *
              kInsetPlotSize) * kSubpixelScale));
        };
      for (size_t step = 1; step < predicted_points.size(); ++step) {
        const cv::Point start = toInsetSubpixel(predicted_points[step - 1]);
        const cv::Point end = toInsetSubpixel(predicted_points[step]);
        if (start != end) {
          cv::arrowedLine(inset, start, end, cv::Scalar(189, 103, 148), 1,
            cv::LINE_AA, kSubpixelShift, 0.35);
        }
      }
      cv::circle(inset, toInsetSubpixel(predicted_points.front()), 2 * kSubpixelScale,
        cv::Scalar(255, 0, 0), -1, cv::LINE_AA, kSubpixelShift);
      char label[48];
      std::snprintf(label, sizeof(label), "Prediction: %.1f s/step", kActionStepSeconds);
      cv::putText(inset, label, cv::Point(8, 11), cv::FONT_HERSHEY_SIMPLEX,
        0.3, cv::Scalar(60, 60, 60), 1, cv::LINE_AA);
      std::snprintf(label, sizeof(label), "Width: %.2f m", span);
      cv::putText(inset, label, cv::Point(16, 140), cv::FONT_HERSHEY_SIMPLEX,
        0.3, cv::Scalar(60, 60, 60), 1, cv::LINE_AA);
      inset.copyTo(image(cv::Rect(
            kImageSize - kInsetSize - 8, kImageSize - kInsetSize - 8,
            kInsetSize, kInsetSize)));
    }

    cv_bridge::CvImage cv_img;
    cv_img.header.stamp = cmd.header.stamp;
    cv_img.header.frame_id = base_link_frame_;
    cv_img.encoding = "bgr8";
    cv_img.image = image;
    debug_image_pub_->publish(*cv_img.toImageMsg());
  }

  command_cycle.completed = true;
  return cmd;
}

rclcpp::Time DnnController::inputTimeLocked()
{
  const auto now = clock_->now();
  if (now.nanoseconds() < last_input_ns_) {
    // A simulator can restart /clock without restarting the Nav2 plugin.
    observations_ = {};
    resetCommandLimiter("clock_reset");
  }
  last_input_ns_ = now.nanoseconds();
  return now;
}

void DnnController::setPlan(const nav_msgs::msg::Path & path)
{
  std::lock_guard<std::mutex> lock(input_mutex_);
  observations_.add(std::make_shared<nav_msgs::msg::Path>(path), inputTimeLocked().nanoseconds());
}

void DnnController::setSpeedLimit(const double &, const bool &)
{
  // TODO: implement speed limiting for DnnController.
}

void DnnController::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(input_mutex_);
  observations_.add(msg, inputTimeLocked().nanoseconds());
}

void DnnController::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(input_mutex_);
  if (!observations_.add(msg, inputTimeLocked().nanoseconds())) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "Invalid scan geometry (%zu ranges, expected %zu)",
      msg->ranges.size(), kScanLength);
    return;
  }
}

void DnnController::peopleCallback(const people_msgs::msg::People::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(input_mutex_);
  observations_.add(msg, inputTimeLocked().nanoseconds());
}

}  // namespace cabot_dnn_controller

PLUGINLIB_EXPORT_CLASS(cabot_dnn_controller::DnnController, nav2_core::Controller)
