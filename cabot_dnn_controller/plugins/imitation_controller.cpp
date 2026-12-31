#include "cabot_dnn_controller/imitation_controller.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

#include "cabot_dnn_controller/dnn_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace cabot_dnn_controller
{

void ImitationController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  if (!node_) {
    throw std::runtime_error("Failed to lock node in ImitationController::configure");
  }
  name_ = std::move(name);
  logger_ = node_->get_logger();
  clock_ = node_->get_clock();
  tf_ = tf;
  costmap_ros_ = costmap_ros;

  node_->declare_parameter(name_ + ".oracle.plugin", rclcpp::ParameterValue("dwb_core::DWBLocalPlanner"));
  node_->get_parameter(name_ + ".oracle.plugin", oracle_plugin_type_);
  node_->declare_parameter(name_ + ".policy.plugin", rclcpp::ParameterValue("cabot_dnn_controller::DnnController"));
  node_->get_parameter(name_ + ".policy.plugin", policy_plugin_type_);
  node_->declare_parameter(name_ + ".alpha", rclcpp::ParameterValue(0.5));
  node_->get_parameter(name_ + ".alpha", alpha_);
  node_->declare_parameter(name_ + ".policy_diff_threshold", rclcpp::ParameterValue(0.1));
  node_->get_parameter(name_ + ".policy_diff_threshold", policy_diff_threshold_);
  node_->declare_parameter(name_ + ".policy_recovery_sec", rclcpp::ParameterValue(5.0));
  node_->get_parameter(name_ + ".policy_recovery_sec", policy_recovery_sec_);
  node_->declare_parameter(name_ + ".use_fixed_seed", rclcpp::ParameterValue(false));
  node_->get_parameter(name_ + ".use_fixed_seed", use_fixed_seed_);
  node_->declare_parameter(name_ + ".rng_seed", rclcpp::ParameterValue(1));
  node_->get_parameter(name_ + ".rng_seed", rng_seed_);

  if (alpha_ < 0.0 || alpha_ > 1.0) {
    throw std::runtime_error("ImitationController: alpha must be in [0.0, 1.0]");
  }
  if (policy_diff_threshold_ < 0.0) {
    throw std::runtime_error("ImitationController: policy_diff_threshold must be >= 0.0");
  }
  if (policy_recovery_sec_ < 0.0) {
    throw std::runtime_error("ImitationController: policy_recovery_sec must be >= 0.0");
  }

  if (use_fixed_seed_) {
    rng_.seed(rng_seed_);
  } else {
    std::random_device rd;
    rng_.seed(rd());
  }
  bernoulli_dist_ = std::bernoulli_distribution(alpha_);
  policy_recovery_duration_ = rclcpp::Duration::from_seconds(policy_recovery_sec_);
  policy_disabled_until_ = rclcpp::Time(0, 0, clock_->get_clock_type());

  RCLCPP_INFO(node_->get_logger(), "[%s] oracle=%s policy=%s alpha=%.3f diff_th=%.3f recovery=%.2fs",
    name_.c_str(), oracle_plugin_type_.c_str(), policy_plugin_type_.c_str(), alpha_, policy_diff_threshold_, policy_recovery_sec_);

  cmd_oracle_pub_ = node_->create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel_oracle", rclcpp::SystemDefaultsQoS());

  try {
    loader_ = std::make_unique<pluginlib::ClassLoader<nav2_core::Controller>>(
      "nav2_core",
      "nav2_core::Controller",
      "plugin",
      std::vector<std::string>{}
    );
    oracle_ = loader_->createSharedInstance(oracle_plugin_type_);
    policy_ = loader_->createSharedInstance(policy_plugin_type_);
    dnn_policy_ = std::dynamic_pointer_cast<DnnController>(policy_);
  } catch (const std::exception & e) {
    throw std::runtime_error(std::string("ImitationController: failed to create internal controller: ") + e.what());
  }

  oracle_->configure(parent, name_ + ".oracle", tf_, costmap_ros_);
  policy_->configure(parent, name_ + ".policy", tf_, costmap_ros_);
}

void ImitationController::cleanup()
{
  if (oracle_) oracle_->cleanup();
  if (policy_) policy_->cleanup();

  oracle_.reset();
  dnn_policy_.reset();
  policy_.reset();
}

void ImitationController::activate()
{
  if (oracle_) oracle_->activate();
  if (policy_) policy_->activate();
}

void ImitationController::deactivate()
{
  if (oracle_) oracle_->deactivate();
  if (policy_) policy_->deactivate();
}

void ImitationController::setPlan(const nav_msgs::msg::Path & path)
{
  if (oracle_) oracle_->setPlan(path);
  if (policy_) policy_->setPlan(path);
}

void ImitationController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (oracle_) oracle_->setSpeedLimit(speed_limit, percentage);
  if (policy_) policy_->setSpeedLimit(speed_limit, percentage);
}

geometry_msgs::msg::TwistStamped ImitationController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  geometry_msgs::msg::TwistStamped cmd_oracle;
  try {
    cmd_oracle = oracle_->computeVelocityCommands(pose, velocity, goal_checker);
  } catch (...) {
    if (dnn_policy_) {
      dnn_policy_->resetCommandLimiter("oracle_failure");
    }
    throw;
  }
  auto cmd_policy = policy_->computeVelocityCommands(pose, velocity, goal_checker);

  const auto now = clock_->now();
  cmd_oracle.header.stamp = now;
  cmd_oracle_pub_->publish(cmd_oracle);

  const bool policy_disabled = now < policy_disabled_until_;
  const bool choose_oracle = policy_disabled || bernoulli_dist_(rng_);
  RCLCPP_INFO(logger_, "[%s] time=%.3f: choose %s command, policy_disabled=%s",
    name_.c_str(), now.seconds(), choose_oracle ? "oracle" : "policy", policy_disabled ? "true" : "false");

  if (!choose_oracle) {
    // Compare the acceleration-limited command with the teacher's command.
    const auto & oracle_twist = cmd_oracle.twist;
    const auto & policy_twist = cmd_policy.twist;
    const double dx = oracle_twist.linear.x - policy_twist.linear.x;
    const double dy = oracle_twist.linear.y - policy_twist.linear.y;
    const double dz = oracle_twist.linear.z - policy_twist.linear.z;
    const double dax = oracle_twist.angular.x - policy_twist.angular.x;
    const double day = oracle_twist.angular.y - policy_twist.angular.y;
    const double daz = oracle_twist.angular.z - policy_twist.angular.z;
    const double v_diff = std::sqrt(dx * dx + dy * dy + dz * dz);
    const double w_diff = std::sqrt(dax * dax + day * day + daz * daz);
    if ((v_diff > policy_diff_threshold_) || (w_diff > policy_diff_threshold_)) {
      policy_disabled_until_ = now + policy_recovery_duration_;
    }
    RCLCPP_INFO(logger_, "[%s] time=%.3f: v_diff=%.3f, w_diff=%.3f", name_.c_str(), now.seconds(), v_diff, w_diff);
    cmd_policy.header.stamp = now;
    return cmd_policy;
  }

  if (dnn_policy_) {
    // Replace the DNN candidate at the control timestamp used by the limiter.
    dnn_policy_->setPreviousCommand(cmd_oracle.twist, cmd_policy.header.stamp);
  }
  return cmd_oracle;
}

}  // namespace cabot_dnn_controller

PLUGINLIB_EXPORT_CLASS(cabot_dnn_controller::ImitationController, nav2_core::Controller)
