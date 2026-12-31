#ifndef CABOT_DNN_CONTROLLER__OBSERVATION_HPP_
#define CABOT_DNN_CONTROLLER__OBSERVATION_HPP_

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "people_msgs/msg/people.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2/buffer_core.h"

namespace cabot_dnn_controller
{

// Return a negative value for malformed stamps so a bad packet cannot throw
// out of a ROS subscription callback. Zero is reserved for unstamped paths.
std::int64_t sourceStampNs(const std_msgs::msg::Header & header);

struct ObservationConfig
{
  std::string base_frame, map_frame, scan_frame;
  std::int64_t tolerance_ns;
  std::int64_t control_period_ns;
  int odom_length, plan_length, num_people, history_length;
  bool input_velocity;
  double max_linear_vel, max_angular_vel;
};

template<class Message>
struct Sample
{
  std::int64_t source_ns{0};
  std::int64_t received_ns{0};
  typename Message::ConstSharedPtr message;
};

struct Observation
{
  std::int64_t control_ns{0};
  Sample<nav_msgs::msg::Path> plan;
  Sample<sensor_msgs::msg::LaserScan> scan;
  std::vector<Sample<nav_msgs::msg::Odometry>> odom;
  std::vector<Sample<people_msgs::msg::People>> people;
  tf2::Transform base_from_plan{tf2::Transform::getIdentity()};
  tf2::Transform base_from_sensor{tf2::Transform::getIdentity()};
  tf2::Transform sensor_from_scan{tf2::Transform::getIdentity()};
  tf2::Transform base_from_people{tf2::Transform::getIdentity()};

  // Capture all TF inputs before releasing the input lock. Never wait for a publisher.
  const char * lookup(const tf2::BufferCore & tf, const ObservationConfig & config);
};

// The caller serializes receipt, selection and reset with one lock. A selected
// observation owns its messages, so tensor preparation can run outside that lock.
class ObservationBuffer
{
public:
  void add(nav_msgs::msg::Odometry::ConstSharedPtr msg, std::int64_t received_ns);
  bool add(sensor_msgs::msg::LaserScan::ConstSharedPtr msg, std::int64_t received_ns);
  void add(people_msgs::msg::People::ConstSharedPtr msg, std::int64_t received_ns);
  void add(nav_msgs::msg::Path::ConstSharedPtr msg, std::int64_t received_ns);
  void discardBefore(std::int64_t source_ns);
  Observation select(std::int64_t control_ns, const ObservationConfig & config) const;

private:
  template<class Message>
  using History = std::map<std::int64_t, Sample<Message>>;
  template<class Message>
  void insert(History<Message> & history, typename Message::ConstSharedPtr msg, std::int64_t received_ns);

  std::int64_t minimum_ns_{0};
  History<nav_msgs::msg::Odometry> odom_;
  History<sensor_msgs::msg::LaserScan> scans_;
  History<people_msgs::msg::People> people_;
  Sample<nav_msgs::msg::Path> plan_;
};

struct ObservationTensors
{
  std::vector<float> odom, plan, scan, people;
  bool build(const Observation & input, const ObservationConfig & config);
};

}  // namespace cabot_dnn_controller

#endif  // CABOT_DNN_CONTROLLER__OBSERVATION_HPP_
