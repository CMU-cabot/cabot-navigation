#include "cabot_dnn_controller/observation.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>
#include <utility>

#include "cabot_dnn_controller/dnn_controller_constants.hpp"
#include "rclcpp/time.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace cabot_dnn_controller
{
namespace
{
using dnn_controller_constants::kPeopleDim;
using dnn_controller_constants::kPeopleDimWithVelocity;
using dnn_controller_constants::kScanLength;
using dnn_controller_constants::kScanRangeMax;

template<class History>
auto latest(const History & history, std::int64_t control_ns)
{
  auto it = history.upper_bound(control_ns);
  while (it != history.begin()) {
    --it;
    if (it->second.received_ns <= control_ns) {
      return it->second;
    }
  }
  return typename History::mapped_type{};
}

// Integrate a constant body-frame twist along an arc, including the straight limit.
tf2::Transform advance(const tf2::Transform & pose, const geometry_msgs::msg::Twist & v, std::int64_t dt_ns)
{
  const double dt = dt_ns * 1e-9;
  const double angle = v.angular.z * dt;
  const double half = angle * 0.5;
  const double chord = v.linear.x * dt * (half == 0 ? 1.0 : std::sin(half) / half);
  tf2::Quaternion rotation;
  rotation.setRPY(0, 0, angle);
  return pose * tf2::Transform(rotation, {chord * std::cos(half), chord * std::sin(half), 0});
}

void projectScan(
  const sensor_msgs::msg::LaserScan & scan, const tf2::Transform & sensor_from_scan,
  std::vector<float> & output)
{
  output.assign(kScanLength, kScanRangeMax);
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const float r = scan.ranges[i];
    // A no-return sentinel is not a physical point that can move into range.
    if (!std::isfinite(r) || r <= 0 || r < scan.range_min || r >= scan.range_max ||
      r >= kScanRangeMax)
    {
      continue;
    }
    const double angle = scan.angle_min + i * static_cast<double>(scan.angle_increment);
    const auto point = sensor_from_scan * tf2::Vector3(r * std::cos(angle), r * std::sin(angle), 0);
    const double range = std::hypot(point.x(), point.y());
    if (!std::isfinite(range) || range <= 0 || range < scan.range_min || range >= kScanRangeMax) {
      continue;
    }
    const auto bin = std::round(
      (std::atan2(point.y(), point.x()) - scan.angle_min) / scan.angle_increment);
    if (bin >= 0 && bin < output.size()) {
      auto & nearest = output[static_cast<size_t>(bin)];
      nearest = std::min(nearest, static_cast<float>(range));
    }
  }
}

void buildPeople(
  const Observation & input, const ObservationConfig & config, std::vector<float> & output)
{
  const int dim = config.input_velocity ? kPeopleDimWithVelocity : kPeopleDim;
  const int stride = dim * config.history_length;
  output.assign(config.num_people * stride, 0.0f);
  if (input.people.empty()) {
    return;
  }

  // Use the same current base pose for every slot. Name order breaks distance ties.
  const auto & frame = input.people.back().message->header.frame_id;
  std::map<std::string, std::vector<float>> tracks;
  for (size_t h = 0; h < input.people.size(); ++h) {
    const auto & msg = input.people[h].message;
    if (!msg || msg->header.frame_id != frame) {
      continue;
    }
    std::map<std::string, int> counts;
    for (const auto & person : msg->people) {
      ++counts[person.name];
    }
    for (const auto & person : msg->people) {
      if (person.name.empty() || counts.at(person.name) != 1) {
        continue;
      }
      const auto p = input.base_from_people * tf2::Vector3(person.position.x, person.position.y, 0);
      if (!std::isfinite(p.x()) || !std::isfinite(p.y())) {
        continue;
      }
      auto & track = tracks.try_emplace(person.name, stride, 0.0f).first->second;
      const size_t offset = h * dim;
      if (config.input_velocity) {
        const auto v = input.base_from_people.getBasis() *
          tf2::Vector3(person.velocity.x, person.velocity.y, 0);
        if (!std::isfinite(v.x()) || !std::isfinite(v.y())) {
          continue;
        }
        track[offset + 2] = v.x();
        track[offset + 3] = v.y();
      }
      track[offset] = p.x();
      track[offset + 1] = p.y();
      track[offset + dim - 1] = 1.0f;
    }
  }
  std::vector<const std::vector<float> *> visible;
  for (const auto & entry : tracks) {
    if (entry.second.back() > 0) {
      visible.push_back(&entry.second);
    }
  }
  const auto distance = [stride, dim](const auto * track) {
      return std::hypot((*track)[stride - dim], (*track)[stride - dim + 1]);
    };
  std::stable_sort(visible.begin(), visible.end(), [&](const auto * a, const auto * b) {
    return distance(a) < distance(b);
  });
  for (size_t i = 0; i < std::min(visible.size(), static_cast<size_t>(config.num_people)); ++i) {
    std::copy(visible[i]->begin(), visible[i]->end(), output.begin() + i * stride);
  }
}
}  // namespace

std::int64_t sourceStampNs(const std_msgs::msg::Header & header)
{
  if (header.stamp.sec < 0 || header.stamp.nanosec >= 1000000000u) {
    return -1;
  }
  return rclcpp::Time(header.stamp).nanoseconds();
}

template<class Message>
void ObservationBuffer::insert(
  History<Message> & history, typename Message::ConstSharedPtr msg, std::int64_t received_ns)
{
  const std::int64_t stamp = sourceStampNs(msg->header);
  if (stamp <= 0 || stamp < minimum_ns_) {
    return;
  }
  history.try_emplace(stamp, Sample<Message>{stamp, received_ns, std::move(msg)});
  // Bound memory even when callbacks continue while navigation is idle.
  if (history.size() > 512) {
    history.erase(history.begin());
  }
}

void ObservationBuffer::add(nav_msgs::msg::Odometry::ConstSharedPtr msg, std::int64_t received_ns)
{
  const auto & v = msg->twist.twist;
  if (!msg->header.frame_id.empty() && std::isfinite(v.linear.x) && std::isfinite(v.angular.z)) {
    insert(odom_, msg, received_ns);
  }
}

bool ObservationBuffer::add(sensor_msgs::msg::LaserScan::ConstSharedPtr msg, std::int64_t received_ns)
{
  if (msg->ranges.size() == kScanLength && std::isfinite(msg->angle_min) &&
    std::isfinite(msg->angle_increment) && msg->angle_increment > 0 &&
    std::isfinite(msg->range_min) && msg->range_min >= 0 && msg->range_max > msg->range_min)
  {
    insert(scans_, msg, received_ns);
    return true;
  }
  return false;
}

void ObservationBuffer::add(people_msgs::msg::People::ConstSharedPtr msg, std::int64_t received_ns)
{
  if (!msg->header.frame_id.empty()) {
    insert(people_, msg, received_ns);
  }
}

void ObservationBuffer::add(nav_msgs::msg::Path::ConstSharedPtr msg, std::int64_t received_ns)
{
  // Nav2 replaces the active route with each setPlan, even with an older stamp.
  // Never resume an obsolete route while waiting for a replacement to become valid.
  const auto stamp = sourceStampNs(msg->header);
  if (stamp < 0 || msg->poses.empty()) {
    plan_ = {};
  } else if (stamp >= minimum_ns_) {
    plan_ = {stamp, received_ns, std::move(msg)};
  }
}

void ObservationBuffer::discardBefore(std::int64_t source_ns)
{
  minimum_ns_ = source_ns;
  const auto discard = [source_ns](auto & history) {
      history.erase(history.begin(), history.lower_bound(source_ns));
    };
  if (plan_.source_ns < source_ns) {
    plan_ = {};
  }
  discard(odom_);
  discard(scans_);
  discard(people_);
}

Observation ObservationBuffer::select(std::int64_t control_ns, const ObservationConfig & config) const
{
  Observation result;
  result.control_ns = control_ns;
  // Gazebo also supplies unstamped plans. Use their receipt time for selection.
  if (plan_.source_ns <= control_ns && plan_.received_ns <= control_ns) {
    result.plan = plan_;
  }
  result.scan = latest(scans_, control_ns);
  for (auto it = odom_.upper_bound(control_ns); it != odom_.begin() &&
    result.odom.size() < static_cast<size_t>(config.odom_length); )
  {
    const auto & sample = (--it)->second;
    if (sample.received_ns > control_ns) {
      continue;
    }
    if (!result.odom.empty() &&
      (result.odom.back().source_ns - sample.source_ns > config.tolerance_ns ||
      sample.message->header.frame_id != result.odom.back().message->header.frame_id))
    {
      break;
    }
    result.odom.push_back(sample);
  }
  std::reverse(result.odom.begin(), result.odom.end());

  const auto newest = latest(people_, control_ns);
  if (!result.scan.message || config.history_length <= 0 ||
    !newest.message || newest.message->people.empty() ||
    control_ns - newest.source_ns > config.tolerance_ns)
  {
    return result;
  }
  result.people.resize(config.history_length);
  // Use the selected scan's period, keeping the latest detection as the time origin.
  const double scan_ns = result.scan.message->scan_time * 1e9f;
  std::int64_t period_ns;
  if (scan_ns >= 1.0 && scan_ns < static_cast<double>(std::numeric_limits<std::int64_t>::max())) {
    period_ns = static_cast<std::int64_t>(scan_ns);
  } else {
    // Some drivers leave scan_time unset. Only use scans available at the cutoff.
    const auto it = scans_.find(result.scan.source_ns);
    if (it == scans_.begin() || std::prev(it)->second.received_ns > control_ns) {
      result.people.back() = newest;
      return result;
    }
    period_ns = result.scan.source_ns - std::prev(it)->first;
  }
  for (auto it = people_.upper_bound(newest.source_ns); it != people_.begin(); ) {
    const auto & sample = (--it)->second;
    const auto age = newest.source_ns - sample.source_ns;
    const auto slot = (age + period_ns / 2) / period_ns;
    if (slot >= config.history_length) {
      break;
    }
    auto & target = result.people[config.history_length - 1 - slot];
    // Prefer the nearest stamp, breaking ties in favor of the newer one.
    const auto desired = newest.source_ns - slot * period_ns;
    if (sample.received_ns <= control_ns &&
      (!target.message || std::abs(sample.source_ns - desired) <
      std::abs(target.source_ns - desired)))
    {
      target = sample;
    }
  }
  return result;
}

const char * Observation::lookup(const tf2::BufferCore & tf, const ObservationConfig & config)
{
  if (!plan.message || odom.empty() || !scan.message) {
    return "Missing plan, odometry or scan";
  }
  if (control_ns - odom.back().source_ns > config.tolerance_ns ||
    control_ns - scan.source_ns > config.tolerance_ns)
  {
    return "Odometry or scan is stale";
  }

  struct TimedTransform
  {
    tf2::Transform pose;
    std::int64_t stamp_ns;
  };
  const auto transform = [&](const std::string & target, const std::string & source, std::int64_t at = 0) {
      auto msg = tf.lookupTransform(target, source, tf2::TimePoint(std::chrono::nanoseconds(at)));
      auto stamp = sourceStampNs(msg.header);
      // A TF stream can run slightly ahead of the local /clock. Interpolate
      // only if the buffer already brackets control time, never wait or
      // substitute a future pose. Larger jumps are rejected below.
      if (!at && stamp > control_ns && stamp - control_ns <= config.tolerance_ns) {
        msg = tf.lookupTransform(target, source, tf2::TimePoint(std::chrono::nanoseconds(control_ns)));
        stamp = sourceStampNs(msg.header);
      }
      tf2::Transform result;
      tf2::fromMsg(msg.transform, result);
      return TimedTransform{result, stamp};
    };
  const auto stale = [&](std::int64_t stamp) {
      return stamp < 0 ||
             (stamp != 0 && (stamp > control_ns || control_ns - stamp > config.tolerance_ns));
    };
  const auto & odom_frame = odom.back().message->header.frame_id;
  const auto & base = config.base_frame;
  const auto & sensor = config.scan_frame;
  if (!scan.message->header.frame_id.empty() && scan.message->header.frame_id != sensor) {
    return "Unexpected scan frame";
  }

  // CaBot's two odom adapters share the same origin and axes. The elevator
  // planner uses local/odom, while its controller subscribes to /odom.
  const auto & path_frame = plan.message->header.frame_id;
  const auto & plan_frame = path_frame.empty() ? config.map_frame :
    (path_frame == "local/odom" && odom_frame == "odom" ? odom_frame : path_frame);
  // A slow map publisher must not force the body pose back to the latest
  // common map/base time.
  const auto odom_from_plan = plan_frame == odom_frame ?
    TimedTransform{tf2::Transform::getIdentity(), 0} : transform(odom_frame, plan_frame);
  const auto odom_from_body = transform(odom_frame, base);
  const auto mount = transform(base, sensor);
  if (stale(odom_from_plan.stamp_ns) || stale(odom_from_body.stamp_ns) || stale(mount.stamp_ns)) {
    return "Plan, body or sensor transform is stale";
  }
  const auto body_tf_ns = odom_from_body.stamp_ns;
  // Limit dead reckoning to one controller cycle.
  if (body_tf_ns && control_ns - body_tf_ns > config.control_period_ns) {
    return "Body pose extrapolation limit exceeded";
  }

  const auto & twist = odom.back().message->twist.twist;
  const auto predict = [&](std::int64_t stamp) {
      return body_tf_ns ?
        advance(odom_from_body.pose, twist, stamp - body_tf_ns) : odom_from_body.pose;
    };
  const auto control_from_odom = predict(control_ns).inverse();
  base_from_plan = control_from_odom * odom_from_plan.pose;
  base_from_sensor = mount.pose;
  const auto odom_from_scan_base = scan.source_ns < body_tf_ns ?
    transform(odom_frame, base, scan.source_ns).pose : predict(scan.source_ns);
  // The CaBot offset joint can move. Use its historical transform where
  // available, holding the latest mount configuration beyond its last update.
  const auto scan_mount = scan.source_ns < mount.stamp_ns ?
    transform(base, sensor, scan.source_ns).pose : base_from_sensor;
  sensor_from_scan = base_from_sensor.inverse() * control_from_odom * odom_from_scan_base * scan_mount;

  base_from_people = base_from_plan;
  if (!people.empty()) {
    const auto & frame = people.back().message->header.frame_id;
    if (frame != plan_frame) {
      // Gazebo's pedestrian plugin uses map_global. Bring the whole history
      // into the path frame before applying the current base pose.
      const auto plan_from_people = transform(plan_frame, frame);
      if (stale(plan_from_people.stamp_ns)) {
        return "Pedestrian transform is stale";
      }
      base_from_people *= plan_from_people.pose;
    }
  }
  return nullptr;
}

bool ObservationTensors::build(const Observation & input, const ObservationConfig & config)
{
  odom.resize(2 * config.odom_length);
  const size_t padding = config.odom_length - input.odom.size();
  for (size_t i = 0; i < static_cast<size_t>(config.odom_length); ++i) {
    const auto & v = input.odom[i < padding ? 0 : i - padding].message->twist.twist;
    odom[i * 2] = v.linear.x / config.max_linear_vel;
    odom[i * 2 + 1] = v.angular.z / config.max_angular_vel;
  }

  const auto & path = input.plan.message->poses;
  double nearest_distance = std::numeric_limits<double>::infinity();
  size_t nearest = 0;
  const auto point = [&](size_t i) {
      const auto & p = path[i].pose.position;
      return input.base_from_plan * tf2::Vector3(p.x, p.y, 0);
    };
  for (size_t i = 0; i < path.size(); ++i) {
    const auto p = point(i);
    const double d = p.x() * p.x() + p.y() * p.y();
    if (d < nearest_distance) {
      nearest = i;
      nearest_distance = d;
    }
  }
  plan.resize(2 * config.plan_length);
  for (size_t i = 0; i < static_cast<size_t>(config.plan_length); ++i) {
    const auto p = point(std::min(nearest + i, path.size() - 1));
    plan[2 * i] = p.x();
    plan[2 * i + 1] = p.y();
  }
  projectScan(*input.scan.message, input.sensor_from_scan, scan);
  buildPeople(input, config, people);
  const auto finite = [](const auto & values) {
      return std::all_of(values.begin(), values.end(), [](float v) {return std::isfinite(v);});
    };
  return finite(odom) && finite(plan) && finite(people);
}

}  // namespace cabot_dnn_controller
