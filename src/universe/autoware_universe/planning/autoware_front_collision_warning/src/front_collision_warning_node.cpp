// Copyright 2026 BYD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/front_collision_warning/risk_evaluator.hpp"

#include <autoware_control_msgs/msg/safety_state.hpp>
#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/shape.hpp>
#include <autoware_perception_msgs/msg/tracked_object_kinematics.hpp>
#include <autoware_perception_msgs/msg/tracked_objects.hpp>
#include <autoware_utils_uuid/uuid_helper.hpp>
#include <autoware_vehicle_info_utils/vehicle_info_utils.hpp>
#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_vehicle_msgs/msg/velocity_report.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/utils.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace autoware::front_collision_warning
{

using autoware_control_msgs::msg::SafetyState;
using autoware_perception_msgs::msg::ObjectClassification;
using autoware_perception_msgs::msg::Shape;
using autoware_perception_msgs::msg::TrackedObject;
using autoware_perception_msgs::msg::TrackedObjectKinematics;
using autoware_perception_msgs::msg::TrackedObjects;
using autoware_vehicle_msgs::msg::ControlModeReport;
using autoware_vehicle_msgs::msg::VelocityReport;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

class FrontCollisionWarningNode : public rclcpp::Node
{
public:
  FrontCollisionWarningNode()
  : Node("front_collision_warning")
  {
    const auto vehicle_info =
      autoware::vehicle_info_utils::VehicleInfoUtils(*this).getVehicleInfo();
    parameters_.ego_front_offset = vehicle_info.max_longitudinal_offset_m;
    parameters_.ego_half_width = vehicle_info.vehicle_width_m * 0.5;
    parameters_.front_margin = declare_parameter<double>("front_margin", 0.0);
    parameters_.lateral_margin = declare_parameter<double>("lateral_margin", 0.5);
    parameters_.max_longitudinal_gap = declare_parameter<double>("max_longitudinal_gap", 8.0);
    parameters_.critical_longitudinal_gap =
      declare_parameter<double>("critical_longitudinal_gap", 1.5);
    parameters_.warning_longitudinal_gap =
      declare_parameter<double>("warning_longitudinal_gap", 3.0);
    parameters_.min_closing_speed = declare_parameter<double>("min_closing_speed", 0.2);
    parameters_.max_ttc = declare_parameter<double>("max_ttc", 3.0);
    parameters_.warning_max_ttc = declare_parameter<double>("warning_max_ttc", 4.5);
    parameters_.prediction_time_step = declare_parameter<double>("prediction_time_step", 0.1);
    parameters_.critical_corridor_check_horizon =
      declare_parameter<double>("critical_corridor_check_horizon", 0.5);
    parameters_.ego_stop_hold_time = declare_parameter<double>("ego_stop_hold_time", 0.5);
    parameters_.on_time_buffer = declare_parameter<double>("on_time_buffer", 0.3);
    parameters_.off_time_buffer = declare_parameter<double>("off_time_buffer", 0.5);
    parameters_.enable_warning_level = declare_parameter<bool>("enable_warning_level", false);

    stopped_speed_threshold_ = declare_parameter<double>("stopped_speed_threshold", 0.1);
    input_timeout_ = declare_parameter<double>("input_timeout", 0.5);
    max_message_delay_ = declare_parameter<double>("max_message_delay", 1.0);
    tf_timeout_ = declare_parameter<double>("tf_timeout", 0.05);
    warning_publish_rate_ = declare_parameter<double>("warning_publish_rate", 5.0);
    normal_publish_rate_ = declare_parameter<double>("normal_publish_rate", 0.0);
    publish_debug_markers_ = declare_parameter<bool>("publish_debug_markers", true);
    min_classification_probability_ =
      declare_parameter<double>("min_classification_probability", 0.3);
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");

    const auto class_names = declare_parameter<std::vector<std::string>>(
      "target_classes", {"CAR", "TRUCK", "BUS", "TRAILER", "UNKNOWN"});
    parseTargetClasses(class_names);

    validateParameters();
    state_machine_ = std::make_unique<WarningStateMachine>(parameters_);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    objects_sub_ = create_subscription<TrackedObjects>(
      "~/input/objects", rclcpp::QoS{1},
      [this](TrackedObjects::ConstSharedPtr msg) {
        objects_ = std::move(msg);
        objects_received_at_ = now();
      });
    velocity_sub_ = create_subscription<VelocityReport>(
      "~/input/velocity", rclcpp::QoS{1},
      [this](VelocityReport::ConstSharedPtr msg) {
        velocity_ = std::move(msg);
        velocity_received_at_ = now();
      });
    control_mode_sub_ = create_subscription<ControlModeReport>(
      "~/input/control_mode", rclcpp::QoS{1},
      [this](ControlModeReport::ConstSharedPtr msg) {
        control_mode_ = std::move(msg);
        control_mode_received_at_ = now();
      });
    warning_pub_ = create_publisher<SafetyState>("~/output/state", rclcpp::QoS{1});
    if (publish_debug_markers_) {
      debug_markers_pub_ = create_publisher<MarkerArray>("~/debug/markers", rclcpp::QoS{1});
    }

    timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::milliseconds{100}, [this]() {onTimer();});
  }

private:
  struct TargetDetails
  {
    Risk risk;
    VehicleObservation observation;
    std::string uuid;
  };

  void parseTargetClasses(const std::vector<std::string> & class_names)
  {
    target_labels_.clear();
    for (const auto & name : class_names) {
      if (name == "UNKNOWN") {
        target_labels_.insert(ObjectClassification::UNKNOWN);
      } else if (name == "CAR") {
        target_labels_.insert(ObjectClassification::CAR);
      } else if (name == "TRUCK") {
        target_labels_.insert(ObjectClassification::TRUCK);
      } else if (name == "BUS") {
        target_labels_.insert(ObjectClassification::BUS);
      } else if (name == "TRAILER") {
        target_labels_.insert(ObjectClassification::TRAILER);
      } else if (name == "MOTORCYCLE") {
        target_labels_.insert(ObjectClassification::MOTORCYCLE);
      } else if (name == "BICYCLE") {
        target_labels_.insert(ObjectClassification::BICYCLE);
      } else if (name == "PEDESTRIAN") {
        target_labels_.insert(ObjectClassification::PEDESTRIAN);
      } else {
        RCLCPP_WARN(get_logger(), "Unknown target class ignored: %s", name.c_str());
      }
    }
  }

  void validateParameters() const
  {
    const bool all_finite =
      std::isfinite(parameters_.ego_front_offset) && std::isfinite(parameters_.ego_half_width) &&
      std::isfinite(parameters_.front_margin) && std::isfinite(parameters_.lateral_margin) &&
      std::isfinite(parameters_.max_longitudinal_gap) &&
      std::isfinite(parameters_.critical_longitudinal_gap) &&
      std::isfinite(parameters_.warning_longitudinal_gap) &&
      std::isfinite(parameters_.min_closing_speed) && std::isfinite(parameters_.max_ttc) &&
      std::isfinite(parameters_.warning_max_ttc) &&
      std::isfinite(parameters_.prediction_time_step) &&
      std::isfinite(parameters_.critical_corridor_check_horizon) &&
      std::isfinite(parameters_.ego_stop_hold_time) &&
      std::isfinite(parameters_.on_time_buffer) && std::isfinite(parameters_.off_time_buffer) &&
      std::isfinite(stopped_speed_threshold_) && std::isfinite(input_timeout_) &&
      std::isfinite(max_message_delay_) && std::isfinite(tf_timeout_) &&
      std::isfinite(warning_publish_rate_) && std::isfinite(normal_publish_rate_) &&
      std::isfinite(min_classification_probability_);

    if (
      !all_finite || base_frame_.empty() || target_labels_.empty() ||
      parameters_.front_margin < 0.0 || parameters_.lateral_margin < 0.0 ||
      parameters_.max_longitudinal_gap <= 0.0 || parameters_.critical_longitudinal_gap < 0.0 ||
      parameters_.critical_longitudinal_gap > parameters_.max_longitudinal_gap ||
      parameters_.warning_longitudinal_gap < parameters_.critical_longitudinal_gap ||
      parameters_.warning_longitudinal_gap > parameters_.max_longitudinal_gap ||
      parameters_.min_closing_speed <= 0.0 || parameters_.max_ttc <= 0.0 ||
      parameters_.warning_max_ttc < parameters_.max_ttc ||
      parameters_.prediction_time_step <= 0.0 ||
      parameters_.critical_corridor_check_horizon < 0.0 ||
      parameters_.ego_stop_hold_time < 0.0 || parameters_.on_time_buffer < 0.0 ||
      parameters_.off_time_buffer < 0.0 || stopped_speed_threshold_ < 0.0 ||
      input_timeout_ <= 0.0 || max_message_delay_ <= 0.0 || tf_timeout_ < 0.0 ||
      warning_publish_rate_ <= 0.0 || normal_publish_rate_ < 0.0 ||
      min_classification_probability_ < 0.0 || min_classification_probability_ > 1.0)
    {
      throw std::invalid_argument("front collision warning parameters are out of range");
    }
  }

  bool isTargetObject(const TrackedObject & object) const
  {
    if (object.classification.empty()) {
      return target_labels_.count(ObjectClassification::UNKNOWN) > 0;
    }
    const auto best = std::max_element(
      object.classification.begin(), object.classification.end(),
      [](const auto & lhs, const auto & rhs) {return lhs.probability < rhs.probability;});
    if (target_labels_.count(best->label) == 0) {
      return false;
    }
    if (best->label == ObjectClassification::UNKNOWN) {
      return true;
    }
    return best->probability >= min_classification_probability_;
  }

  static bool extractDimensions(const Shape & shape, double & length, double & width)
  {
    if (shape.type == Shape::BOUNDING_BOX) {
      length = shape.dimensions.x;
      width = shape.dimensions.y;
      return length > 0.0 && width > 0.0;
    }
    if (shape.type == Shape::CYLINDER) {
      const double diameter = shape.dimensions.x;
      length = diameter;
      width = diameter;
      return diameter > 0.0;
    }
    if (shape.type == Shape::POLYGON) {
      if (!shape.footprint.points.empty()) {
        double min_x = std::numeric_limits<double>::infinity();
        double max_x = -std::numeric_limits<double>::infinity();
        double min_y = std::numeric_limits<double>::infinity();
        double max_y = -std::numeric_limits<double>::infinity();
        for (const auto & pt : shape.footprint.points) {
          if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
            continue;
          }
          min_x = std::min(min_x, static_cast<double>(pt.x));
          max_x = std::max(max_x, static_cast<double>(pt.x));
          min_y = std::min(min_y, static_cast<double>(pt.y));
          max_y = std::max(max_y, static_cast<double>(pt.y));
        }
        if (std::isfinite(min_x) && std::isfinite(max_x) &&
          std::isfinite(min_y) && std::isfinite(max_y))
        {
          length = max_x - min_x;
          width = max_y - min_y;
          if (length > 0.0 && width > 0.0) {
            return true;
          }
        }
      }
      length = shape.dimensions.x;
      width = shape.dimensions.y;
      return length > 0.0 && width > 0.0;
    }
    return false;
  }

  std::optional<geometry_msgs::msg::TransformStamped> lookupToBaseTransform(
    const std::string & source_frame, const rclcpp::Time & stamp)
  {
    const auto timeout = rclcpp::Duration::from_seconds(tf_timeout_);
    try {
      return tf_buffer_->lookupTransform(base_frame_, source_frame, stamp, timeout);
    } catch (const tf2::TransformException & ex) {
      try {
        return tf_buffer_->lookupTransform(base_frame_, source_frame, tf2::TimePointZero);
      } catch (const tf2::TransformException & fallback_ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Failed to transform tracked objects from '%s' to '%s': %s (fallback: %s)",
          source_frame.c_str(), base_frame_.c_str(), ex.what(), fallback_ex.what());
        return std::nullopt;
      }
    }
  }

  std::optional<TargetDetails> findRisk()
  {
    if (!objects_) {
      return std::nullopt;
    }

    std::optional<geometry_msgs::msg::TransformStamped> transform;
    const bool need_transform = (objects_->header.frame_id != base_frame_);
    if (need_transform) {
      if (objects_->header.frame_id.empty()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "TrackedObjects message has empty frame_id");
        return std::nullopt;
      }
      transform = lookupToBaseTransform(
        objects_->header.frame_id, rclcpp::Time(objects_->header.stamp));
      if (!transform) {
        return std::nullopt;
      }
    }

    std::vector<VehicleObservation> observations;
    std::vector<std::string> uuids;
    observations.reserve(objects_->objects.size());
    uuids.reserve(objects_->objects.size());

    for (const auto & object : objects_->objects) {
      if (!isTargetObject(object)) {
        continue;
      }
      double length = 0.0;
      double width = 0.0;
      if (!extractDimensions(object.shape, length, width)) {
        continue;
      }

      geometry_msgs::msg::Pose pose_in_base = object.kinematics.pose_with_covariance.pose;
      if (need_transform) {
        tf2::doTransform(pose_in_base, pose_in_base, *transform);
      }

      const auto & twist = object.kinematics.twist_with_covariance.twist;
      const bool orientation_available =
        object.kinematics.orientation_availability != TrackedObjectKinematics::UNAVAILABLE;

      // Autoware TrackedObject twist is expressed in the object's local frame, so rotating by the
      // transformed pose yaw in base_frame produces the velocity in base_frame without double rotation.
      observations.push_back(
        VehicleObservation{
          pose_in_base.position.x,
          pose_in_base.position.y,
          tf2::getYaw(pose_in_base.orientation),
          length,
          width,
          twist.linear.x,
          twist.linear.y,
          object.kinematics.is_stationary,
          orientation_available,
          false});
      uuids.push_back(autoware_utils_uuid::to_hex_string(object.object_id));
    }

    const auto risk = evaluateRisk(observations, velocity_->longitudinal_velocity, parameters_);
    if (!risk) {
      return std::nullopt;
    }
    return TargetDetails{*risk, observations.at(risk->index), uuids.at(risk->index)};
  }

  bool isFresh(
    const std::optional<rclcpp::Time> & received_at, const builtin_interfaces::msg::Time & msg_stamp,
    const rclcpp::Time & current_time) const
  {
    if (!received_at) {
      return false;
    }
    const double receive_age = (current_time - *received_at).seconds();
    if (receive_age < 0.0 || receive_age > input_timeout_) {
      return false;
    }
    if (msg_stamp.sec != 0 || msg_stamp.nanosec != 0) {
      const double msg_age = (current_time - rclcpp::Time(msg_stamp)).seconds();
      if (msg_age < -0.5 || msg_age > max_message_delay_) {
        return false;
      }
    }
    return true;
  }

  static uint8_t toSafetyState(const RiskLevel level)
  {
    switch (level) {
      case RiskLevel::EMERGENCY:
        return SafetyState::EMERGENCY;
      case RiskLevel::WARNING:
        return SafetyState::WARNING;
      case RiskLevel::NORMAL:
      default:
        return SafetyState::NORMAL;
    }
  }

  void publishState(const RiskLevel level, const double distance)
  {
    SafetyState message;
    message.current_state = toSafetyState(level);
    message.distance = static_cast<float>(distance);
    warning_pub_->publish(message);
  }

  void publishDebugMarkers(
    const rclcpp::Time & stamp, const RiskLevel active_level,
    const std::optional<TargetDetails> & target)
  {
    if (!debug_markers_pub_) {
      return;
    }

    MarkerArray array;
    const double ego_front_x = parameters_.ego_front_offset + parameters_.front_margin;
    const double corridor_width = 2.0 * (parameters_.ego_half_width + parameters_.lateral_margin);

    // 1. Monitoring corridor box
    Marker corridor;
    corridor.header.frame_id = base_frame_;
    corridor.header.stamp = stamp;
    corridor.ns = "fcw_corridor";
    corridor.id = 0;
    corridor.type = Marker::CUBE;
    corridor.action = Marker::ADD;
    corridor.pose.position.x = ego_front_x + 0.5 * parameters_.max_longitudinal_gap;
    corridor.pose.position.y = 0.0;
    corridor.pose.position.z = 0.25;
    corridor.pose.orientation.w = 1.0;
    corridor.scale.x = parameters_.max_longitudinal_gap;
    corridor.scale.y = corridor_width;
    corridor.scale.z = 0.05;
    if (active_level == RiskLevel::EMERGENCY) {
      corridor.color.r = 1.0F;
      corridor.color.g = 0.1F;
      corridor.color.b = 0.1F;
      corridor.color.a = 0.35F;
    } else if (active_level == RiskLevel::WARNING) {
      corridor.color.r = 1.0F;
      corridor.color.g = 0.7F;
      corridor.color.b = 0.0F;
      corridor.color.a = 0.30F;
    } else {
      corridor.color.r = 0.1F;
      corridor.color.g = 0.8F;
      corridor.color.b = 0.2F;
      corridor.color.a = 0.15F;
    }
    array.markers.push_back(corridor);

    // 2. Target OBB, predicted path, and TTC text
    if (target) {
      Marker obj_box;
      obj_box.header.frame_id = base_frame_;
      obj_box.header.stamp = stamp;
      obj_box.ns = "fcw_target";
      obj_box.id = 1;
      obj_box.type = Marker::CUBE;
      obj_box.action = Marker::ADD;
      obj_box.pose.position.x = target->observation.x;
      obj_box.pose.position.y = target->observation.y;
      obj_box.pose.position.z = 0.75;
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, target->observation.yaw);
      obj_box.pose.orientation = tf2::toMsg(q);
      obj_box.scale.x = target->observation.length;
      obj_box.scale.y = target->observation.width;
      obj_box.scale.z = 1.5;
      obj_box.color.r = 1.0F;
      obj_box.color.g = (target->risk.level == RiskLevel::EMERGENCY) ? 0.0F : 0.6F;
      obj_box.color.b = 0.0F;
      obj_box.color.a = 0.6F;
      array.markers.push_back(obj_box);

      Marker line;
      line.header.frame_id = base_frame_;
      line.header.stamp = stamp;
      line.ns = "fcw_prediction";
      line.id = 2;
      line.type = Marker::ARROW;
      line.action = Marker::ADD;
      geometry_msgs::msg::Point p0;
      p0.x = target->observation.x;
      p0.y = target->observation.y;
      p0.z = 0.8;
      geometry_msgs::msg::Point p1;
      p1.x = target->risk.predicted_hit_x;
      p1.y = target->risk.predicted_hit_y;
      p1.z = 0.8;
      line.points.push_back(p0);
      line.points.push_back(p1);
      line.scale.x = 0.1;
      line.scale.y = 0.2;
      line.scale.z = 0.2;
      line.color.r = 1.0F;
      line.color.g = 0.9F;
      line.color.b = 0.0F;
      line.color.a = 0.9F;
      array.markers.push_back(line);

      Marker text;
      text.header.frame_id = base_frame_;
      text.header.stamp = stamp;
      text.ns = "fcw_text";
      text.id = 3;
      text.type = Marker::TEXT_VIEW_FACING;
      text.action = Marker::ADD;
      text.pose.position.x = target->observation.x;
      text.pose.position.y = target->observation.y;
      text.pose.position.z = 2.0;
      text.scale.z = 0.4;
      text.color.r = 1.0F;
      text.color.g = 1.0F;
      text.color.b = 1.0F;
      text.color.a = 1.0F;
      char buf[128];
      std::snprintf(
        buf, sizeof(buf), "FCW %s\ngap=%.2fm ttc=%.2fs v=%.2fm/s",
        target->risk.level == RiskLevel::EMERGENCY ? "EMERG" : "WARN",
        target->risk.gap, target->risk.ttc, target->risk.closing_speed);
      text.text = buf;
      array.markers.push_back(text);
    } else {
      for (const auto & [ns, id] : std::vector<std::pair<std::string, int>>{
             {"fcw_target", 1}, {"fcw_prediction", 2}, {"fcw_text", 3}})
      {
        Marker del;
        del.header.frame_id = base_frame_;
        del.header.stamp = stamp;
        del.ns = ns;
        del.id = id;
        del.action = Marker::DELETE;
        array.markers.push_back(del);
      }
    }

    debug_markers_pub_->publish(array);
  }

  void onTimer()
  {
    const auto stamp = now();
    if (last_timer_stamp_ && stamp < *last_timer_stamp_) {
      state_machine_->reset();
      last_warning_publish_.reset();
      last_normal_publish_.reset();
      last_target_.reset();
      active_level_ = RiskLevel::NORMAL;
    }
    last_timer_stamp_ = stamp;

    const bool inputs_fresh = objects_ && velocity_ && control_mode_ &&
      isFresh(objects_received_at_, objects_->header.stamp, stamp) &&
      isFresh(velocity_received_at_, velocity_->header.stamp, stamp) &&
      isFresh(control_mode_received_at_, control_mode_->stamp, stamp);
    const bool autonomous =
      inputs_fresh && control_mode_->mode == ControlModeReport::AUTONOMOUS;
    const bool stopped =
      inputs_fresh && std::abs(velocity_->longitudinal_velocity) <= stopped_speed_threshold_;

    std::optional<TargetDetails> target;
    if (inputs_fresh && autonomous && stopped) {
      target = findRisk();
      if (target) {
        last_target_ = target;
      }
    } else {
      last_target_.reset();
    }

    const RiskLevel prev_level = active_level_;
    const RiskLevel raw_level = target ? target->risk.level : RiskLevel::NORMAL;
    active_level_ = state_machine_->updateLevel(
      stamp.seconds(), autonomous, stopped, inputs_fresh, raw_level);

    if (!published_initial_state_) {
      publishState(RiskLevel::NORMAL, -1.0);
      published_initial_state_ = true;
      last_normal_publish_ = stamp;
    }

    if (active_level_ != RiskLevel::NORMAL) {
      const double publish_period = 1.0 / warning_publish_rate_;
      const bool level_changed = (active_level_ != prev_level);
      const bool period_elapsed =
        !last_warning_publish_ || (stamp - *last_warning_publish_).seconds() >= publish_period;
      if (level_changed || period_elapsed) {
        const auto & active_target = target ? target : last_target_;
        publishState(active_level_, active_target ? active_target->risk.gap : -1.0);
        last_warning_publish_ = stamp;
      }
      if (level_changed && last_target_) {
        RCLCPP_WARN(
          get_logger(),
          "front collision warning %s: object=%s gap=%.2f m closing=%.2f m/s ttc=%.2f s",
          active_level_ == RiskLevel::EMERGENCY ? "EMERGENCY" : "WARNING",
          last_target_->uuid.c_str(), last_target_->risk.gap, last_target_->risk.closing_speed,
          last_target_->risk.ttc);
      }
    } else {
      if (prev_level != RiskLevel::NORMAL) {
        publishState(RiskLevel::NORMAL, -1.0);
        RCLCPP_INFO(get_logger(), "front collision warning OFF");
        last_warning_publish_.reset();
        last_target_.reset();
        last_normal_publish_ = stamp;
      } else if (normal_publish_rate_ > 0.0) {
        const double normal_period = 1.0 / normal_publish_rate_;
        if (!last_normal_publish_ || (stamp - *last_normal_publish_).seconds() >= normal_period) {
          publishState(RiskLevel::NORMAL, -1.0);
          last_normal_publish_ = stamp;
        }
      }
      if (!target) {
        last_target_.reset();
      }
    }

    publishDebugMarkers(stamp, active_level_, target ? target : last_target_);
  }

  Parameters parameters_;
  double stopped_speed_threshold_{0.1};
  double input_timeout_{0.5};
  double max_message_delay_{1.0};
  double tf_timeout_{0.05};
  double warning_publish_rate_{5.0};
  double normal_publish_rate_{0.0};
  bool publish_debug_markers_{true};
  double min_classification_probability_{0.3};
  std::string base_frame_{"base_link"};
  std::unordered_set<uint8_t> target_labels_;
  std::unique_ptr<WarningStateMachine> state_machine_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  TrackedObjects::ConstSharedPtr objects_;
  VelocityReport::ConstSharedPtr velocity_;
  ControlModeReport::ConstSharedPtr control_mode_;
  std::optional<rclcpp::Time> objects_received_at_;
  std::optional<rclcpp::Time> velocity_received_at_;
  std::optional<rclcpp::Time> control_mode_received_at_;
  std::optional<rclcpp::Time> last_warning_publish_;
  std::optional<rclcpp::Time> last_normal_publish_;
  std::optional<rclcpp::Time> last_timer_stamp_;
  std::optional<TargetDetails> last_target_;
  bool published_initial_state_{false};
  RiskLevel active_level_{RiskLevel::NORMAL};

  rclcpp::Subscription<TrackedObjects>::SharedPtr objects_sub_;
  rclcpp::Subscription<VelocityReport>::SharedPtr velocity_sub_;
  rclcpp::Subscription<ControlModeReport>::SharedPtr control_mode_sub_;
  rclcpp::Publisher<SafetyState>::SharedPtr warning_pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr debug_markers_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace autoware::front_collision_warning

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<autoware::front_collision_warning::FrontCollisionWarningNode>());
  rclcpp::shutdown();
  return 0;
}
