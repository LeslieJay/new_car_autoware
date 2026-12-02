// Copyright 2026 BYD
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/behavior_path_planner_common/utils/path_utils.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/recovery_geometry.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/scene.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/utils.hpp"

#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/ros/uuid_helper.hpp>

#include <tf2/utils.h>

#include <algorithm>
#include <cmath>
#include <set>

namespace autoware::behavior_path_planner
{
namespace
{
static_recovery::Point point(const geometry_msgs::msg::Pose & p)
{
  return {p.position.x, p.position.y, tf2::getYaw(p.orientation)};
}
}  // namespace
std::vector<static_recovery::Point> static_recovery::toOutline(
  const autoware_perception_msgs::msg::Shape & shape, const geometry_msgs::msg::Pose & pose)
{
  std::vector<static_recovery::Point> out;
  const auto polygon = autoware_utils::to_polygon2d(pose, shape);
  for (const auto & p : polygon.outer()) out.push_back({p.x(), p.y()});
  return out;
}
bool helper::static_obstacle_avoidance::AvoidanceHelper::setPreviousRecoveryPath(
  const PathWithLaneId & reference, const ShiftedPath & recovered)
{
  using autoware::motion_utils::calcLongitudinalOffsetToSegment;
  using autoware::motion_utils::findNearestSegmentIndex;

  const auto & points = recovered.path.points;
  if (
    reference.points.size() < 2 || points.size() < 2 ||
    points.size() != recovered.shift_length.size()) {
    return false;
  }

  const auto reference_s =
    autoware::behavior_path_planner::utils::calcPathArcLengthArray(reference);
  if (!std::isfinite(reference_s.back()) || reference_s.back() <= 0.0) return false;

  // Project in this direction so a changing lateral offset cannot pull a reference
  // sample forward or back along the shifted path.
  std::vector<double> recovered_s;
  recovered_s.reserve(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    const auto & position = points[i].point.pose.position;
    if (
      !std::isfinite(position.x) || !std::isfinite(position.y) ||
      !std::isfinite(recovered.shift_length[i])) {
      return false;
    }
    const auto segment = findNearestSegmentIndex(reference.points, position);
    const double offset = calcLongitudinalOffsetToSegment(reference.points, segment, position);
    if (!std::isfinite(offset)) return false;
    const double station =
      std::clamp(reference_s[segment] + offset, reference_s[segment], reference_s[segment + 1]);
    // Clamp small reversals at segment joins and keep interpolation ordered.
    recovered_s.push_back(recovered_s.empty() ? station : std::max(recovered_s.back(), station));
  }
  if (recovered_s.front() >= recovered_s.back()) return false;

  ShiftedPath aligned{reference, {}};
  aligned.shift_length.reserve(reference_s.size());
  for (size_t i = 0; i < reference_s.size(); ++i) {
    const auto upper = std::upper_bound(recovered_s.begin(), recovered_s.end(), reference_s[i]);
    const size_t hi = std::distance(recovered_s.begin(), upper);
    const size_t lo = hi == 0 ? 0 : hi - 1;
    auto & output = aligned.path.points[i].point;
    output = points[lo].point;
    double shift = recovered.shift_length[lo];
    if (hi > 0 && hi < points.size()) {
      const double ratio = (reference_s[i] - recovered_s[lo]) / (recovered_s[hi] - recovered_s[lo]);
      output.pose = autoware_utils::calc_interpolated_pose(
        points[lo].point.pose, points[hi].point.pose, ratio, false);
      output.longitudinal_velocity_mps = std::min(
        points[lo].point.longitudinal_velocity_mps, points[hi].point.longitudinal_velocity_mps);
      shift += ratio * (recovered.shift_length[hi] - shift);
    }
    aligned.shift_length.push_back(shift);
  }

  // Construct the complete snapshot before replacing any indexed history.
  auto linear = aligned;
  auto reference_copy = reference;
  prev_reference_path_ = std::move(reference_copy);
  prev_linear_shift_path_ = std::move(linear);
  prev_spline_shift_path_ = std::move(aligned);
  return true;
}

void StaticObstacleAvoidanceModule::applyExecutingRecovery(ShiftedPath & path)
{
  recovery_result_ = {};
  if (
    getCurrentStatus() != ModuleStatus::RUNNING ||
    (!helper_->isShifted() && !executing_recovery_.active()))
    return;
  if (avoid_data_.reference_path.points.size() < 2 || path.path.points.size() < 2) return;
  static_recovery::Input input;
  input.now = clock_->now().seconds();
  const double speed_limit =
    planner_data_->external_limit_max_velocity
      ? std::clamp<double>(planner_data_->external_limit_max_velocity->max_velocity, 0.0, 2.0)
      : 2.0;
  const auto limited_velocity = [&](double velocity) {
    return std::copysign(std::min(std::abs(velocity), speed_limit), velocity);
  };
  input.ego = point(getEgoPose());
  input.speed = planner_data_->self_odometry->twist.twist.linear.x;
  const auto & vehicle = planner_data_->parameters.vehicle_info;
  input.front = vehicle.max_longitudinal_offset_m;
  input.rear = -vehicle.min_longitudinal_offset_m;
  input.width = vehicle.vehicle_width_m;
  input.wheel_base = vehicle.wheel_base_m;
  input.max_steer = vehicle.max_steer_angle_rad;
  input.max_lateral_acc = helper_->getLateralMaxAccelLimit();
  input.max_lateral_jerk = helper_->getLateralMaxJerkLimit();
  input.max_left_shift = parameters_->max_left_shift_length;
  input.max_right_shift = parameters_->max_right_shift_length;
  input.road_margin = parameters_->hard_drivable_bound_margin;
  input.return_deadline = avoid_data_.to_return_point;
  // Approval belongs to the already RUNNING maneuver, not to a newly rotated candidate UUID.
  // Auto-mode may search while its previous geometry is unsafe; explicit RTC rejection still wins.
  input.approved = false;
  const auto direction = helper_->getEgoShift() > 0.0 ? std::string("left") : std::string("right");
  const auto & registered = direction == "left" ? left_shift_array_ : right_shift_array_;
  const auto & rtc = rtc_interface_ptr_map_.at(direction);
  for (const auto & line : registered) {
    if (rtc->isRegistered(line.uuid) && !rtc->isTerminated(line.uuid)) {
      input.approved |= !rtc->isRTCEnabled(line.uuid) || rtc->isActivated(line.uuid);
      if (rtc->isForceDeactivated(line.uuid)) input.approved = false;
    }
  }
  input.approved &= !force_deactivated_ && !avoid_data_.force_deactivated;
  const auto age_ok = [&](const auto & stamp) {
    const double age = input.now - rclcpp::Time(stamp).seconds();
    return age >= -0.1 && age <= parameters_->executing_path_recovery.data_timeout;
  };
  input.fresh = planner_data_->dynamic_object &&
                age_ok(planner_data_->dynamic_object->header.stamp) &&
                age_ok(planner_data_->self_odometry->header.stamp);
  for (const auto & p : avoid_data_.reference_path.points) {
    auto q = point(p.point.pose);
    q.velocity = limited_velocity(p.point.longitudinal_velocity_mps);
    input.reference.push_back(q);
  }
  for (size_t i = 1; i + 1 < input.reference.size(); ++i) {
    const auto & a = input.reference[i - 1];
    const auto & b = input.reference[i + 1];
    input.reference[i].curvature = autoware_utils::normalize_radian(b.yaw - a.yaw) /
                                   std::max(1e-6, std::hypot(b.x - a.x, b.y - a.y));
  }
  for (size_t i = 0; i < path.path.points.size(); ++i) {
    auto q = point(path.path.points[i].point.pose);
    q.velocity = limited_velocity(path.path.points[i].point.longitudinal_velocity_mps);
    q.shift = i < path.shift_length.size() ? path.shift_length[i] : 0;
    if (i > 0 && i + 1 < path.path.points.size()) {
      const auto & a = path.path.points[i - 1].point.pose;
      const auto & b = path.path.points[i + 1].point.pose;
      q.curvature =
        autoware_utils::normalize_radian(tf2::getYaw(b.orientation) - tf2::getYaw(a.orientation)) /
        std::max(1e-6, autoware_utils::calc_distance2d(a, b));
    }
    input.path.push_back(q);
  }
  const auto ego_index = planner_data_->findEgoIndex(path.path.points);
  // Use measured yaw rate while moving. At standstill the ratio is undefined;
  // retain the current path curvature as the conservative continuation boundary.
  input.ego.curvature = std::abs(input.speed) > 0.05
                          ? planner_data_->self_odometry->twist.twist.angular.z / input.speed
                          : input.path[ego_index].curvature;
  const auto & lines = path_shifter_.getShiftLines();
  // Select by increasing end index explicitly: the legacy getLastShiftLine()
  // comparator selects the earliest segment, which is often the outward shift.
  const auto last = std::max_element(
    lines.begin(), lines.end(),
    [](const auto & a, const auto & b) { return a.end_idx < b.end_idx; });
  input.original_return_end =
    point(last != lines.end() ? last->end : avoid_data_.reference_path.points.back().point.pose);
  if (last != lines.end()) {
    input.return_transition_length = std::max(
      3.0, std::abs(
             autoware::motion_utils::calcSignedArcLength(
               avoid_data_.reference_path.points, last->start.position, last->end.position)));
  }
  // These are the legal expanded road boundaries, not the per-target preferred-side margin.
  for (const auto & p : avoid_data_.left_bound) input.left_bound.push_back({p.x, p.y});
  for (const auto & p : avoid_data_.right_bound) input.right_bound.push_back({p.x, p.y});
  if (planner_data_->dynamic_object) {
    const auto & objects = *planner_data_->dynamic_object;
    const double stamp = rclcpp::Time(objects.header.stamp).seconds();
    const bool new_observation = stamp > recovery_observation_stamp_;
    std::set<std::string> seen;
    for (const auto & object : objects.objects) {
      const auto id = autoware_utils_uuid::to_hex_string(object.object_id);
      seen.insert(id);
      const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
      const auto & twist = object.kinematics.initial_twist_with_covariance.twist;
      const auto label = utils::getHighestProbLabel(object.classification);
      const auto parameter = parameters_->object_parameters.find(label);
      if (parameter == parameters_->object_parameters.end()) continue;
      const auto & config = parameter->second;
      const double speed = std::hypot(twist.linear.x, twist.linear.y);
      auto & observation = recovery_observations_[id];
      if (new_observation) {
        if (
          observation.count == 0 || stamp - observation.last > 0.3 || stamp < observation.last ||
          speed > std::min(0.05, config.moving_speed_threshold) ||
          autoware_utils::calc_distance2d(observation.position, pose.position) > 0.1) {
          observation = {pose.position, stamp, stamp, 1};
        } else {
          observation.last = stamp;
          ++observation.count;
        }
      }
      static_recovery::Obstacle obstacle;
      obstacle.id = id;
      obstacle.polygon = static_recovery::toOutline(object.shape, pose);
      obstacle.speed = speed;
      obstacle.hard_margin =
        std::max(config.lateral_hard_margin, config.lateral_hard_margin_for_parked_vehicle);
      obstacle.longitudinal_margin = config.longitudinal_margin;
      obstacle.stationary = speed <= std::min(0.05, config.moving_speed_threshold) &&
                            observation.count >= 3 && stamp - observation.first >= 0.2;
      // Vulnerable road users are checked but never assumed to be fixed return-extension targets.
      using C = autoware_perception_msgs::msg::ObjectClassification;
      if (label == C::PEDESTRIAN || label == C::BICYCLE || label == C::MOTORCYCLE)
        obstacle.stationary = false;
      for (const auto & prediction : object.kinematics.predicted_paths) {
        const double dt = rclcpp::Duration(prediction.time_step).seconds();
        for (size_t j = 0; j < prediction.path.size(); ++j) {
          const double t = stamp + double(j) * dt - input.now;
          if (t >= 0)
            obstacle.predictions.push_back(
              {t, static_recovery::toOutline(object.shape, prediction.path[j])});
        }
      }
      input.obstacles.push_back(std::move(obstacle));
    }
    if (new_observation) {
      recovery_observation_stamp_ = stamp;
      for (auto it = recovery_observations_.begin(); it != recovery_observations_.end();) {
        if (!seen.count(it->first) && stamp - it->second.last > 0.5)
          it = recovery_observations_.erase(it);
        else
          ++it;
      }
    }
  }
  recovery_result_ = executing_recovery_.update(input, parameters_->executing_path_recovery);
  if (!input.approved && (executing_recovery_.active() || recovery_result_.blocked())) {
    recovery_result_.state = static_recovery::State::BLOCKED;
    recovery_result_.reason = "approval_withdrawn";
    recovery_result_.stop_distance = 0;
  }
  if (
    !recovery_result_.path.empty() && (executing_recovery_.active() || recovery_result_.changed)) {
    ShiftedPath recovered;
    recovered.path.header = path.path.header;
    for (const auto & q : recovery_result_.path) {
      geometry_msgs::msg::Point position;
      position.x = q.x;
      position.y = q.y;
      const auto index =
        autoware::motion_utils::findNearestIndex(avoid_data_.reference_path.points, position);
      auto p = avoid_data_.reference_path.points[index];
      p.point.pose.position.x = q.x;
      p.point.pose.position.y = q.y;
      p.point.pose.orientation = autoware_utils::create_quaternion_from_yaw(q.yaw);
      p.point.longitudinal_velocity_mps = q.velocity;
      recovered.path.points.push_back(p);
      recovered.shift_length.push_back(q.shift);
    }
    path = std::move(recovered);
  }
  if (recovery_result_.changed) {
    commitRecoveryState(path, recovery_result_);
    recovery_engaged_ = true;
  }
  if (recovery_result_.state == static_recovery::State::COMPLETE) {
    generator_.reset();
    path_shifter_ = PathShifter{};
    path_shifter_.setPath(avoid_data_.reference_path);
    for (const auto & entry : rtc_interface_ptr_map_)
      for (const auto & lines : {left_shift_array_, right_shift_array_})
        for (const auto & line : lines)
          if (entry.second->isRegistered(line.uuid)) entry.second->removeCooperateStatus(line.uuid);
    initRTCStatus();
    recovery_engaged_ = false;
  }
  if (recovery_result_.blocked()) {
    avoid_data_.safe = false;
    safe_ = false;
    // This result is not allowed through fillEgoStatus's mid-shift safety override.
  }
  // A successful commit is a one-cycle event: never hide it behind the status throttle.
  if (recovery_result_.changed) {
    RCLCPP_INFO(
      getLogger(),
      "[STATIC_RECOVERY] state=%d reason=%s conflict=%s original_return_s=%.2f "
      "planned_return_s=%.2f hold_offset=%.2f min_clearance=%.3f",
      static_cast<int>(recovery_result_.state), recovery_result_.reason.c_str(),
      recovery_result_.conflict_id.c_str(), recovery_result_.original_return_s,
      recovery_result_.planned_return_s, recovery_result_.hold_offset,
      recovery_result_.min_clearance);
  } else if (recovery_engaged_ || recovery_result_.blocked()) {
    RCLCPP_INFO_THROTTLE(
      getLogger(), *clock_, 1000,
      "[STATIC_RECOVERY] state=%d reason=%s conflict=%s original_return_s=%.2f "
      "planned_return_s=%.2f hold_offset=%.2f min_clearance=%.3f",
      static_cast<int>(recovery_result_.state), recovery_result_.reason.c_str(),
      recovery_result_.conflict_id.c_str(), recovery_result_.original_return_s,
      recovery_result_.planned_return_s, recovery_result_.hold_offset,
      recovery_result_.min_clearance);
  }
}
void StaticObstacleAvoidanceModule::commitRecoveryState(
  const ShiftedPath & path, const static_recovery::Result & result)
{
  const auto & reference = avoid_data_.reference_path;
  const auto ego = planner_data_->findEgoIndex(reference.points);
  const auto arcs = utils::calcPathArcLengthArray(reference, 0, reference.points.size(), 0);
  const auto index_at = [&](double s) {
    return std::min<size_t>(
      reference.points.size() - 1, std::lower_bound(arcs.begin(), arcs.end(), s) - arcs.begin());
  };
  const auto start = index_at(result.hold_until_s), finish = index_at(result.planned_return_s);
  ShiftLine seed;
  seed.start = reference.points.front().point.pose;
  seed.end = reference.points[ego].point.pose;
  seed.start_idx = 0;
  seed.end_idx = ego;
  seed.end_shift_length = path.shift_length[planner_data_->findEgoIndex(path.path.points)];
  ShiftLine returning;
  returning.start_idx = start;
  returning.end_idx = finish;
  returning.start = reference.points[start].point.pose;
  returning.end = reference.points[finish].point.pose;
  returning.start_shift_length = result.hold_offset;
  returning.end_shift_length = 0;
  generator_.reset();
  path_shifter_ = PathShifter{};
  path_shifter_.setPath(reference);
  path_shifter_.setShiftLines({seed, returning});
  // Recovery owns the future geometry until return completion. Retire every obsolete return line.
  const auto direction = result.hold_offset > 0 ? std::string("left") : std::string("right");
  auto & approved = direction == "left" ? left_shift_array_ : right_shift_array_;
  const auto uuid = approved.empty() ? uuid_map_.at(direction) : approved.front().uuid;
  for (const auto & rtc : rtc_interface_ptr_map_)
    for (const auto & lines : {left_shift_array_, right_shift_array_})
      for (const auto & line : lines)
        if (line.uuid != uuid && rtc.second->isRegistered(line.uuid))
          rtc.second->removeCooperateStatus(line.uuid);
  left_shift_array_.clear();
  right_shift_array_.clear();
  auto & replacement = direction == "left" ? left_shift_array_ : right_shift_array_;
  replacement.push_back(
    {uuid, getEgoPose(), returning.end, result.planned_return_s - arcs[ego], seed.end_shift_length,
     0});
}
void StaticObstacleAvoidanceModule::applyRecoveryStop(ShiftedPath & path) const
{
  if (!recovery_result_.blocked() || path.path.points.empty()) return;
  const auto ego = planner_data_->findEgoIndex(path.path.points);
  double remaining = recovery_result_.stop_distance;
  for (size_t i = ego; i < path.path.points.size(); ++i) {
    if (i > ego)
      remaining -= autoware_utils::calc_distance2d(
        path.path.points[i - 1].point.pose, path.path.points[i].point.pose);
    auto & v = path.path.points[i].point.longitudinal_velocity_mps;
    v = std::min<double>({v, 2.0, std::sqrt(2.0 * std::max(0.0, remaining))});
  }
  if (recovery_result_.stop_distance <= 0.0)
    for (auto & p : path.path.points) p.point.longitudinal_velocity_mps = 0.0;
  size_t stop_index = ego;
  for (size_t i = ego; i < path.path.points.size(); ++i) {
    if (std::abs(path.path.points[i].point.longitudinal_velocity_mps) < 1e-3) {
      stop_index = i;
      break;
    }
  }
  autoware_internal_planning_msgs::msg::SafetyFactorArray safety;
  if (planner_data_->dynamic_object)
    for (const auto & object : planner_data_->dynamic_object->objects) {
      if (autoware_utils_uuid::to_hex_string(object.object_id) != recovery_result_.conflict_id)
        continue;
      autoware_internal_planning_msgs::msg::SafetyFactor factor;
      factor.type = autoware_internal_planning_msgs::msg::SafetyFactor::OBJECT;
      factor.object_id = object.object_id;
      factor.points = {object.kinematics.initial_pose_with_covariance.pose.position};
      factor.is_safe = false;
      safety.factors.push_back(factor);
    }
  safety.is_safe = false;
  planning_factor_interface_->add(
    path.path.points, getEgoPose(), path.path.points[stop_index].point.pose, PlanningFactor::STOP,
    safety, true, 0, 0, "executing recovery: " + recovery_result_.reason);
}
void StaticObstacleAvoidanceModule::appendRecoveryObstacles(
  DrivableAreaInfo & area, const PathWithLaneId & path) const
{
  if (!planner_data_->dynamic_object || path.points.empty()) return;
  for (const auto & object : planner_data_->dynamic_object->objects) {
    const auto label = utils::getHighestProbLabel(object.classification);
    const auto found = parameters_->object_parameters.find(label);
    if (found == parameters_->object_parameters.end()) continue;
    const auto & twist = object.kinematics.initial_twist_with_covariance.twist.linear;
    if (std::hypot(twist.x, twist.y) > found->second.moving_speed_threshold) continue;
    const auto & pose = object.kinematics.initial_pose_with_covariance.pose;
    const auto index = autoware::motion_utils::findNearestIndex(path.points, pose.position);
    const double lateral =
      autoware_utils::calc_lateral_deviation(path.points[index].point.pose, pose.position);
    const double margin = std::max(
      found->second.lateral_hard_margin, found->second.lateral_hard_margin_for_parked_vehicle);
    const auto polygon =
      autoware_utils::expand_polygon(autoware_utils::to_polygon2d(pose, object.shape), margin);
    // Recovery's forbidden geometry is independent of preferred-side avoid_margin and mode.
    area.obstacles.push_back({pose, polygon, lateral > 0.0});
  }
}
}  // namespace autoware::behavior_path_planner
