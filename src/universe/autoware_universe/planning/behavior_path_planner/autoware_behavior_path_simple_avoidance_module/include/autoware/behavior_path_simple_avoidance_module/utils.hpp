// Copyright 2025 BYD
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

#ifndef AUTOWARE__BEHAVIOR_PATH_SIMPLE_AVOIDANCE_MODULE__UTILS_HPP_
#define AUTOWARE__BEHAVIOR_PATH_SIMPLE_AVOIDANCE_MODULE__UTILS_HPP_

#include "autoware/behavior_path_planner_common/utils/path_shifter/path_shifter.hpp"
#include "autoware/behavior_path_simple_avoidance_module/data_structs.hpp"

#include <autoware_internal_planning_msgs/msg/path_with_lane_id.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/odometry.hpp>

namespace autoware::behavior_path_planner
{
using autoware_internal_planning_msgs::msg::PathWithLaneId;

void setOrientation(PathWithLaneId * path);

// Keep the registered prefix and replace future lines that conflict with a new proposal.
ShiftLineArray mergeShiftLines(
  const ShiftLineArray & registered_lines, const ShiftLineArray & proposed_lines);

PathWithLaneId extendBackwardPath(
  const PathWithLaneId & previous_path, const PathWithLaneId & current_path,
  const geometry_msgs::msg::Point & ego_position, double backward_length);

PathWithLaneId make_safe_stop_path(
  const PathWithLaneId & preferred_path, const PathWithLaneId & fallback_path,
  const nav_msgs::msg::Odometry & odometry);

double getClosestShiftLength(
  const ShiftedPath & shifted_path, const geometry_msgs::msg::Point & ego_point);

double calcLateralTrackingError(double expected_current_shift, double actual_lateral_offset);

bool isLateralExecutionLagging(
  double expected_current_shift, double actual_lateral_offset, double threshold);

bool isWithinCommitmentWindow(double distance_to_shift_start, double commitment_lead_distance);

ShiftLengthResult calcShiftLength(
  const AvoidanceTarget & target, const SimpleAvoidanceParameters & parameters,
  const double ego_half_width, std::optional<bool> shift_left = std::nullopt);

FeasibilityResult checkFeasibility(
  const AvoidanceTarget & target, const double shift_length,
  const SimpleAvoidanceParameters & parameters, const double ego_speed);

bool isTargetWithinOverlap(
  double lateral_offset, double object_half_width, double ego_half_width, double lateral_margin,
  double hysteresis = 0.0);

bool isTargetPassed(const AvoidanceTarget & target, const SimpleAvoidanceParameters & parameters);

bool isTargetHoldExpired(
  const AvoidanceTarget & target, const rclcpp::Time & now, double lost_time_threshold);

bool canCompleteAvoidance(const AvoidanceCompletionStatus & status);

AvoidanceLifecycleDecision decideAvoidanceLifecycle(
  const AvoidanceLifecycleObservation & observation, double path_generation_failure_timeout,
  size_t completion_stable_count_required);

}  // namespace autoware::behavior_path_planner

#endif  // AUTOWARE__BEHAVIOR_PATH_SIMPLE_AVOIDANCE_MODULE__UTILS_HPP_
