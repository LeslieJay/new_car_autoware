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

#include "autoware/behavior_path_simple_avoidance_module/utils.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace autoware::behavior_path_planner
{

class SimpleAvoidanceUtilsTest : public ::testing::Test
{
protected:
  SimpleAvoidanceParameters defaultParameters()
  {
    SimpleAvoidanceParameters p;
    p.lateral_margin = 0.8;
    p.longitudinal_margin_before_object_front = 0.6;
    p.max_shift_length = 3.0;
    p.avoidance_start_distance_before_object_front = 10.0;
    p.min_shifting_distance = 2.0;
    p.shifting_lateral_jerk = 0.5;
    p.min_shifting_speed = 0.3;
    return p;
  }

  AvoidanceTarget makeTarget(
    const double lateral_offset, const double longitudinal_distance,
    const double object_half_width = 0.5, const double object_half_length = 1.0)
  {
    AvoidanceTarget target;
    target.lateral_offset = lateral_offset;
    target.longitudinal_distance = longitudinal_distance;
    target.object_half_width = object_half_width;
    target.object_half_length = object_half_length;
    return target;
  }
};

TEST_F(SimpleAvoidanceUtilsTest, CalcShiftLengthWithinMaxShift)
{
  const auto params = defaultParameters();
  constexpr double ego_half_width = 0.9;
  // near_edge=0.0 + ego_hw=0.9 + margin=0.8 = 1.7 < max_shift 3.0
  const auto target = makeTarget(0.5, 20.0, 0.5);

  const auto result = calcShiftLength(target, params, ego_half_width);

  EXPECT_EQ(result.reason, InfeasibleReason::NONE);
  EXPECT_NEAR(result.required_clearance, 1.7, 1e-6);
  EXPECT_NEAR(result.shift_length, -1.7, 1e-6);
  EXPECT_NEAR(result.remaining_gap, 0.0, 1e-6);
}

TEST_F(SimpleAvoidanceUtilsTest, CalcShiftLengthNoRoomWhenRequiredExceedsMaxShift)
{
  const auto params = defaultParameters();
  constexpr double ego_half_width = 0.9;
  const auto target = makeTarget(0.1, 20.0, 2.0);
  const double required = 1.9 + ego_half_width + params.lateral_margin;
  ASSERT_GT(required, params.max_shift_length);

  const auto result = calcShiftLength(target, params, ego_half_width);

  EXPECT_EQ(result.reason, InfeasibleReason::NO_ROOM);
  EXPECT_NEAR(result.shift_length, -params.max_shift_length, 1e-6);
  EXPECT_NEAR(result.remaining_gap, required - params.max_shift_length, 1e-6);
  EXPECT_GT(result.remaining_gap, 0.0);
}

TEST_F(SimpleAvoidanceUtilsTest, PartialEncroachmentUsesMinimumShift)
{
  auto params = defaultParameters();
  params.lateral_margin = 0.1;
  params.max_shift_length = 0.8;
  for (const double lateral : {-0.8, 0.8}) {
    const auto result = calcShiftLength(makeTarget(lateral, 20.0), params, 0.65);
    EXPECT_EQ(result.reason, InfeasibleReason::NONE);
    EXPECT_NEAR(result.shift_length, std::copysign(0.45, -lateral), 1e-6);
  }
}

TEST_F(SimpleAvoidanceUtilsTest, CalcShiftLengthNegativeLateralOffsetShiftsLeft)
{
  const auto params = defaultParameters();
  constexpr double ego_half_width = 0.9;
  // near_edge=0.0 + ego_hw=0.9 + margin=0.8 = 1.7 < max_shift 3.0
  const auto target = makeTarget(-0.5, 20.0, 0.5);

  const auto result = calcShiftLength(target, params, ego_half_width);

  EXPECT_EQ(result.reason, InfeasibleReason::NONE);
  EXPECT_GT(result.shift_length, 0.0);
}

TEST_F(SimpleAvoidanceUtilsTest, CalcShiftLengthWideObjectEncroachingPath)
{
  const auto params = defaultParameters();
  constexpr double ego_half_width = 0.47;
  // near_edge=0.09 + ego_hw=0.47 + margin=0.8 = 1.36 < max_shift 3.0
  const auto target = makeTarget(-2.91, 49.0, 3.0);

  const auto result = calcShiftLength(target, params, ego_half_width);

  EXPECT_EQ(result.reason, InfeasibleReason::NONE);
  EXPECT_NEAR(result.required_clearance, 1.36, 1e-6);
  EXPECT_NEAR(result.shift_length, 1.36, 1e-6);
}

TEST_F(SimpleAvoidanceUtilsTest, CheckFeasibilitySufficientDistance)
{
  const auto params = defaultParameters();
  const auto target = makeTarget(0.5, 20.0, 0.5, 1.0);
  constexpr double ego_speed = 1.0;
  constexpr double shift_length = -2.0;

  const auto result = checkFeasibility(target, shift_length, params, ego_speed);

  EXPECT_EQ(result.reason, InfeasibleReason::NONE);
  EXPECT_GT(result.dist_to_obstacle, result.dist_to_shift_end);
}

TEST_F(SimpleAvoidanceUtilsTest, EndAtLongitudinalLimitIsFeasible)
{
  auto params = defaultParameters();
  params.avoidance_start_distance_before_object_front = 2.0;
  params.longitudinal_margin_before_object_front = 0.1;
  params.shifting_lateral_jerk = 1.5;
  for (int centimetres = 3000; centimetres < 3400; ++centimetres) {
    const auto target = makeTarget(-0.4, centimetres / 100.0, 1.41, 1.01);
    const auto result = checkFeasibility(target, 1.76, params, 1.0);
    ASSERT_EQ(result.reason, InfeasibleReason::NONE) << centimetres;
    EXPECT_LE(result.dist_to_shift_end, result.dist_to_obstacle);
  }
}

TEST_F(SimpleAvoidanceUtilsTest, LateralExecutionLagUsesCurrentExpectedShift)
{
  EXPECT_DOUBLE_EQ(calcLateralTrackingError(0.0, 0.0), 0.0);
  EXPECT_FALSE(isLateralExecutionLagging(0.0, 0.0, 0.2));

  // An actual offset ahead of the planned shift is not execution lag.
  EXPECT_FALSE(isLateralExecutionLagging(0.0, 0.3, 0.2));
  EXPECT_FALSE(isLateralExecutionLagging(0.3, 0.5, 0.2));
  EXPECT_FALSE(isLateralExecutionLagging(-0.3, -0.5, 0.2));

  // Only an offset that remains behind the planned shift is lagging.
  EXPECT_TRUE(isLateralExecutionLagging(0.3, 0.0, 0.2));
  EXPECT_TRUE(isLateralExecutionLagging(-0.3, 0.0, 0.2));
  EXPECT_TRUE(isLateralExecutionLagging(0.3, 0.0, -0.1));
}

TEST_F(SimpleAvoidanceUtilsTest, CommitmentWindowUsesContinuousDistanceBoundary)
{
  EXPECT_FALSE(isWithinCommitmentWindow(2.01, 2.0));
  EXPECT_TRUE(isWithinCommitmentWindow(2.0, 2.0));
  EXPECT_TRUE(isWithinCommitmentWindow(-0.1, 2.0));
  EXPECT_FALSE(isWithinCommitmentWindow(0.01, -1.0));
  EXPECT_TRUE(isWithinCommitmentWindow(0.0, -1.0));
}

TEST_F(SimpleAvoidanceUtilsTest, AvoidanceStartKeepsFixedDistanceFromObjectFront)
{
  auto params = defaultParameters();
  params.lateral_margin = 0.8;
  params.longitudinal_margin_before_object_front = 0.4;
  params.min_shifting_distance = 10.0;
  params.avoidance_start_distance_before_object_front = 10.0;

  for (const double target_distance : {20.5, 40.5, 60.5}) {
    const auto target = makeTarget(0.5, target_distance, 0.5, 0.5);
    const auto result = checkFeasibility(target, -2.0, params, 1.0);

    ASSERT_EQ(result.reason, InfeasibleReason::NONE);
    EXPECT_NEAR(
      target.longitudinal_distance - target.object_half_length - result.dist_to_avoid_start, 10.4,
      1e-6);
    EXPECT_GE(
      target.longitudinal_distance - target.object_half_length - result.dist_to_avoid_start,
      params.avoidance_start_distance_before_object_front);
  }
}

TEST_F(SimpleAvoidanceUtilsTest, ActualStartIncludesTransitionAndLongitudinalMargin)
{
  auto params = defaultParameters();
  params.lateral_margin = 0.8;
  params.longitudinal_margin_before_object_front = 0.4;
  params.min_shifting_distance = 10.0;
  params.avoidance_start_distance_before_object_front = 10.0;
  const auto target = makeTarget(0.5, 40.5, 0.5, 0.5);

  const auto result = checkFeasibility(target, -2.0, params, 1.0);

  ASSERT_EQ(result.reason, InfeasibleReason::NONE);
  EXPECT_DOUBLE_EQ(result.transition_distance, 10.0);
  EXPECT_DOUBLE_EQ(result.required_start_distance_before_front, 10.4);
  EXPECT_DOUBLE_EQ(result.dist_to_shift_end, result.dist_to_obstacle);
}

TEST_F(SimpleAvoidanceUtilsTest, AvoidanceStartFailsWhenObjectIsTooClose)
{
  auto params = defaultParameters();
  params.lateral_margin = 0.8;
  params.longitudinal_margin_before_object_front = 0.4;
  params.min_shifting_distance = 10.0;
  params.avoidance_start_distance_before_object_front = 10.0;
  const auto target = makeTarget(0.5, 10.5, 0.5, 0.5);

  const auto result = checkFeasibility(target, -2.0, params, 1.0);

  EXPECT_EQ(result.reason, InfeasibleReason::INSUFFICIENT_DISTANCE);
  EXPECT_LE(result.dist_to_avoid_start, 0.0);
}

TEST_F(SimpleAvoidanceUtilsTest, JerkDistanceCanMoveAvoidanceStartEarlier)
{
  auto params = defaultParameters();
  params.lateral_margin = 0.8;
  params.longitudinal_margin_before_object_front = 0.4;
  params.min_shifting_distance = 1.0;
  params.avoidance_start_distance_before_object_front = 10.0;
  params.shifting_lateral_jerk = 1.0e-6;
  const auto target = makeTarget(0.5, 1000.0, 0.5, 0.5);

  const auto result = checkFeasibility(target, -3.0, params, 1.0);

  ASSERT_EQ(result.reason, InfeasibleReason::NONE);
  EXPECT_GT(result.jerk_distance, params.min_shifting_distance);
  EXPECT_DOUBLE_EQ(
    result.required_start_distance_before_front,
    params.longitudinal_margin_before_object_front + result.transition_distance);
  EXPECT_GT(result.required_start_distance_before_front, 10.0);
}

TEST_F(SimpleAvoidanceUtilsTest, CheckFeasibilityInsufficientDistance)
{
  const auto params = defaultParameters();
  // dist_to_obstacle = 3.0 - 1.0 - 0.1 = 1.9m < min_shifting_distance (3.0m)
  const auto target = makeTarget(0.5, 3.0, 0.5, 1.0);
  constexpr double ego_speed = 1.0;
  constexpr double shift_length = -2.0;

  const auto result = checkFeasibility(target, shift_length, params, ego_speed);

  EXPECT_EQ(result.reason, InfeasibleReason::INSUFFICIENT_DISTANCE);
  EXPECT_LE(result.dist_to_avoid_start, 0.0);
}

TEST_F(SimpleAvoidanceUtilsTest, CheckFeasibilityCompressesTransitionAtLowSpeed)
{
  auto params = defaultParameters();
  params.min_shifting_distance = 2.0;
  params.shifting_lateral_jerk = 1.5;
  params.longitudinal_margin_before_object_front = 0.1;
  params.avoidance_start_distance_before_object_front = 2.0;
  // At 2.0 m/s, jerk_distance for 2.0 m shift exceeds 4.5 m, but available distance
  // (5.0 - 0.5 - 0.1 = 4.4 m) >= min_shifting_distance (2.0 m) + 0.1 m, so transition compresses.
  const auto target = makeTarget(0.5, 5.0, 0.5, 0.5);
  const auto result = checkFeasibility(target, -2.0, params, 2.0);

  EXPECT_EQ(result.reason, InfeasibleReason::NONE);
  EXPECT_GT(result.jerk_distance, result.transition_distance);
  EXPECT_GE(result.transition_distance, params.min_shifting_distance);
  EXPECT_GT(result.dist_to_avoid_start, 0.0);
  EXPECT_LE(result.dist_to_shift_end, result.dist_to_obstacle);
}

TEST_F(SimpleAvoidanceUtilsTest, CheckFeasibilityCloseObjectAtLowSpeed)
{
  const auto params = defaultParameters();
  // lon=15.22m, obj_hl=2.5m, shift=1.36m, ego_speed=0.48m/s
  const auto target = makeTarget(-2.91, 15.22, 3.0, 2.5);
  constexpr double ego_speed = 0.48;
  constexpr double shift_length = 1.36;

  const auto result = checkFeasibility(target, shift_length, params, ego_speed);

  EXPECT_EQ(result.reason, InfeasibleReason::NONE);
  EXPECT_LE(result.dist_to_shift_end, result.dist_to_obstacle);
}

TEST_F(SimpleAvoidanceUtilsTest, OverlapUsesHysteresisOnlyWhenRequested)
{
  constexpr double lateral_offset = 1.38;
  constexpr double object_half_width = 0.5;
  constexpr double ego_half_width = 0.47;
  constexpr double lateral_margin = 0.4;

  EXPECT_FALSE(
    isTargetWithinOverlap(lateral_offset, object_half_width, ego_half_width, lateral_margin));
  EXPECT_TRUE(
    isTargetWithinOverlap(lateral_offset, object_half_width, ego_half_width, lateral_margin, 0.1));
}

TEST_F(SimpleAvoidanceUtilsTest, TargetPassedRequiresReturnDistance)
{
  auto params = defaultParameters();
  params.return_distance_after_object = 3.0;
  auto target = makeTarget(0.0, -3.9, 0.5, 1.0);

  EXPECT_FALSE(isTargetPassed(target, params));

  target.longitudinal_distance = -4.1;
  EXPECT_TRUE(isTargetPassed(target, params));
}

TEST_F(SimpleAvoidanceUtilsTest, TargetHoldExpiresAfterThreshold)
{
  AvoidanceTarget target;
  target.last_seen = rclcpp::Time(10, 0, RCL_ROS_TIME);

  EXPECT_FALSE(isTargetHoldExpired(target, rclcpp::Time(10, 900000000, RCL_ROS_TIME), 1.0));
  EXPECT_TRUE(isTargetHoldExpired(target, rclcpp::Time(11, 100000000, RCL_ROS_TIME), 1.0));
}

TEST_F(SimpleAvoidanceUtilsTest, LifecycleCancelsLostCandidateBeforeCommitment)
{
  AvoidanceLifecycleObservation observation;
  observation.state = AvoidanceLifecycleState::CANDIDATE;
  observation.target_available = false;

  const auto decision = decideAvoidanceLifecycle(observation, 0.5, 3);

  EXPECT_EQ(decision.next_state, AvoidanceLifecycleState::IDLE);
  EXPECT_EQ(decision.action, AvoidanceLifecycleAction::CANCEL_CANDIDATE);
}

TEST_F(SimpleAvoidanceUtilsTest, MergeShiftLinesPreservesCommittedPrefix)
{
  const auto make_line = [](
                           const size_t start_idx, const size_t end_idx, const double start_shift,
                           const double end_shift) {
    ShiftLine line;
    line.start_idx = start_idx;
    line.end_idx = end_idx;
    line.start_shift_length = start_shift;
    line.end_shift_length = end_shift;
    return line;
  };

  const ShiftLine committed_prefix = make_line(2, 8, 0.0, -0.9);
  const ShiftLine old_return = make_line(12, 40, -0.9, 0.0);
  const ShiftLine new_avoid = make_line(18, 28, 0.0, -0.9);
  const ShiftLine new_return = make_line(34, 46, -0.9, 0.0);

  const auto merged = mergeShiftLines({old_return, committed_prefix}, {new_return, new_avoid});

  ASSERT_EQ(merged.size(), 3U);
  EXPECT_EQ(merged.at(0).start_idx, committed_prefix.start_idx);
  EXPECT_EQ(merged.at(1).start_idx, new_avoid.start_idx);
  EXPECT_EQ(merged.at(2).start_idx, new_return.start_idx);
  EXPECT_EQ(merged.at(0).end_shift_length, committed_prefix.end_shift_length);
  EXPECT_EQ(merged.at(1).end_shift_length, new_avoid.end_shift_length);
  EXPECT_EQ(merged.at(2).end_shift_length, new_return.end_shift_length);
}

TEST_F(SimpleAvoidanceUtilsTest, MergeShiftLinesKeepsNonConflictingOppositeReturn)
{
  ShiftLine registered_return;
  registered_return.start_idx = 12;
  registered_return.end_idx = 16;
  registered_return.start_shift_length = -0.9;
  registered_return.end_shift_length = 0.0;

  ShiftLine opposite_avoid;
  opposite_avoid.start_idx = 18;
  opposite_avoid.end_idx = 28;
  opposite_avoid.start_shift_length = 0.0;
  opposite_avoid.end_shift_length = 0.9;

  ShiftLine opposite_return;
  opposite_return.start_idx = 34;
  opposite_return.end_idx = 46;
  opposite_return.start_shift_length = 0.9;
  opposite_return.end_shift_length = 0.0;

  const auto merged = mergeShiftLines({registered_return}, {opposite_avoid, opposite_return});

  ASSERT_EQ(merged.size(), 3U);
  EXPECT_EQ(merged.at(0).start_idx, registered_return.start_idx);
  EXPECT_EQ(merged.at(1).start_idx, opposite_avoid.start_idx);
  EXPECT_EQ(merged.at(2).start_idx, opposite_return.start_idx);
  EXPECT_DOUBLE_EQ(merged.at(1).end_shift_length, 0.9);
}

TEST_F(SimpleAvoidanceUtilsTest, LifecycleCommitsCandidateAfterExecutionStarts)
{
  AvoidanceLifecycleObservation observation;
  observation.state = AvoidanceLifecycleState::CANDIDATE;
  observation.target_available = true;
  observation.commitment_detected = true;

  const auto decision = decideAvoidanceLifecycle(observation, 0.5, 3);

  EXPECT_EQ(decision.next_state, AvoidanceLifecycleState::COMMITTED);
  EXPECT_EQ(decision.action, AvoidanceLifecycleAction::NONE);
}

TEST_F(SimpleAvoidanceUtilsTest, LifecycleKeepsCommittedPathWhenTargetExpires)
{
  AvoidanceLifecycleObservation observation;
  observation.state = AvoidanceLifecycleState::COMMITTED;
  observation.target_available = false;
  observation.target_expired = true;
  observation.generation_succeeded = true;

  const auto decision = decideAvoidanceLifecycle(observation, 0.5, 3);

  EXPECT_EQ(decision.next_state, AvoidanceLifecycleState::RETURNING);
  EXPECT_EQ(decision.action, AvoidanceLifecycleAction::KEEP_COMMITTED_PATH);
}

TEST_F(SimpleAvoidanceUtilsTest, LifecycleReusesValidPathDuringTransientGenerationFailure)
{
  AvoidanceLifecycleObservation observation;
  observation.state = AvoidanceLifecycleState::COMMITTED;
  observation.target_available = true;
  observation.generation_succeeded = false;
  observation.has_continuous_previous_path = true;
  observation.failure_duration = 0.49;

  const auto decision = decideAvoidanceLifecycle(observation, 0.5, 3);

  EXPECT_EQ(decision.next_state, AvoidanceLifecycleState::COMMITTED);
  EXPECT_EQ(decision.action, AvoidanceLifecycleAction::KEEP_LAST_VALID_PATH);
}

TEST_F(SimpleAvoidanceUtilsTest, LifecycleCancelsUncommittedCandidateOnGenerationFailure)
{
  AvoidanceLifecycleObservation observation;
  observation.state = AvoidanceLifecycleState::CANDIDATE;
  observation.target_available = true;
  observation.generation_succeeded = false;
  observation.has_continuous_previous_path = false;

  const auto decision = decideAvoidanceLifecycle(observation, 0.5, 3);

  EXPECT_EQ(decision.next_state, AvoidanceLifecycleState::IDLE);
  EXPECT_EQ(decision.action, AvoidanceLifecycleAction::CANCEL_CANDIDATE);
}

TEST_F(SimpleAvoidanceUtilsTest, LifecycleKeepsLastValidPathAfterSustainedGenerationFailure)
{
  AvoidanceLifecycleObservation observation;
  observation.state = AvoidanceLifecycleState::RETURNING;
  observation.generation_succeeded = false;
  observation.has_continuous_previous_path = true;
  observation.failure_duration = 0.5;

  const auto decision = decideAvoidanceLifecycle(observation, 0.5, 3);

  EXPECT_EQ(decision.next_state, AvoidanceLifecycleState::RETURNING);
  EXPECT_EQ(decision.action, AvoidanceLifecycleAction::KEEP_LAST_VALID_PATH);
}

TEST_F(SimpleAvoidanceUtilsTest, LifecycleCancelsWhenGenerationFailsWithoutReusablePath)
{
  AvoidanceLifecycleObservation observation;
  observation.state = AvoidanceLifecycleState::RETURNING;
  observation.generation_succeeded = false;
  observation.has_continuous_previous_path = false;

  const auto decision = decideAvoidanceLifecycle(observation, 0.5, 3);

  EXPECT_EQ(decision.next_state, AvoidanceLifecycleState::IDLE);
  EXPECT_EQ(decision.action, AvoidanceLifecycleAction::CANCEL_CANDIDATE);
}

TEST_F(SimpleAvoidanceUtilsTest, SafeStopPrefersShiftedGeometryAndZerosVelocity)
{
  PathWithLaneId shifted_path;
  PathWithLaneId upstream_path;
  for (size_t i = 0; i < 3; ++i) {
    autoware_internal_planning_msgs::msg::PathPointWithLaneId shifted_point;
    shifted_point.point.pose.position.x = static_cast<double>(i);
    shifted_point.point.pose.position.y = 2.0;
    shifted_point.point.longitudinal_velocity_mps = 1.0;
    shifted_path.points.push_back(shifted_point);

    auto upstream_point = shifted_point;
    upstream_point.point.pose.position.y = 0.0;
    upstream_path.points.push_back(upstream_point);
  }
  nav_msgs::msg::Odometry odometry;

  const auto stopped_path = make_safe_stop_path(shifted_path, upstream_path, odometry);

  ASSERT_EQ(stopped_path.points.size(), shifted_path.points.size());
  for (const auto & point : stopped_path.points) {
    EXPECT_DOUBLE_EQ(point.point.pose.position.y, 2.0);
    EXPECT_DOUBLE_EQ(point.point.longitudinal_velocity_mps, 0.0);
  }
}

TEST_F(SimpleAvoidanceUtilsTest, SafeStopLimitsKinematicDeceleration)
{
  PathWithLaneId path;
  for (size_t i = 0; i <= 10; ++i) {
    autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
    point.point.pose.position.x = static_cast<double>(i);
    point.point.pose.orientation.w = 1.0;
    point.point.longitudinal_velocity_mps = 3.0;
    path.points.push_back(point);
  }

  nav_msgs::msg::Odometry odometry;
  odometry.pose.pose.orientation.w = 1.0;
  odometry.twist.twist.linear.x = 2.0;
  const auto stopped_path = make_safe_stop_path(path, PathWithLaneId{}, odometry);

  ASSERT_EQ(stopped_path.points.size(), path.points.size());
  double previous_velocity = 2.0;
  for (size_t i = 1; i < stopped_path.points.size(); ++i) {
    const double velocity = stopped_path.points.at(i).point.longitudinal_velocity_mps;
    const double ds = stopped_path.points.at(i).point.pose.position.x -
                      stopped_path.points.at(i - 1).point.pose.position.x;
    const double implied_deceleration =
      (velocity * velocity - previous_velocity * previous_velocity) / (2.0 * ds);
    EXPECT_GE(implied_deceleration, -2.5 - 1.0e-9);
    EXPECT_LE(velocity, previous_velocity + 1.0e-9);
    previous_velocity = velocity;
  }
  EXPECT_DOUBLE_EQ(stopped_path.points.back().point.longitudinal_velocity_mps, 0.0);
}

TEST_F(SimpleAvoidanceUtilsTest, SafeStopCreatesEgoSegmentWhenAllPathsAreEmpty)
{
  nav_msgs::msg::Odometry odometry;
  odometry.header.frame_id = "map";
  odometry.pose.pose.position.x = 12.0;
  odometry.pose.pose.position.y = -3.0;
  odometry.pose.pose.orientation.w = 1.0;

  const PathWithLaneId empty_path;
  const auto stopped_path = make_safe_stop_path(empty_path, empty_path, odometry);

  ASSERT_EQ(stopped_path.points.size(), 2U);
  EXPECT_EQ(stopped_path.header.frame_id, "map");
  EXPECT_DOUBLE_EQ(stopped_path.points.front().point.pose.position.x, 12.0);
  EXPECT_DOUBLE_EQ(stopped_path.points.front().point.pose.position.y, -3.0);
  EXPECT_DOUBLE_EQ(stopped_path.points.front().point.longitudinal_velocity_mps, 0.0);
  EXPECT_NEAR(stopped_path.points.back().point.pose.position.x, 12.1, 1.0e-9);
  EXPECT_DOUBLE_EQ(stopped_path.points.back().point.pose.position.y, -3.0);
  EXPECT_DOUBLE_EQ(stopped_path.points.back().point.longitudinal_velocity_mps, 0.0);
}

TEST_F(SimpleAvoidanceUtilsTest, SafeStopRejectsExhaustedPreferredPath)
{
  const auto make_path = [](const double start_x, const double end_x) {
    PathWithLaneId path;
    for (double x = start_x; x <= end_x; x += 1.0) {
      autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
      point.point.pose.position.x = x;
      point.point.pose.orientation.w = 1.0;
      point.point.longitudinal_velocity_mps = 1.0;
      path.points.push_back(point);
    }
    return path;
  };

  const auto exhausted_shifted_path = make_path(0.0, 5.0);
  const auto forward_upstream_path = make_path(8.0, 20.0);
  nav_msgs::msg::Odometry odometry;
  odometry.pose.pose.position.x = 10.0;
  odometry.pose.pose.orientation.w = 1.0;

  const auto stopped_path =
    make_safe_stop_path(exhausted_shifted_path, forward_upstream_path, odometry);

  ASSERT_EQ(stopped_path.points.size(), forward_upstream_path.points.size());
  EXPECT_DOUBLE_EQ(stopped_path.points.front().point.pose.position.x, 8.0);
  EXPECT_DOUBLE_EQ(stopped_path.points.back().point.pose.position.x, 20.0);
  for (const auto & point : stopped_path.points) {
    EXPECT_DOUBLE_EQ(point.point.longitudinal_velocity_mps, 0.0);
  }
}

TEST_F(SimpleAvoidanceUtilsTest, LifecycleCompletesOnlyAfterStableReturnToCenter)
{
  AvoidanceLifecycleObservation observation;
  observation.state = AvoidanceLifecycleState::RETURNING;
  observation.generation_succeeded = true;
  observation.return_to_center_complete = true;
  observation.completion_stable_count = 1;

  const auto not_yet_complete = decideAvoidanceLifecycle(observation, 0.5, 3);
  EXPECT_EQ(not_yet_complete.next_state, AvoidanceLifecycleState::RETURNING);
  EXPECT_EQ(not_yet_complete.completion_stable_count, 2U);

  observation.completion_stable_count = not_yet_complete.completion_stable_count;
  const auto complete = decideAvoidanceLifecycle(observation, 0.5, 3);
  EXPECT_EQ(complete.next_state, AvoidanceLifecycleState::IDLE);
  EXPECT_EQ(complete.action, AvoidanceLifecycleAction::COMPLETE_MANEUVER);
}

TEST_F(SimpleAvoidanceUtilsTest, CompletionBlockedByTargetOrShiftState)
{
  AvoidanceCompletionStatus status;

  EXPECT_TRUE(canCompleteAvoidance(status));

  status.has_active_target = true;
  status.is_active_target_passed = false;
  EXPECT_FALSE(canCompleteAvoidance(status));

  status.is_active_target_passed = true;
  status.has_shift_lines = true;
  EXPECT_FALSE(canCompleteAvoidance(status));

  status.has_shift_lines = false;
  status.is_ego_on_shift_line = true;
  EXPECT_FALSE(canCompleteAvoidance(status));

  status.is_ego_on_shift_line = false;
  status.base_offset = 0.06;
  status.lateral_execution_threshold = 0.05;
  EXPECT_FALSE(canCompleteAvoidance(status));

  status.base_offset = 0.0;
  status.ego_shift = -0.06;
  EXPECT_FALSE(canCompleteAvoidance(status));

  status.ego_shift = 0.0;
  status.actual_ego_lateral_offset = 0.06;
  EXPECT_FALSE(canCompleteAvoidance(status));

  status.actual_ego_lateral_offset = 0.0;
  EXPECT_TRUE(canCompleteAvoidance(status));
}

TEST_F(SimpleAvoidanceUtilsTest, ExtendBackwardPathKeepsCurrentPathAheadOfEgo)
{
  const auto make_path = [](const double min_x, const double max_x, const double y) {
    PathWithLaneId path;
    for (double x = min_x; x <= max_x; x += 1.0) {
      autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
      point.point.pose.position.x = x;
      point.point.pose.position.y = y;
      path.points.push_back(point);
    }
    return path;
  };

  const auto previous_path = make_path(-3.0, 2.0, 0.0);
  const auto current_path = make_path(0.0, 5.0, 0.0);
  geometry_msgs::msg::Point ego_position;
  ego_position.x = 0.1;

  const auto result = extendBackwardPath(previous_path, current_path, ego_position, 2.0);

  ASSERT_GE(result.points.size(), current_path.points.size());
  for (size_t i = 1; i < result.points.size(); ++i) {
    EXPECT_GT(
      result.points.at(i).point.pose.position.x, result.points.at(i - 1).point.pose.position.x);
  }
  EXPECT_DOUBLE_EQ(result.points.back().point.pose.position.x, 5.0);
}

TEST_F(SimpleAvoidanceUtilsTest, ExtendBackwardPathRejectsOppositeDirectionHistory)
{
  PathWithLaneId previous_path;
  for (double x = 2.0; x >= -3.0; x -= 1.0) {
    autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
    point.point.pose.position.x = x;
    previous_path.points.push_back(point);
  }

  PathWithLaneId current_path;
  for (double x = 0.0; x <= 5.0; x += 1.0) {
    autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
    point.point.pose.position.x = x;
    current_path.points.push_back(point);
  }

  geometry_msgs::msg::Point ego_position;
  ego_position.x = 0.1;
  const auto result = extendBackwardPath(previous_path, current_path, ego_position, 2.0);

  ASSERT_EQ(result.points.size(), current_path.points.size());
  for (size_t i = 0; i < result.points.size(); ++i) {
    EXPECT_DOUBLE_EQ(
      result.points.at(i).point.pose.position.x, current_path.points.at(i).point.pose.position.x);
  }
}

}  // namespace autoware::behavior_path_planner
