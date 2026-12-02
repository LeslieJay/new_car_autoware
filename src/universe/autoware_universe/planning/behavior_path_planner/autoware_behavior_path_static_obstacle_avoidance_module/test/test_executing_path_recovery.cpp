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

#include "autoware/behavior_path_static_obstacle_avoidance_module/executing_path_recovery.hpp"

#include <gtest/gtest.h>

#include <cmath>
using namespace autoware::behavior_path_planner::static_recovery;
Input scene()
{
  Input in;
  for (int i = -20; i <= 400; ++i) {
    const double x = i * 0.25;
    in.reference.push_back({x, 0, 0, 0, 1, 0});
    const double shift = x < 15 ? 3.0 : (x < 30 ? 3.0 * (30 - x) / 15 : 0.0);
    in.path.push_back({x, shift, 0, 0, 1, shift});
  }
  for (int i = -40; i <= 440; ++i) {
    in.left_bound.push_back({i * .25, 5});
    in.right_bound.push_back({i * .25, -2});
  }
  in.ego = {0, 3, 0, 0, 1, 3};
  in.original_return_end = {30, 0};
  in.speed = 1;
  in.now = 10;
  in.obstacles.push_back({"grown", {{14, -1}, {27, -1}, {27, 1.8}, {14, 1.8}}, {}, 0, .2, 0, true});
  return in;
}
TEST(ExecutingRecovery, DelaysReturnBeyondGrownObject)
{
  auto in = scene();
  ExecutingPathRecovery planner;
  auto result = planner.update(in, {});
  ASSERT_EQ(result.state, State::RECOVERED) << result.reason;
  EXPECT_GT(result.planned_return_s, result.original_return_s);
  EXPECT_GT(result.hold_until_s, 27.0);
  EXPECT_FALSE(planner.check(in, result.path).blocked());
}
TEST(ExecutingRecovery, DoesNotDropAnUnavoidableObjectFromCollisionChecking)
{
  auto in = scene();
  ExecutingPathRecovery planner;
  EXPECT_TRUE(planner.check(in, in.path).blocked());
  EXPECT_EQ(planner.check(in, in.path).conflict_id, "grown");
}
TEST(ExecutingRecovery, AddsSameSideOffsetWhenHoldingOriginalOffsetIsBlocked)
{
  auto in = scene();
  in.obstacles[0].polygon = {{14, -1}, {27, -1}, {27, 2.7}, {14, 2.7}};
  ExecutingPathRecovery planner;
  Parameters p;
  p.max_planning_time_ms = 500;
  auto result = planner.update(in, p);
  ASSERT_EQ(result.state, State::RECOVERED) << result.reason;
  EXPECT_GT(result.hold_offset, 3.0);
  EXPECT_LE(result.hold_offset, in.max_left_shift);
  EXPECT_FALSE(planner.check(in, result.path).blocked());
}
TEST(ExecutingRecovery, KeepsLastReturnWhenObstacleDisappears)
{
  auto in = scene();
  ExecutingPathRecovery planner;
  auto initial = planner.update(in, {});
  ASSERT_EQ(initial.state, State::RECOVERED) << initial.reason;
  in.obstacles.clear();
  auto held = planner.update(in, {});
  EXPECT_EQ(held.state, State::HOLDING);
  EXPECT_NEAR(held.planned_return_s, initial.planned_return_s, 1e-6);
}
TEST(ExecutingRecovery, StopsForMovingBlocker)
{
  auto in = scene();
  in.obstacles[0].stationary = false;
  in.obstacles[0].speed = 1;
  ExecutingPathRecovery planner;
  auto result = planner.update(in, {});
  EXPECT_TRUE(result.blocked());
  EXPECT_FALSE(result.changed);
}
TEST(ExecutingRecovery, StaleInputAndWithdrawnApprovalCannotRecover)
{
  auto in = scene();
  ExecutingPathRecovery planner;
  in.fresh = false;
  auto result = planner.update(in, {});
  EXPECT_TRUE(result.blocked());
  EXPECT_EQ(result.reason, "stale_input");
  in.fresh = true;
  in.approved = false;
  result = planner.update(in, {});
  EXPECT_TRUE(result.blocked());
  EXPECT_EQ(result.reason, "approval_withdrawn");
}
TEST(ExecutingRecovery, DisabledSearchStillStopsAtConflict)
{
  auto in = scene();
  Parameters p;
  p.enable = false;
  ExecutingPathRecovery planner;
  EXPECT_TRUE(planner.update(in, p).blocked());
  EXPECT_FALSE(planner.active());
}
TEST(ExecutingRecovery, RejectsInsufficientRoadAndReturnDistance)
{
  auto in = scene();
  for (auto & p : in.left_bound) p.y = 3.4;
  ExecutingPathRecovery planner;
  EXPECT_TRUE(planner.update(in, {}).blocked());
  in = scene();
  in.return_deadline = 29;
  EXPECT_TRUE(planner.update(in, {}).blocked());
}
TEST(ExecutingRecovery, PreservesUpstreamZeroAndCanResumeAfterRelease)
{
  auto in = scene();
  ExecutingPathRecovery planner;
  auto initial = planner.update(in, {});
  ASSERT_EQ(initial.state, State::RECOVERED) << initial.reason;
  for (auto & p : in.path) p.velocity = 0;
  auto stopped = planner.update(in, {});
  ASSERT_FALSE(stopped.path.empty());
  for (const auto & p : stopped.path) EXPECT_EQ(p.velocity, 0);
  for (auto & p : in.path) p.velocity = 1;
  auto resumed = planner.update(in, {});
  EXPECT_GT(resumed.path[30].velocity, 0);
}
TEST(ExecutingRecovery, CompletionAndResetRetireRecovery)
{
  auto in = scene();
  ExecutingPathRecovery planner;
  auto initial = planner.update(in, {});
  ASSERT_EQ(initial.state, State::RECOVERED) << initial.reason;
  in.ego = {60, 0};
  auto completed = planner.update(in, {});
  EXPECT_EQ(completed.state, State::COMPLETE);
  EXPECT_FALSE(planner.active());
  in = scene();
  planner.update(in, {});
  planner.reset();
  EXPECT_FALSE(planner.active());
}
TEST(ExecutingRecovery, InvalidParametersAreRejected)
{
  Parameters p;
  p.return_extension_step = 0;
  EXPECT_THROW(p.validate(), std::invalid_argument);
  p = Parameters{};
  p.max_return_extension_distance = 101;
  EXPECT_THROW(p.validate(), std::invalid_argument);
}

TEST(ExecutingRecovery, ClearsAllConnectedBlockers)
{
  auto in = scene();
  in.obstacles.push_back(
    {"second", {{29, -1}, {34, -1}, {34, 1.8}, {29, 1.8}}, {}, 0, .2, 0, true});
  Parameters p;
  p.max_planning_time_ms = 500;
  ExecutingPathRecovery planner;
  auto result = planner.update(in, p);
  ASSERT_EQ(result.state, State::RECOVERED) << result.reason;
  EXPECT_GT(result.hold_until_s, 34.0);
  EXPECT_FALSE(planner.check(in, result.path).blocked());
}
TEST(ExecutingRecovery, ContinuesFromMeasuredPoseDuringReturn)
{
  auto in = scene();
  in.ego = {17, 2.6, std::atan(-.2), 0, 1, 2.6};
  for (auto & p : in.path)
    if (p.x > 15 && p.x < 30) p.yaw = std::atan(-.2);
  in.obstacles[0].polygon = {{24, -1}, {34, -1}, {34, 1.7}, {24, 1.7}};
  Parameters p;
  p.max_planning_time_ms = 500;
  ExecutingPathRecovery planner;
  auto result = planner.update(in, p);
  ASSERT_EQ(result.state, State::RECOVERED) << result.reason;
  EXPECT_FALSE(planner.check(in, result.path).blocked());
}
TEST(ExecutingRecovery, SearchBudgetResumesAndNeverAcceptsUncheckedCandidate)
{
  auto in = scene();
  in.obstacles[0].polygon = {{14, -1}, {27, -1}, {27, 2.7}, {14, 2.7}};
  Parameters p;
  p.max_planning_time_ms = 20;
  ExecutingPathRecovery planner;
  Result result;
  for (int i = 0; i < 30; ++i) {
    result = planner.update(in, p);
    if (result.state == State::RECOVERED) break;
    EXPECT_TRUE(result.blocked());
  }
  ASSERT_EQ(result.state, State::RECOVERED) << result.reason;
  EXPECT_FALSE(planner.check(in, result.path).blocked());
}
TEST(ExecutingRecovery, MirrorsRecoveryOnTheRightSide)
{
  auto in = scene();
  for (auto & p : in.path) {
    p.y = -p.y;
    p.shift = -p.shift;
  }
  in.ego.y = -in.ego.y;
  for (auto & o : in.obstacles)
    for (auto & p : o.polygon) p.y = -p.y;
  auto left = in.left_bound;
  in.left_bound = in.right_bound;
  in.right_bound = left;
  for (auto & p : in.left_bound) p.y = -p.y;
  for (auto & p : in.right_bound) p.y = -p.y;
  ExecutingPathRecovery planner;
  Parameters config;
  config.max_planning_time_ms = 500;
  auto result = planner.update(in, config);
  ASSERT_EQ(result.state, State::RECOVERED) << result.reason;
  EXPECT_LT(result.hold_offset, 0);
  EXPECT_FALSE(planner.check(in, result.path).blocked());
}
TEST(ExecutingRecovery, ObstacleIdChangeCannotBringReturnForward)
{
  auto in = scene();
  ExecutingPathRecovery planner;
  auto initial = planner.update(in, {});
  ASSERT_EQ(initial.state, State::RECOVERED) << initial.reason;
  in.obstacles[0].id = "replacement";
  auto result = planner.update(in, {});
  EXPECT_GE(result.planned_return_s, initial.planned_return_s);
  EXPECT_FALSE(result.blocked());
}
TEST(ExecutingRecovery, LargeSparseGapIsCheckedAsASweep)
{
  auto in = scene();
  in.path = {{0, 3, 0, 0, 1, 3}, {40, 0, 0, 0, 1, 0}};
  ExecutingPathRecovery planner;
  EXPECT_TRUE(planner.check(in, in.path).blocked());
}
TEST(ExecutingRecovery, CannotUseOtherSideToEscapeAnUnsolvableObstacle)
{
  auto in = scene();
  in.obstacles[0].polygon = {{14, -1}, {27, -1}, {27, 4.8}, {14, 4.8}};
  Parameters p;
  p.max_planning_time_ms = 500;
  ExecutingPathRecovery planner;
  auto result = planner.update(in, p);
  EXPECT_TRUE(result.blocked());
  EXPECT_FALSE(result.changed);
}
TEST(ExecutingRecovery, CurvedReferencePreservesHeadingAndSweptClearance)
{
  auto in = scene();
  const auto curve = [](Point p) {
    const double theta = p.x / 100.0;
    const double x = 100 * std::sin(theta), y = 100 * (1 - std::cos(theta));
    p.x = x - std::sin(theta) * p.y;
    p.y = y + std::cos(theta) * p.y;
    p.yaw += theta;
    p.curvature += .01;
    return p;
  };
  for (auto & p : in.reference) p = curve(p);
  for (auto & p : in.path) p = curve(p);
  for (auto & p : in.left_bound) p = curve(p);
  for (auto & p : in.right_bound) p = curve(p);
  for (auto & o : in.obstacles)
    for (auto & p : o.polygon) p = curve(p);
  in.ego = curve(in.ego);
  in.original_return_end = curve(in.original_return_end);
  Parameters config;
  ExecutingPathRecovery planner;
  auto result = planner.update(in, config);
  ASSERT_EQ(result.state, State::RECOVERED) << result.reason;
  EXPECT_FALSE(planner.check(in, result.path).blocked());
}
TEST(ExecutingRecovery, RejectsInvalidOutlineRatherThanCallingItSafe)
{
  auto in = scene();
  in.obstacles[0].polygon = {{0, 0}, {1, 1}};
  ExecutingPathRecovery planner;
  auto result = planner.update(in, {});
  EXPECT_TRUE(result.blocked());
  EXPECT_EQ(result.reason, "invalid_obstacle");
}
TEST(ExecutingRecovery, ExtendsFromOriginalEndpointRatherThanAccumulatingBudget)
{
  auto in = scene();
  Parameters config;
  config.max_planning_time_ms = 500;
  ExecutingPathRecovery planner;
  auto first = planner.update(in, config);
  ASSERT_EQ(first.state, State::RECOVERED) << first.reason;
  in.obstacles[0].polygon = {{14, -1}, {55, -1}, {55, 1.8}, {14, 1.8}};
  auto next = planner.update(in, config);
  EXPECT_TRUE(next.blocked());
  EXPECT_FALSE(next.changed);
  EXPECT_LE(next.planned_return_s, first.original_return_s + 20.0);
}

TEST(ExecutingRecovery, StationaryClassificationDoesNotDiscardPredictedMotion)
{
  auto in = scene();
  in.obstacles.clear();
  Obstacle obstacle{"predicted", {{10, -1}, {11, -1}, {11, 0}, {10, 0}}, {}, 0, .2, 0, true};
  obstacle.predictions.push_back({10, {{10, 2}, {11, 2}, {11, 4}, {10, 4}}});
  in.obstacles.push_back(obstacle);
  ExecutingPathRecovery planner;
  EXPECT_TRUE(planner.check(in, in.path).blocked());
}
TEST(ExecutingRecovery, LowSpeedEnvelopeKeepsDenseOutputAndTwoMeterPerSecondCap)
{
  for (const double speed : {0.3, 1.0, 2.0}) {
    for (int repeat = 0; repeat < 3; ++repeat) {
      auto in = scene();
      in.speed = speed;
      for (auto & p : in.reference) p.velocity = speed;
      for (auto & p : in.path) p.velocity = speed;
      ExecutingPathRecovery planner;
      Result result;
      for (int cycle = 0; cycle < 20; ++cycle) {
        result = planner.update(in, {});
        if (result.state != State::SEARCHING) break;
      }
      ASSERT_EQ(result.state, State::RECOVERED) << speed << ": " << result.reason;
      EXPECT_FALSE(planner.check(in, result.path).blocked());
      for (size_t i = 1; i < result.path.size(); ++i) {
        EXPECT_LE(std::abs(result.path[i].velocity), 2.0);
        EXPECT_LE(
          std::hypot(
            result.path[i].x - result.path[i - 1].x, result.path[i].y - result.path[i - 1].y),
          0.250001);
      }
    }
  }
}

TEST(ExecutingRecovery, DoesNotReplaceNormalKinematicPolicyWithoutACollision)
{
  auto in = scene();
  in.obstacles.clear();
  for (auto & p : in.path) p.curvature = 2.0;
  ExecutingPathRecovery planner;
  // Such a path can never be accepted as a recovery candidate.
  EXPECT_TRUE(planner.check(in, in.path).blocked());
  // No new geometry is requested when the normal path has no collision.
  EXPECT_EQ(planner.update(in, {}).state, State::CLEAR);
  EXPECT_FALSE(planner.active());
}

TEST(ExecutingRecovery, PreservesActualReturnIntervalRatherThanAssumingFifteenMeters)
{
  auto in = scene();
  in.return_transition_length = 8;
  ExecutingPathRecovery planner;
  auto result = planner.update(in, {});
  ASSERT_EQ(result.state, State::RECOVERED) << result.reason;
  EXPECT_GE(result.planned_return_s - result.hold_until_s, 8 - 1e-6);
  EXPECT_LE(result.planned_return_s - result.hold_until_s, 9);
  EXPECT_FALSE(planner.check(in, result.path).blocked());
}

namespace
{
Input capturedCapOverlap()
{
  Input in;
  in.left_bound = {
    {-114.89122495124641, -2.8822646317000635}, {-158.1616666851006, -2.864100172560987}};
  in.right_bound = {
    {-103.44031337021903, 5.879894791888106},
    {-103.43917828980675, 3.0212623198515938},
    {-124.42447849989816, 3.0129343878756876},
    {-124.4278301187944, 5.887589946330757},
    {-158.16134906447567, 5.848259356200535}};
  const double yaw = std::atan2(0.0004, -1.0);
  for (double x = -96.0; x >= -156.0; x -= 0.25) {
    in.reference.push_back({x, 3.76 + (-x - 96.0) * 0.0004, yaw, 0.0, 1.0});
    in.path.push_back({x, 1.0, yaw, 0.0, 1.0});
  }
  in.ego = {-121.0, 1.0, yaw};
  in.speed = 1.0;
  return in;
}
}  // namespace

TEST(ExecutingRecovery, AlignsCapturedMismatchedRoadStartCaps)
{
  const auto in = capturedCapOverlap();
  ExecutingPathRecovery planner;
  EXPECT_FALSE(planner.check(in, in.path).blocked());
}

TEST(ExecutingRecovery, RejectsARealSideCrossingEvenOutsideCommonStationRange)
{
  auto in = capturedCapOverlap();
  in.right_bound[2].y = -4.0;
  ExecutingPathRecovery planner;
  EXPECT_EQ(planner.check(in, in.path).reason, "invalid_road_corridor");
}

TEST(ExecutingRecovery, DoesNotAllowEgoOrFutureSweepOutsideAlignedCaps)
{
  auto in = capturedCapOverlap();
  ExecutingPathRecovery planner;
  in.ego.x = -115.0;
  EXPECT_EQ(planner.check(in, in.path).reason, "invalid_road_corridor");

  in.ego.x = -121.0;
  in.path.push_back({-158.0, 1.0, in.ego.yaw, 0.0, 1.0});
  EXPECT_EQ(planner.check(in, in.path).reason, "outside_corridor");
}
