// Copyright 2026 BYD.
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

#include "agv_high_precision_reverse_controller/precision_reverse_controller.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <deque>
#include <limits>
#include <string>
#include <vector>

namespace agv_high_precision_reverse_controller
{

namespace
{
std::vector<PathPoint> straightPath()
{
  return {{0.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, {-2.0, 0.0, 0.0}};
}
}  // namespace

TEST(PrecisionReverseController, DefaultArrivalTolerancesAreEightCentimetersAndFiveDegrees)
{
  const ControllerParameters parameters;
  EXPECT_DOUBLE_EQ(parameters.goal_distance_tolerance, 0.080);
  EXPECT_NEAR(parameters.goal_yaw_tolerance, M_PI / 36.0, 1.0e-12);
  EXPECT_DOUBLE_EQ(parameters.stop_speed_tolerance, 0.001);
}

TEST(PrecisionReverseController, RejectsForwardPath)
{
  PrecisionReverseController controller;
  std::string reason;
  EXPECT_FALSE(controller.setPath({{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, &reason));
  EXPECT_EQ(reason, "path contains a forward segment");
}

TEST(PrecisionReverseController, ClearPathInvalidatesOldCommand)
{
  PrecisionReverseController controller;
  ASSERT_TRUE(controller.setPath(straightPath()));
  EXPECT_TRUE(controller.compute({0.0, 0.0, 0.0, 0.0}, 0.02).valid);
  controller.clearPath();
  EXPECT_FALSE(controller.compute({0.0, 0.0, 0.0, 0.0}, 0.02).valid);
}

TEST(PrecisionReverseController, ProjectsContinuouslyAndUsesRemainingArcLength)
{
  PrecisionReverseController controller;
  ASSERT_TRUE(controller.setPath(straightPath()));
  const auto result = controller.compute({-0.75, 0.0, 0.0, -0.1}, 0.02);
  ASSERT_TRUE(result.valid);
  EXPECT_NEAR(result.projected_s, 0.75, 1.0e-9);
  EXPECT_NEAR(result.remaining_s, 1.25, 1.0e-9);
  EXPECT_NEAR(result.lateral_error, 0.0, 1.0e-9);
}

TEST(PrecisionReverseController, CorrectsLeftLateralErrorWithRightSteering)
{
  ControllerParameters parameters;
  parameters.max_steering_rate = 100.0;
  PrecisionReverseController controller(parameters);
  ASSERT_TRUE(controller.setPath(straightPath()));
  const auto result = controller.compute({-0.5, 0.10, 0.0, -0.1}, 0.02);
  ASSERT_TRUE(result.valid);
  EXPECT_GT(result.lateral_error, 0.0);
  EXPECT_LT(result.steering_angle, 0.0);
}

TEST(PrecisionReverseController, BrakingProfileSlowsNearGoal)
{
  ControllerParameters parameters;
  parameters.max_acceleration = 100.0;
  parameters.max_deceleration = 100.0;
  PrecisionReverseController far_controller(parameters);
  PrecisionReverseController near_controller(parameters);
  ASSERT_TRUE(far_controller.setPath(straightPath()));
  ASSERT_TRUE(near_controller.setPath(straightPath()));
  const auto far = far_controller.compute({-0.2, 0.0, 0.0, 0.0}, 0.02);
  const auto near = near_controller.compute({-1.90, 0.0, 0.0, 0.0}, 0.02);
  ASSERT_TRUE(far.valid);
  ASSERT_TRUE(near.valid);
  EXPECT_GT(far.target_speed, near.target_speed);
  EXPECT_GE(near.target_speed, parameters.min_creep_speed);
}

TEST(PrecisionReverseController, MeasuredSpeedAdvancesBrakingOnset)
{
  ControllerParameters parameters;
  parameters.max_acceleration = 100.0;
  parameters.max_deceleration = 100.0;
  parameters.stop_margin = 0.060;
  parameters.braking_response_time = 0.35;
  PrecisionReverseController stopped_controller(parameters);
  PrecisionReverseController moving_controller(parameters);
  ASSERT_TRUE(stopped_controller.setPath(straightPath()));
  ASSERT_TRUE(moving_controller.setPath(straightPath()));

  const auto stopped = stopped_controller.compute({-1.65, 0.0, 0.0, 0.0}, 0.02);
  const auto moving = moving_controller.compute({-1.65, 0.0, 0.0, -0.30}, 0.02);
  ASSERT_TRUE(stopped.valid);
  ASSERT_TRUE(moving.valid);
  EXPECT_LT(moving.target_speed, stopped.target_speed);
}

TEST(PrecisionReverseController, RequiresPoseAndSpeedToDeclareGoal)
{
  PrecisionReverseController controller;
  ASSERT_TRUE(controller.setPath(straightPath()));
  EXPECT_FALSE(controller.compute({-2.0, 0.0, 0.0, -0.1}, 0.02).goal_reached);
  EXPECT_TRUE(controller.compute({-2.0, 0.0, 0.0, 0.0}, 0.02).goal_reached);
}

TEST(PrecisionReverseController, StopsAfterOvershootingGoal)
{
  PrecisionReverseController controller;
  ASSERT_TRUE(controller.setPath(straightPath()));
  const auto result = controller.compute({-2.10, 0.0, 0.0, 0.0}, 0.02);
  ASSERT_TRUE(result.valid);
  EXPECT_TRUE(result.tracking_error);
  EXPECT_EQ(result.target_speed, 0.0);
}

TEST(PrecisionReverseController, ClosedLoopStraightReverseConvergesFromOffset)
{
  PrecisionReverseController controller;
  ASSERT_TRUE(controller.setPath(straightPath()));
  VehicleState vehicle{0.0, 0.10, 0.0, 0.0};
  TrackingResult result;
  constexpr double dt = 0.02;
  for (std::size_t cycle = 0; cycle < 1500U; ++cycle) {
    result = controller.compute(vehicle, dt);
    ASSERT_TRUE(result.valid);
    ASSERT_FALSE(result.tracking_error);
    if (result.goal_reached) {
      break;
    }
    vehicle.speed = -result.target_speed;
    vehicle.x += vehicle.speed * std::cos(vehicle.yaw) * dt;
    vehicle.y += vehicle.speed * std::sin(vehicle.yaw) * dt;
    vehicle.yaw +=
      vehicle.speed / controller.parameters().wheel_base * std::tan(result.steering_angle) * dt;
  }
  vehicle.speed = 0.0;
  result = controller.compute(vehicle, dt);
  EXPECT_TRUE(result.goal_reached);
  EXPECT_LT(result.goal_distance, controller.parameters().goal_distance_tolerance);
  EXPECT_LT(result.goal_yaw_error, controller.parameters().goal_yaw_tolerance);
}

TEST(PrecisionReverseController, ClampsInvalidParametersAndProjectSpeedLimit)
{
  ControllerParameters parameters;
  parameters.max_reverse_speed = 5.0;
  parameters.wheel_base = -1.0;
  parameters.goal_distance_tolerance = 0.025;
  parameters.stop_speed_tolerance = 0.001;
  parameters.stop_trigger_distance = 0.060;
  parameters.max_lateral_error = std::numeric_limits<double>::quiet_NaN();
  PrecisionReverseController controller(parameters);

  EXPECT_LE(controller.parameters().max_reverse_speed, 2.0);
  EXPECT_GE(controller.parameters().wheel_base, 0.10);
  EXPECT_DOUBLE_EQ(controller.parameters().stop_speed_tolerance, 0.001);
  EXPECT_LT(
    controller.parameters().stop_trigger_distance,
    controller.parameters().goal_distance_tolerance);
  EXPECT_TRUE(std::isfinite(controller.parameters().max_lateral_error));
}

TEST(PrecisionReverseController, StopZoneOutOfToleranceDoesNotDeadlock)
{
  ControllerParameters parameters;
  parameters.goal_distance_tolerance = 0.120;
  parameters.goal_yaw_tolerance = 0.050;
  parameters.stop_trigger_distance = 0.015;
  PrecisionReverseController controller(parameters);
  ASSERT_TRUE(controller.setPath(straightPath()));

  // Stopped inside stop_trigger_distance longitudinally, but yaw exceeds tolerance (0.12 > 0.05).
  const auto result = controller.compute({-1.995, 0.0, 0.12, 0.0}, 0.02);
  ASSERT_TRUE(result.valid);
  EXPECT_FALSE(result.goal_reached);
  EXPECT_FALSE(result.tracking_error);
  EXPECT_TRUE(result.in_stop_zone);
  EXPECT_TRUE(result.stop_zone_out_of_tolerance);
  EXPECT_EQ(result.target_speed, 0.0);
}

TEST(PrecisionReverseController, SmoothDecelerationWithoutStepAtLargeGoalTolerance)
{
  ControllerParameters parameters;
  parameters.max_acceleration = 100.0;
  parameters.max_deceleration = 100.0;
  parameters.braking_response_time = 0.0;
  parameters.goal_distance_tolerance = 0.120;
  parameters.stop_margin = 0.060;
  parameters.stop_trigger_distance = 0.015;
  PrecisionReverseController controller(parameters);
  ASSERT_TRUE(controller.setPath(straightPath()));

  // Crossing goal_distance_tolerance (0.12 m) must keep smoothly decelerating rather than dropping
  // immediately to 0.0 m/s.
  const auto before_tol = controller.compute({-1.87, 0.0, 0.0, -0.15}, 0.02);
  const auto inside_tol = controller.compute({-1.89, 0.0, 0.0, -0.15}, 0.02);
  const auto creep_zone = controller.compute({-1.96, 0.0, 0.0, -0.05}, 0.02);
  const auto stop_zone = controller.compute({-1.99, 0.0, 0.0, -0.035}, 0.02);

  ASSERT_TRUE(before_tol.valid);
  ASSERT_TRUE(inside_tol.valid);
  ASSERT_TRUE(creep_zone.valid);
  ASSERT_TRUE(stop_zone.valid);
  EXPECT_GT(inside_tol.target_speed, parameters.min_creep_speed);
  EXPECT_LT(before_tol.target_speed - inside_tol.target_speed, 0.05);
  EXPECT_NEAR(creep_zone.target_speed, parameters.min_creep_speed, 1.0e-6);
  EXPECT_EQ(stop_zone.target_speed, 0.0);
  EXPECT_TRUE(stop_zone.in_stop_zone);
}

TEST(PrecisionReverseController, CurvedApproachDoesNotTriggerPrematureGoalProjectionStop)
{
  // Reverse 90-deg arc (R = 2.0 m): start (0, 0, yaw=0), reverse along arc to (-2, -2, yaw=+pi/2).
  // Motion tangent is (-cos(theta), -sin(theta)) = (-cos(yaw), -sin(yaw)), so yaw = +theta.
  constexpr double R = 2.0;
  std::vector<PathPoint> arc_path;
  for (int i = 0; i <= 150; ++i) {
    const double theta = (M_PI / 2.0) * static_cast<double>(i) / 150.0;
    arc_path.push_back(
      PathPoint{-R * std::sin(theta), -R * (1.0 - std::cos(theta)), theta, 0.0, 0.0});
  }

  PrecisionReverseController controller;
  ASSERT_TRUE(controller.setPath(arc_path));
  const auto result = controller.compute({0.0, 0.0, 0.0, -0.1}, 0.02);
  ASSERT_TRUE(result.valid);
  EXPECT_FALSE(result.in_stop_zone);
  EXPECT_GT(result.target_speed, 0.0);
}

TEST(PrecisionReverseController, ClosedLoopDelayedVehicleConvergesWithinProjectSpeedLimit)
{
  ControllerParameters parameters;
  parameters.goal_distance_tolerance = 0.020;
  parameters.goal_yaw_tolerance = M_PI / 180.0;
  parameters.stop_margin = 0.060;
  parameters.stop_trigger_distance = 0.005;
  PrecisionReverseController controller(parameters);

  std::vector<PathPoint> path;
  for (int i = 0; i <= 200; ++i) {
    path.push_back(PathPoint{-0.02 * static_cast<double>(i), 0.0, 0.0, 0.0, 0.0});
  }
  ASSERT_TRUE(controller.setPath(path));

  // Simulated BYD DELAY_STEER_VEL dynamics (steer delay 0.24s / tau 0.27s, vel delay 0.10s / tau 0.10s).
  constexpr double dt = 0.02;
  std::deque<double> steer_queue(12U, 0.0);
  std::deque<double> vel_queue(5U, 0.0);
  double actual_steer = 0.0;
  double actual_vel = 0.0;
  double max_abs_speed = 0.0;

  VehicleState vehicle{0.0, 0.15, 0.06, 0.0};
  TrackingResult result;
  std::size_t settled = 0U;
  for (std::size_t cycle = 0; cycle < 2000U; ++cycle) {
    result = controller.compute(vehicle, dt);
    ASSERT_TRUE(result.valid);
    ASSERT_FALSE(result.tracking_error);
    ASSERT_FALSE(result.stop_zone_out_of_tolerance);

    const double cmd_vel = result.goal_reached ? 0.0 : -result.target_speed;
    const double cmd_steer = result.goal_reached ? actual_steer : result.steering_angle;
    vel_queue.push_back(cmd_vel);
    const double delayed_vel_cmd = vel_queue.front();
    vel_queue.pop_front();
    steer_queue.push_back(cmd_steer);
    const double delayed_steer_cmd = steer_queue.front();
    steer_queue.pop_front();

    actual_vel += (delayed_vel_cmd - actual_vel) * (dt / 0.10);
    actual_steer += (delayed_steer_cmd - actual_steer) * (dt / 0.27);

    vehicle.speed = actual_vel;
    vehicle.x += vehicle.speed * std::cos(vehicle.yaw) * dt;
    vehicle.y += vehicle.speed * std::sin(vehicle.yaw) * dt;
    vehicle.yaw +=
      vehicle.speed / controller.parameters().wheel_base * std::tan(actual_steer) * dt;
    max_abs_speed = std::max(max_abs_speed, std::abs(vehicle.speed));

    if (result.goal_reached) {
      ++settled;
      if (settled >= 10U) {
        break;
      }
    } else {
      settled = 0U;
    }
  }

  EXPECT_GE(settled, 10U);
  EXPECT_LE(max_abs_speed, 2.0);
  EXPECT_LT(result.goal_distance, parameters.goal_distance_tolerance);
  EXPECT_LT(result.goal_yaw_error, parameters.goal_yaw_tolerance);
}

TEST(PrecisionReverseController, ReverseDubinsPlansOffsetAndCurvedPathsWithoutForwardSegment)
{
  ReversePlanParameters plan_params;
  const PathPoint start{0.0, 0.0, 0.0, 0.0, 0.0};
  const std::vector<PathPoint> goals{
    {-4.0, 0.35, 0.0, 0.0, 0.0},
    {-4.0, -0.35, 0.12, 0.0, 0.0},
    {-2.5, -2.5, M_PI / 2.0, 0.0, 0.0},
  };

  for (const auto & goal : goals) {
    std::string reason;
    auto path = PrecisionReverseController::planReverseDubinsPath(
      start, goal, plan_params, &reason);
    ASSERT_FALSE(path.empty()) << "Failed for goal (" << goal.x << ", " << goal.y << "): "
                               << reason;
    EXPECT_LT(std::hypot(path.back().x - goal.x, path.back().y - goal.y), 0.02);
    EXPECT_LT(std::abs(std::atan2(
      std::sin(path.back().yaw - goal.yaw), std::cos(path.back().yaw - goal.yaw))), 0.02);

    PrecisionReverseController controller;
    std::string set_reason;
    EXPECT_TRUE(controller.setPath(path, &set_reason)) << set_reason;
  }
}

TEST(PrecisionReverseController, RecordedLongReverseGoalFitsExtendedPathLimit)
{
  // 2026-12-16 bag: goal was 25.26 m behind the vehicle, beyond the old 15 m limit.
  ReversePlanParameters params;
  const PathPoint start{-106.79509010446856, -20.738878387526192, 0.4605998098636973};
  const PathPoint goal{-129.75, -31.28, 0.488692190558412};

  std::string reason;
  auto path = PrecisionReverseController::planReverseDubinsPath(start, goal, params, &reason);
  ASSERT_FALSE(path.empty()) << reason;
  PrecisionReverseController controller;
  ASSERT_TRUE(controller.setPath(path, &reason)) << reason;
  EXPECT_GT(controller.path().back().s, 25.0);
  EXPECT_LE(controller.path().back().s, 100.0);
  EXPECT_NEAR(path.back().x, goal.x, 0.02);
  EXPECT_NEAR(path.back().y, goal.y, 0.02);

  // Keep the length bound effective after increasing it.
  params.max_path_length = 15.0;
  EXPECT_TRUE(
    PrecisionReverseController::planReverseDubinsPath(start, goal, params).empty());
  params.max_path_length = 100.0;
  const PathPoint beyond_limit{-207.0, -20.738878387526192, 0.4605998098636973};
  EXPECT_TRUE(
    PrecisionReverseController::planReverseDubinsPath(start, beyond_limit, params).empty());
}

TEST(PrecisionReverseController, RecordedLongReverseGoalCompletesInSimplePlant)
{
  ReversePlanParameters params;
  const PathPoint start{-106.79509010446856, -20.738878387526192, 0.4605998098636973};
  const PathPoint goal{-129.75, -31.28, 0.488692190558412};
  const auto path = PrecisionReverseController::planReverseDubinsPath(start, goal, params);
  ASSERT_FALSE(path.empty());

  PrecisionReverseController controller;
  ASSERT_TRUE(controller.setPath(path));
  VehicleState vehicle{start.x, start.y, start.yaw, 0.0};
  TrackingResult result;
  constexpr double dt = 0.02;
  double max_abs_speed = 0.0;
  std::size_t settled = 0U;
  for (std::size_t cycle = 0; cycle < 6000U; ++cycle) {
    result = controller.compute(vehicle, dt);
    ASSERT_TRUE(result.valid) << result.reason;
    ASSERT_FALSE(result.tracking_error) << result.reason;
    vehicle.speed = -result.target_speed;
    max_abs_speed = std::max(max_abs_speed, std::abs(vehicle.speed));
    vehicle.x += vehicle.speed * std::cos(vehicle.yaw) * dt;
    vehicle.y += vehicle.speed * std::sin(vehicle.yaw) * dt;
    vehicle.yaw +=
      vehicle.speed / controller.parameters().wheel_base * std::tan(result.steering_angle) * dt;
    settled = result.goal_reached ? settled + 1U : 0U;
    if (settled >= 10U) {
      break;
    }
  }
  EXPECT_GE(settled, 10U);
  EXPECT_LE(max_abs_speed, 2.0);
  EXPECT_LT(result.goal_distance, controller.parameters().goal_distance_tolerance);
}

TEST(PrecisionReverseController, ReverseDubinsSafetyGateRejectsLoopingDetourPath)
{
  ReversePlanParameters plan_params;
  const PathPoint start{0.0, 0.0, 0.0, 0.0, 0.0};
  // Short distance with large lateral offset forces a ~270-360 deg loop at R=2.0 m.
  const PathPoint close_offset_goal{-0.8, 0.6, 0.0, 0.0, 0.0};
  std::string reason;
  const auto path = PrecisionReverseController::planReverseDubinsPath(
    start, close_offset_goal, plan_params, &reason);
  EXPECT_TRUE(path.empty());
  EXPECT_NE(reason.find("safety gate"), std::string::npos);
}

TEST(PrecisionReverseController, StartupSteerAlignmentHoldsZeroSpeedUntilAlignedOrTimeout)
{
  constexpr double R = 2.0;
  std::vector<PathPoint> arc_path;
  for (int i = 0; i <= 100; ++i) {
    const double theta = (M_PI / 2.0) * static_cast<double>(i) / 100.0;
    arc_path.push_back(
      PathPoint{-R * std::sin(theta), -R * (1.0 - std::cos(theta)), theta, 0.0, 0.0});
  }

  ControllerParameters params;
  params.enable_startup_steer_align = true;
  params.startup_steer_align_tolerance = 0.05;
  params.startup_steer_align_timeout = 0.20;
  PrecisionReverseController controller(params);
  ASSERT_TRUE(controller.setPath(arc_path));

  // Measured steering stays at 0.0 while path needs ~-0.46 rad: must hold zero speed first.
  const auto hold_res = controller.compute({0.0, 0.0, 0.0, 0.0, 0.0}, 0.05);
  ASSERT_TRUE(hold_res.valid);
  EXPECT_TRUE(hold_res.aligning_steering);
  EXPECT_EQ(hold_res.target_speed, 0.0);

  // Exceeding timeout releases alignment so high-friction steering cannot deadlock startup.
  TrackingResult released;
  for (int i = 0; i < 6; ++i) {
    released = controller.compute({0.0, 0.0, 0.0, 0.0, 0.0}, 0.05);
  }
  ASSERT_TRUE(released.valid);
  EXPECT_FALSE(released.aligning_steering);
  EXPECT_GT(released.target_speed, 0.0);
}

TEST(PrecisionReverseController, BoundedProjectionWindowPreventsFarJump)
{
  // Build a long reverse path that loops close to the start point at its end (distance 0.15 m).
  std::vector<PathPoint> path;
  for (int i = 0; i <= 100; ++i) {
    path.push_back(PathPoint{-0.04 * static_cast<double>(i), 0.0, 0.0, 0.0, 0.0});
  }
  // Add a 180-deg arc and return parallel at y = -0.15 (still reverse-only).
  constexpr double R = 1.0;
  for (int i = 1; i <= 60; ++i) {
    const double th = M_PI * static_cast<double>(i) / 60.0;
    path.push_back(PathPoint{-4.0 - R * std::sin(th), -R * (1.0 - std::cos(th)), th, 0.0, 0.0});
  }
  for (int i = 1; i <= 100; ++i) {
    path.push_back(PathPoint{-4.0 + 0.04 * static_cast<double>(i), -2.0 * R, M_PI, 0.0, 0.0});
  }

  PrecisionReverseController controller;
  ASSERT_TRUE(controller.setPath(path));

  const auto first = controller.compute({-0.02, 0.0, 0.0, -0.1}, 0.02);
  ASSERT_TRUE(first.valid);
  EXPECT_LT(first.segment_index, 5U);

  // Even if state were perturbed laterally, bounded window prevents jumping to far segment > 50.
  const auto next = controller.compute({-0.06, -0.05, 0.0, -0.1}, 0.02);
  ASSERT_TRUE(next.valid);
  EXPECT_LE(next.segment_index, 35U);
}

TEST(PrecisionReverseController, PreviewFeedforwardAndSmoothingImproveCurvedTracking)
{
  ReversePlanParameters plan_params;
  const PathPoint start{0.0, 0.0, 0.0, 0.0, 0.0};
  const PathPoint goal{-4.5, -0.80, 0.0, 0.0, 0.0};
  auto path = PrecisionReverseController::planReverseDubinsPath(start, goal, plan_params);
  ASSERT_FALSE(path.empty());

  auto run_sim = [&](ControllerParameters params) {
      PrecisionReverseController controller(params);
      EXPECT_TRUE(controller.setPath(path));
      constexpr double dt = 0.02;
      std::deque<double> steer_queue(12U, 0.0);  // 0.24 s pure delay
      std::deque<double> vel_queue(5U, 0.0);     // 0.10 s pure delay
      double actual_steer = 0.0;
      double actual_vel = 0.0;
      VehicleState vehicle{0.0, 0.0, 0.0, 0.0, 0.0};
      double sum_sq_lat = 0.0;
      double max_lat = 0.0;
      double max_abs_speed = 0.0;
      std::size_t samples = 0U;
      std::size_t settled = 0U;
      TrackingResult last;

      for (std::size_t cycle = 0; cycle < 2500U; ++cycle) {
        vehicle.steering_angle = actual_steer;
        last = controller.compute(vehicle, dt);
        if (!last.valid || last.tracking_error) {
          break;
        }
        sum_sq_lat += last.lateral_error * last.lateral_error;
        max_lat = std::max(max_lat, std::abs(last.lateral_error));
        ++samples;

        const double cmd_vel = last.goal_reached ? 0.0 : -last.target_speed;
        const double cmd_steer = last.goal_reached ? actual_steer : last.steering_angle;
        vel_queue.push_back(cmd_vel);
        const double delayed_vel = vel_queue.front();
        vel_queue.pop_front();
        steer_queue.push_back(cmd_steer);
        const double delayed_steer = steer_queue.front();
        steer_queue.pop_front();

        actual_vel += (delayed_vel - actual_vel) * (dt / 0.10);
        actual_steer += (delayed_steer - actual_steer) * (dt / 0.27);
        vehicle.speed = actual_vel;
        vehicle.x += vehicle.speed * std::cos(vehicle.yaw) * dt;
        vehicle.y += vehicle.speed * std::sin(vehicle.yaw) * dt;
        vehicle.yaw +=
          vehicle.speed / controller.parameters().wheel_base * std::tan(actual_steer) * dt;
        max_abs_speed = std::max(max_abs_speed, std::abs(vehicle.speed));

        if (last.goal_reached) {
          ++settled;
          if (settled >= 10U) {
            break;
          }
        } else {
          settled = 0U;
        }
      }
      struct Metrics
      {
        bool converged;
        double lat_rmse;
        double lat_max;
        double goal_dist;
        double goal_yaw;
        double max_speed;
        std::string reason;
      };
      return Metrics{
        settled >= 10U,
        samples > 0U ? std::sqrt(sum_sq_lat / static_cast<double>(samples)) : 999.0,
        max_lat,
        last.goal_distance,
        last.goal_yaw_error,
        max_abs_speed,
        last.reason};
    };

  ControllerParameters phase1_params;
  phase1_params.steer_preview_time = 0.0;
  phase1_params.curvature_smoothing_window = 0U;
  phase1_params.enable_startup_steer_align = false;
  phase1_params.goal_distance_tolerance = 0.030;
  phase1_params.goal_yaw_tolerance = 0.050;

  ControllerParameters phase2_params = phase1_params;
  phase2_params.steer_preview_time = 0.24;
  phase2_params.curvature_smoothing_window = 5U;
  phase2_params.enable_startup_steer_align = true;

  const auto m1 = run_sim(phase1_params);
  const auto m2 = run_sim(phase2_params);

  RecordProperty("phase1_lat_rmse_m", std::to_string(m1.lat_rmse));
  RecordProperty("phase1_lat_max_m", std::to_string(m1.lat_max));
  RecordProperty("phase1_goal_dist_m", std::to_string(m1.goal_dist));
  RecordProperty("phase1_goal_yaw_rad", std::to_string(m1.goal_yaw));
  RecordProperty("phase1_reason", m1.reason);
  RecordProperty("phase2_lat_rmse_m", std::to_string(m2.lat_rmse));
  RecordProperty("phase2_lat_max_m", std::to_string(m2.lat_max));
  RecordProperty("phase2_goal_dist_m", std::to_string(m2.goal_dist));
  RecordProperty("phase2_goal_yaw_rad", std::to_string(m2.goal_yaw));
  RecordProperty("phase2_reason", m2.reason);

  EXPECT_TRUE(m2.converged)
    << "phase2 failed: dist=" << m2.goal_dist << " yaw=" << m2.goal_yaw
    << " reason=" << m2.reason;
  EXPECT_LE(m1.max_speed, 2.0);
  EXPECT_LE(m2.max_speed, 2.0);
  EXPECT_LT(m2.lat_rmse, m1.lat_rmse);
  EXPECT_LT(m2.lat_max, m1.lat_max);
  EXPECT_LT(m2.goal_dist, m1.goal_dist);
  EXPECT_LT(m2.goal_yaw, m1.goal_yaw);
}

}  // namespace agv_high_precision_reverse_controller
