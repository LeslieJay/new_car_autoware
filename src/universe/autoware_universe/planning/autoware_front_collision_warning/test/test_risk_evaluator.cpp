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

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace autoware::front_collision_warning
{

namespace
{

Parameters defaultEgoParams()
{
  Parameters parameters;
  parameters.ego_front_offset = 1.554;
  parameters.ego_half_width = 0.6525;
  return parameters;
}

}  // namespace

TEST(RiskEvaluator, DetectsVehicleClosingInsideFrontCorridor)
{
  const auto parameters = defaultEgoParams();
  VehicleObservation vehicle;
  vehicle.x = 7.0;
  vehicle.y = 0.0;
  vehicle.yaw = 0.0;
  vehicle.length = 4.0;
  vehicle.width = 1.8;
  vehicle.velocity_x = -2.0;
  vehicle.velocity_y = 0.0;

  const auto risk = evaluateRisk({vehicle}, 0.0, parameters);

  ASSERT_TRUE(risk.has_value());
  EXPECT_EQ(risk->level, RiskLevel::EMERGENCY);
  EXPECT_NEAR(risk->gap, 3.446, 1e-3);
  EXPECT_NEAR(risk->closing_speed, 2.0, 1e-6);
  EXPECT_NEAR(risk->ttc, 1.723, 0.05);
}

TEST(RiskEvaluator, IgnoresStaticRetreatingAndAdjacentVehicles)
{
  const auto parameters = defaultEgoParams();

  VehicleObservation static_vehicle;
  static_vehicle.x = 5.0;
  static_vehicle.length = 4.0;
  static_vehicle.width = 1.8;

  VehicleObservation adjacent_vehicle = static_vehicle;
  adjacent_vehicle.y = 3.0;
  adjacent_vehicle.velocity_x = -2.0;

  VehicleObservation retreating_close = static_vehicle;
  retreating_close.x = 4.2;  // gap ~0.65 m < critical_longitudinal_gap, but retreating!
  retreating_close.velocity_x = 0.5;

  VehicleObservation stationary_flagged = static_vehicle;
  stationary_flagged.x = 4.2;
  stationary_flagged.velocity_x = -0.3;  // tracker noise on stationary target
  stationary_flagged.is_stationary = true;

  EXPECT_FALSE(evaluateRisk({static_vehicle}, 0.0, parameters));
  EXPECT_FALSE(evaluateRisk({adjacent_vehicle}, 0.0, parameters));
  EXPECT_FALSE(evaluateRisk({retreating_close}, 0.0, parameters));
  EXPECT_FALSE(evaluateRisk({stationary_flagged}, 0.0, parameters));
}

TEST(RiskEvaluator, UsesCriticalGapEvenWhenTtcIsLong)
{
  Parameters parameters = defaultEgoParams();
  parameters.ego_front_offset = 1.5;
  parameters.ego_half_width = 0.65;

  VehicleObservation slowly_closing;
  slowly_closing.x = 4.4;
  slowly_closing.length = 4.0;
  slowly_closing.width = 1.8;
  slowly_closing.velocity_x = -0.25;

  const auto risk = evaluateRisk({slowly_closing}, 0.0, parameters);

  ASSERT_TRUE(risk.has_value());
  EXPECT_EQ(risk->level, RiskLevel::EMERGENCY);
  EXPECT_NEAR(risk->gap, 0.9, 1e-6);
  EXPECT_GT(risk->ttc, parameters.max_ttc);
}

TEST(RiskEvaluator, RotatesObjectLocalVelocityIntoBaseFrame)
{
  const auto parameters = defaultEgoParams();
  VehicleObservation oncoming;
  oncoming.x = 6.0;
  oncoming.yaw = M_PI;
  oncoming.length = 4.0;
  oncoming.width = 1.8;
  oncoming.velocity_x = 2.0;

  const auto risk = evaluateRisk({oncoming}, 0.0, parameters);

  ASSERT_TRUE(risk.has_value());
  EXPECT_NEAR(risk->closing_speed, 2.0, 1e-6);
}

TEST(RiskEvaluator, AvoidsFalsePositiveOnCrossingVehicleLeavingCorridor)
{
  const auto parameters = defaultEgoParams();
  // Vehicle 5 m ahead moving laterally out of corridor with slight negative x velocity.
  VehicleObservation crossing;
  crossing.x = 6.5;
  crossing.y = 0.5;
  crossing.yaw = M_PI_2;  // facing +y
  crossing.length = 4.0;
  crossing.width = 1.8;
  crossing.velocity_x = 2.5;   // local +x -> base +y (leaving corridor fast)
  crossing.velocity_y = 0.35;  // local +y -> base -x (closing_speed = 0.35)

  EXPECT_FALSE(evaluateRisk({crossing}, 0.0, parameters));
}

TEST(RiskEvaluator, AvoidsFalsePositiveOnAngledAdjacentLongTruck)
{
  const auto parameters = defaultEgoParams();
  // 6 m truck in adjacent lane angled at 45 deg; AABB would bleed into corridor, OBB does not.
  VehicleObservation truck;
  truck.x = 6.0;
  truck.y = 3.2;
  truck.yaw = M_PI / 4.0;
  truck.length = 6.0;
  truck.width = 2.2;
  truck.velocity_x = -0.5;
  truck.velocity_y = 0.0;
  truck.velocity_in_base_frame = true;

  EXPECT_FALSE(evaluateRisk({truck}, 0.0, parameters));
}

TEST(RiskEvaluator, DetectsObliqueCutInApproachingEgoFront)
{
  const auto parameters = defaultEgoParams();
  // Vehicle currently outside lateral corridor (y = 2.4 m), moving obliquely toward ego front.
  VehicleObservation cut_in;
  cut_in.x = 5.5;
  cut_in.y = 2.4;
  cut_in.yaw = -2.4;
  cut_in.length = 4.0;
  cut_in.width = 1.8;
  cut_in.velocity_x = 2.2;  // local forward velocity -> hits ego front within ~1.8 s

  const auto risk = evaluateRisk({cut_in}, 0.0, parameters);

  ASSERT_TRUE(risk.has_value());
  EXPECT_EQ(risk->level, RiskLevel::EMERGENCY);
  EXPECT_LT(risk->ttc, parameters.max_ttc);
}

TEST(RiskEvaluator, SupportsOptionalTwoStageWarningLevel)
{
  Parameters parameters = defaultEgoParams();
  parameters.enable_warning_level = true;
  parameters.max_ttc = 2.5;
  parameters.warning_max_ttc = 4.5;

  VehicleObservation medium_range;
  medium_range.x = 9.0;  // gap = 9.0 - 2.0 - 1.554 = 5.446 m, v = 1.5 m/s -> ttc ~3.63 s
  medium_range.length = 4.0;
  medium_range.width = 1.8;
  medium_range.velocity_x = -1.5;

  const auto risk = evaluateRisk({medium_range}, 0.0, parameters);
  ASSERT_TRUE(risk.has_value());
  EXPECT_EQ(risk->level, RiskLevel::WARNING);
}

TEST(RiskEvaluator, RejectsInvalidObservations)
{
  const auto parameters = defaultEgoParams();
  VehicleObservation zero_length;
  zero_length.x = 5.0;
  zero_length.length = 0.0;
  zero_length.width = 1.8;
  zero_length.velocity_x = -2.0;

  VehicleObservation not_finite;
  not_finite.x = std::numeric_limits<double>::quiet_NaN();
  not_finite.length = 4.0;
  not_finite.width = 1.8;
  not_finite.velocity_x = -2.0;

  EXPECT_FALSE(evaluateRisk({zero_length}, 0.0, parameters));
  EXPECT_FALSE(evaluateRisk({not_finite}, 0.0, parameters));
}

TEST(WarningStateMachine, AppliesStopHoldAndOnOffBuffers)
{
  Parameters parameters;
  WarningStateMachine state(parameters);

  EXPECT_FALSE(state.update(0.0, true, true, true, true));
  EXPECT_FALSE(state.update(0.5, true, true, true, true));
  EXPECT_FALSE(state.update(0.79, true, true, true, true));
  EXPECT_TRUE(state.update(0.80, true, true, true, true));
  EXPECT_TRUE(state.update(1.0, true, true, true, false));
  EXPECT_TRUE(state.update(1.49, true, true, true, false));
  EXPECT_FALSE(state.update(1.50, true, true, true, false));
}

TEST(WarningStateMachine, ClearsImmediatelyWhenPrerequisitesFail)
{
  Parameters parameters;
  parameters.ego_stop_hold_time = 0.0;
  parameters.on_time_buffer = 0.0;
  WarningStateMachine state(parameters);

  EXPECT_TRUE(state.update(1.0, true, true, true, true));
  EXPECT_FALSE(state.update(1.1, false, true, true, true));
  EXPECT_TRUE(state.update(2.0, true, true, true, true));
  EXPECT_FALSE(state.update(2.1, true, true, false, true));
  EXPECT_TRUE(state.update(3.0, true, true, true, true));
  EXPECT_FALSE(state.update(2.0, true, true, true, true));
}

TEST(WarningStateMachine, HandlesWarningAndEmergencyTransitions)
{
  Parameters parameters;
  parameters.enable_warning_level = true;
  parameters.ego_stop_hold_time = 0.0;
  parameters.on_time_buffer = 0.2;
  parameters.off_time_buffer = 0.5;
  WarningStateMachine state(parameters);

  EXPECT_EQ(state.updateLevel(0.0, true, true, true, RiskLevel::WARNING), RiskLevel::NORMAL);
  EXPECT_EQ(state.updateLevel(0.2, true, true, true, RiskLevel::WARNING), RiskLevel::WARNING);
  EXPECT_EQ(state.updateLevel(0.3, true, true, true, RiskLevel::EMERGENCY), RiskLevel::WARNING);
  EXPECT_EQ(state.updateLevel(0.5, true, true, true, RiskLevel::EMERGENCY), RiskLevel::EMERGENCY);
  EXPECT_EQ(state.updateLevel(0.6, true, true, true, RiskLevel::WARNING), RiskLevel::EMERGENCY);
  EXPECT_EQ(state.updateLevel(1.1, true, true, true, RiskLevel::WARNING), RiskLevel::WARNING);
  EXPECT_EQ(state.updateLevel(1.2, true, true, true, RiskLevel::NORMAL), RiskLevel::WARNING);
  EXPECT_EQ(state.updateLevel(1.7, true, true, true, RiskLevel::NORMAL), RiskLevel::NORMAL);
}

}  // namespace autoware::front_collision_warning
