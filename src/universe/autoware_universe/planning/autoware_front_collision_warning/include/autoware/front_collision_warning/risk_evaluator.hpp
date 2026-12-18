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

#ifndef AUTOWARE__FRONT_COLLISION_WARNING__RISK_EVALUATOR_HPP_
#define AUTOWARE__FRONT_COLLISION_WARNING__RISK_EVALUATOR_HPP_

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace autoware::front_collision_warning
{

enum class RiskLevel : uint8_t
{
  NORMAL = 0,
  WARNING = 1,
  EMERGENCY = 2,
};

struct Parameters
{
  double ego_front_offset{0.0};
  double ego_half_width{0.0};
  double front_margin{0.0};
  double lateral_margin{0.5};
  double max_longitudinal_gap{8.0};
  double critical_longitudinal_gap{1.5};
  double warning_longitudinal_gap{3.0};
  double min_closing_speed{0.2};
  double max_ttc{3.0};
  double warning_max_ttc{4.5};
  double prediction_time_step{0.1};
  double critical_corridor_check_horizon{0.5};
  double ego_stop_hold_time{0.5};
  double on_time_buffer{0.3};
  double off_time_buffer{0.5};
  bool enable_warning_level{false};
};

struct VehicleObservation
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double length{0.0};
  double width{0.0};
  double velocity_x{0.0};
  double velocity_y{0.0};
  bool is_stationary{false};
  bool orientation_available{true};
  bool velocity_in_base_frame{false};
};

struct Risk
{
  std::size_t index{0};
  RiskLevel level{RiskLevel::EMERGENCY};
  double gap{0.0};
  double closing_speed{0.0};
  double ttc{0.0};
  double velocity_x_base{0.0};
  double velocity_y_base{0.0};
  double predicted_hit_x{0.0};
  double predicted_hit_y{0.0};
};

std::optional<Risk> evaluateRisk(
  const std::vector<VehicleObservation> & vehicles, double ego_velocity,
  const Parameters & parameters);

class WarningStateMachine
{
public:
  explicit WarningStateMachine(const Parameters & parameters);

  bool update(
    double now, bool autonomous, bool ego_stopped, bool inputs_fresh, bool raw_risk);
  RiskLevel updateLevel(
    double now, bool autonomous, bool ego_stopped, bool inputs_fresh, RiskLevel raw_level);
  void reset();

private:
  Parameters parameters_;
  std::optional<double> stopped_since_;
  std::optional<double> risk_since_;
  std::optional<double> emergency_since_;
  std::optional<double> clear_since_;
  std::optional<double> downgrade_since_;
  std::optional<double> last_update_;
  RiskLevel active_level_{RiskLevel::NORMAL};
};

}  // namespace autoware::front_collision_warning

#endif  // AUTOWARE__FRONT_COLLISION_WARNING__RISK_EVALUATOR_HPP_
