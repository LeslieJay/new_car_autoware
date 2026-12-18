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

#include <algorithm>
#include <array>
#include <cmath>

namespace autoware::front_collision_warning
{

namespace
{

struct Obb2d
{
  double cx;
  double cy;
  double ux;
  double uy;
  double vx;
  double vy;
  double half_length;
  double half_width;
};

Obb2d makeObb(
  const double cx, const double cy, const double yaw, const double length, const double width)
{
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  return Obb2d{cx, cy, c, s, -s, c, 0.5 * length, 0.5 * width};
}

Obb2d makeAabb(
  const double min_x, const double max_x, const double min_y, const double max_y)
{
  return Obb2d{
    0.5 * (min_x + max_x),
    0.5 * (min_y + max_y),
    1.0,
    0.0,
    0.0,
    1.0,
    0.5 * (max_x - min_x),
    0.5 * (max_y - min_y)};
}

bool overlapsOnAxis(
  const Obb2d & a, const Obb2d & b, const double axis_x, const double axis_y)
{
  const double dx = b.cx - a.cx;
  const double dy = b.cy - a.cy;
  const double dist = std::abs(dx * axis_x + dy * axis_y);
  const double proj_a =
    a.half_length * std::abs(a.ux * axis_x + a.uy * axis_y) +
    a.half_width * std::abs(a.vx * axis_x + a.vy * axis_y);
  const double proj_b =
    b.half_length * std::abs(b.ux * axis_x + b.uy * axis_y) +
    b.half_width * std::abs(b.vx * axis_x + b.vy * axis_y);
  constexpr double eps = 1e-9;
  return dist <= proj_a + proj_b + eps;
}

bool obbIntersects(const Obb2d & a, const Obb2d & b)
{
  const std::array<std::pair<double, double>, 4> axes = {{
    {a.ux, a.uy},
    {a.vx, a.vy},
    {b.ux, b.uy},
    {b.vx, b.vy},
  }};
  for (const auto & [ax, ay] : axes) {
    if (!overlapsOnAxis(a, b, ax, ay)) {
      return false;
    }
  }
  return true;
}

std::optional<double> findFirstHitTime(
  const Obb2d & obj_t0, const double rel_vx, const double rel_vy, const Obb2d & ego_front_box,
  const double horizon, const double dt)
{
  const double step = std::clamp(dt, 0.02, 0.25);
  const int steps = std::max(1, static_cast<int>(std::ceil(horizon / step)));
  for (int i = 0; i <= steps; ++i) {
    const double t = std::min(horizon, static_cast<double>(i) * step);
    Obb2d obj_t = obj_t0;
    obj_t.cx += rel_vx * t;
    obj_t.cy += rel_vy * t;
    if (obbIntersects(obj_t, ego_front_box)) {
      if (i == 0) {
        return 0.0;
      }
      // Refine impact time between (i-1)*step and t via binary search.
      double lo = static_cast<double>(i - 1) * step;
      double hi = t;
      for (int iter = 0; iter < 6; ++iter) {
        const double mid = 0.5 * (lo + hi);
        Obb2d obj_mid = obj_t0;
        obj_mid.cx += rel_vx * mid;
        obj_mid.cy += rel_vy * mid;
        if (obbIntersects(obj_mid, ego_front_box)) {
          hi = mid;
        } else {
          lo = mid;
        }
      }
      return hi;
    }
  }
  return std::nullopt;
}

bool staysInCorridorAtHorizon(
  const Obb2d & obj_t0, const double rel_vx, const double rel_vy, const Obb2d & corridor_box,
  const double check_horizon)
{
  if (!obbIntersects(obj_t0, corridor_box)) {
    return false;
  }
  if (check_horizon <= 0.0) {
    return true;
  }
  Obb2d obj_future = obj_t0;
  obj_future.cx += rel_vx * check_horizon;
  obj_future.cy += rel_vy * check_horizon;
  return obbIntersects(obj_future, corridor_box);
}

bool isHigherRisk(const Risk & candidate, const Risk & current)
{
  if (static_cast<uint8_t>(candidate.level) != static_cast<uint8_t>(current.level)) {
    return static_cast<uint8_t>(candidate.level) > static_cast<uint8_t>(current.level);
  }
  if (candidate.ttc != current.ttc) {
    return candidate.ttc < current.ttc;
  }
  return candidate.gap < current.gap;
}

}  // namespace

std::optional<Risk> evaluateRisk(
  const std::vector<VehicleObservation> & vehicles, const double ego_velocity,
  const Parameters & parameters)
{
  if (!std::isfinite(ego_velocity)) {
    return std::nullopt;
  }

  const double ego_front_x = parameters.ego_front_offset + parameters.front_margin;
  const double corridor_half_y = parameters.ego_half_width + parameters.lateral_margin;
  // Target box representing ego front bumper with 0.5 m rear depth to avoid discrete tunneling.
  const Obb2d ego_front_box =
    makeAabb(ego_front_x - 0.5, ego_front_x, -corridor_half_y, corridor_half_y);
  const double prediction_horizon = parameters.enable_warning_level ?
    std::max(parameters.max_ttc, parameters.warning_max_ttc) :
    parameters.max_ttc;

  std::optional<Risk> best;
  for (std::size_t index = 0; index < vehicles.size(); ++index) {
    const auto & vehicle = vehicles[index];
    if (
      vehicle.is_stationary || !std::isfinite(vehicle.x) || !std::isfinite(vehicle.y) ||
      !std::isfinite(vehicle.yaw) || !std::isfinite(vehicle.length) ||
      !std::isfinite(vehicle.width) || !std::isfinite(vehicle.velocity_x) ||
      !std::isfinite(vehicle.velocity_y) || vehicle.length <= 0.0 || vehicle.width <= 0.0)
    {
      continue;
    }

    const double vx_base = vehicle.velocity_in_base_frame ?
      vehicle.velocity_x :
      (std::cos(vehicle.yaw) * vehicle.velocity_x - std::sin(vehicle.yaw) * vehicle.velocity_y);
    const double vy_base = vehicle.velocity_in_base_frame ?
      vehicle.velocity_y :
      (std::sin(vehicle.yaw) * vehicle.velocity_x + std::cos(vehicle.yaw) * vehicle.velocity_y);
    const double rel_vx = vx_base - ego_velocity;
    const double rel_vy = vy_base;
    const double closing_speed = -rel_vx;

    // Hard closing-speed gate: stationary or retreating vehicles never trigger FCW.
    if (closing_speed < parameters.min_closing_speed) {
      continue;
    }

    const double eff_yaw = vehicle.orientation_available ? vehicle.yaw : 0.0;
    const double eff_length =
      vehicle.orientation_available ? vehicle.length : std::max(vehicle.length, vehicle.width);
    const double eff_width =
      vehicle.orientation_available ? vehicle.width : std::max(vehicle.length, vehicle.width);

    const double half_x = 0.5 * (
      std::abs(std::cos(eff_yaw)) * eff_length + std::abs(std::sin(eff_yaw)) * eff_width);
    if (vehicle.x + half_x <= ego_front_x) {
      continue;
    }

    const double gap = std::max(0.0, vehicle.x - half_x - ego_front_x);
    if (gap > parameters.max_longitudinal_gap) {
      continue;
    }

    const Obb2d obj_t0 = makeObb(vehicle.x, vehicle.y, eff_yaw, eff_length, eff_width);
    const auto hit_ttc = findFirstHitTime(
      obj_t0, rel_vx, rel_vy, ego_front_box, prediction_horizon, parameters.prediction_time_step);

    const double linear_ttc = gap / closing_speed;
    const double check_horizon = std::min(parameters.critical_corridor_check_horizon, linear_ttc);

    bool emergency_triggered = (hit_ttc && *hit_ttc <= parameters.max_ttc);
    if (!emergency_triggered && gap <= parameters.critical_longitudinal_gap) {
      const Obb2d critical_corridor = makeAabb(
        ego_front_x, ego_front_x + parameters.critical_longitudinal_gap,
        -corridor_half_y, corridor_half_y);
      if (staysInCorridorAtHorizon(obj_t0, rel_vx, rel_vy, critical_corridor, check_horizon)) {
        emergency_triggered = true;
      }
    }

    bool warning_triggered = false;
    if (!emergency_triggered && parameters.enable_warning_level) {
      warning_triggered = (hit_ttc && *hit_ttc <= parameters.warning_max_ttc);
      if (!warning_triggered && gap <= parameters.warning_longitudinal_gap) {
        const Obb2d warning_corridor = makeAabb(
          ego_front_x, ego_front_x + parameters.warning_longitudinal_gap,
          -corridor_half_y, corridor_half_y);
        if (staysInCorridorAtHorizon(obj_t0, rel_vx, rel_vy, warning_corridor, check_horizon)) {
          warning_triggered = true;
        }
      }
    }

    if (!emergency_triggered && !warning_triggered) {
      continue;
    }

    const double effective_ttc = hit_ttc ? *hit_ttc : linear_ttc;
    const Risk candidate{
      index,
      emergency_triggered ? RiskLevel::EMERGENCY : RiskLevel::WARNING,
      gap,
      closing_speed,
      effective_ttc,
      vx_base,
      vy_base,
      vehicle.x + rel_vx * effective_ttc,
      vehicle.y + rel_vy * effective_ttc};

    if (!best || isHigherRisk(candidate, *best)) {
      best = candidate;
    }
  }
  return best;
}

WarningStateMachine::WarningStateMachine(const Parameters & parameters)
: parameters_(parameters) {}

bool WarningStateMachine::update(
  const double now, const bool autonomous, const bool ego_stopped, const bool inputs_fresh,
  const bool raw_risk)
{
  return updateLevel(
    now, autonomous, ego_stopped, inputs_fresh,
    raw_risk ? RiskLevel::EMERGENCY : RiskLevel::NORMAL) != RiskLevel::NORMAL;
}

RiskLevel WarningStateMachine::updateLevel(
  const double now, const bool autonomous, const bool ego_stopped, const bool inputs_fresh,
  const RiskLevel raw_level)
{
  constexpr double epsilon = 1e-9;
  if (!std::isfinite(now)) {
    reset();
    return RiskLevel::NORMAL;
  }
  if (last_update_ && now < *last_update_) {
    reset();
    return RiskLevel::NORMAL;
  }
  last_update_ = now;

  if (!autonomous || !ego_stopped || !inputs_fresh) {
    reset();
    return RiskLevel::NORMAL;
  }

  if (!stopped_since_) {
    stopped_since_ = now;
  }
  if (now - *stopped_since_ + epsilon < parameters_.ego_stop_hold_time) {
    risk_since_.reset();
    emergency_since_.reset();
    clear_since_.reset();
    downgrade_since_.reset();
    return active_level_;
  }

  const RiskLevel effective_raw =
    (!parameters_.enable_warning_level && raw_level == RiskLevel::WARNING) ?
    RiskLevel::NORMAL :
    raw_level;

  if (effective_raw == RiskLevel::EMERGENCY) {
    clear_since_.reset();
    downgrade_since_.reset();
    if (!risk_since_) {
      risk_since_ = now;
    }
    if (!emergency_since_) {
      emergency_since_ = now;
    }
    if (now - *emergency_since_ + epsilon >= parameters_.on_time_buffer) {
      active_level_ = RiskLevel::EMERGENCY;
    } else if (
      parameters_.enable_warning_level &&
      active_level_ == RiskLevel::NORMAL &&
      now - *risk_since_ + epsilon >= parameters_.on_time_buffer)
    {
      active_level_ = RiskLevel::WARNING;
    }
  } else if (effective_raw == RiskLevel::WARNING) {
    clear_since_.reset();
    emergency_since_.reset();
    if (!risk_since_) {
      risk_since_ = now;
    }
    if (active_level_ == RiskLevel::NORMAL) {
      if (now - *risk_since_ + epsilon >= parameters_.on_time_buffer) {
        active_level_ = RiskLevel::WARNING;
      }
    } else if (active_level_ == RiskLevel::EMERGENCY) {
      if (!downgrade_since_) {
        downgrade_since_ = now;
      }
      if (now - *downgrade_since_ + epsilon >= parameters_.off_time_buffer) {
        active_level_ = RiskLevel::WARNING;
        downgrade_since_.reset();
      }
    }
  } else {
    risk_since_.reset();
    emergency_since_.reset();
    downgrade_since_.reset();
    if (active_level_ != RiskLevel::NORMAL) {
      if (!clear_since_) {
        clear_since_ = now;
      }
      if (now - *clear_since_ + epsilon >= parameters_.off_time_buffer) {
        active_level_ = RiskLevel::NORMAL;
        clear_since_.reset();
      }
    }
  }
  return active_level_;
}

void WarningStateMachine::reset()
{
  stopped_since_.reset();
  risk_since_.reset();
  emergency_since_.reset();
  clear_since_.reset();
  downgrade_since_.reset();
  last_update_.reset();
  active_level_ = RiskLevel::NORMAL;
}

}  // namespace autoware::front_collision_warning
