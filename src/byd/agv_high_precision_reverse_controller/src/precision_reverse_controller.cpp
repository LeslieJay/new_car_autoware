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

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

namespace agv_high_precision_reverse_controller
{

namespace
{
constexpr double kMinimumSegmentLength = 1.0e-6;
constexpr double kMinimumDt = 1.0e-3;
constexpr double kMaximumDt = 0.2;
constexpr double kProjectMaxSpeedMps = 2.0;
constexpr double kFinalApproachYawGateRad = 0.5235987755982988;  // 30 deg
constexpr double kTwoPi = 2.0 * M_PI;
constexpr std::size_t kProjectionBackwardWindow = 8U;
constexpr std::size_t kProjectionForwardWindow = 30U;

enum class DubinsSegment : std::uint8_t
{
  LEFT = 0,
  STRAIGHT = 1,
  RIGHT = 2
};

struct DubinsCandidate
{
  std::array<DubinsSegment, 3> segments;
  std::array<double, 3> lengths;
};

double mod2pi(double angle)
{
  double v = std::fmod(angle, kTwoPi);
  if (v < 0.0) {
    v += kTwoPi;
  }
  if (v > kTwoPi - 1.0e-7 || v < 1.0e-9) {
    return 0.0;
  }
  return v;
}

PathPoint sampleDubinsNormalized(
  const PathPoint & start,
  double start_motion_yaw,
  double rho,
  const DubinsCandidate & candidate,
  double seg)
{
  double x = 0.0;
  double y = 0.0;
  double phi = start_motion_yaw;
  double remaining = std::max(0.0, seg);
  for (std::size_t i = 0; i < 3U && remaining > 0.0; ++i) {
    const double v = std::min(remaining, candidate.lengths[i]);
    remaining -= v;
    switch (candidate.segments[i]) {
      case DubinsSegment::LEFT:
        x += std::sin(phi + v) - std::sin(phi);
        y += -std::cos(phi + v) + std::cos(phi);
        phi += v;
        break;
      case DubinsSegment::RIGHT:
        x += -std::sin(phi - v) + std::sin(phi);
        y += std::cos(phi - v) - std::cos(phi);
        phi -= v;
        break;
      case DubinsSegment::STRAIGHT:
        x += v * std::cos(phi);
        y += v * std::sin(phi);
        break;
    }
  }
  return PathPoint{
    start.x + x * rho,
    start.y + y * rho,
    std::atan2(std::sin(phi - M_PI), std::cos(phi - M_PI)),
    0.0,
    0.0};
}
}  // namespace

ControllerParameters PrecisionReverseController::sanitizeParameters(ControllerParameters p)
{
  auto finiteOr = [](double value, double fallback) {
      return std::isfinite(value) ? value : fallback;
    };
  p.wheel_base = std::max(0.10, finiteOr(p.wheel_base, 1.008));
  p.max_steering_angle = std::clamp(finiteOr(p.max_steering_angle, 1.0), 0.05, 1.40);
  p.max_steering_rate = std::max(0.05, finiteOr(p.max_steering_rate, 0.50));
  p.steering_offset = std::clamp(
    finiteOr(p.steering_offset, 0.0), -p.max_steering_angle, p.max_steering_angle);
  p.lateral_gain = std::max(0.0, finiteOr(p.lateral_gain, 1.20));
  p.heading_gain = std::max(0.0, finiteOr(p.heading_gain, 1.80));
  p.softening_speed = std::max(0.01, finiteOr(p.softening_speed, 0.15));
  p.steer_preview_time = std::clamp(finiteOr(p.steer_preview_time, 0.24), 0.0, 1.0);
  p.curvature_smoothing_window = std::min<std::size_t>(p.curvature_smoothing_window, 25U);
  p.startup_steer_align_tolerance = std::clamp(
    finiteOr(p.startup_steer_align_tolerance, 0.08), 0.01, 0.50);
  p.startup_steer_align_timeout = std::clamp(
    finiteOr(p.startup_steer_align_timeout, 1.5), 0.0, 10.0);

  p.max_reverse_speed = std::clamp(
    finiteOr(p.max_reverse_speed, 0.35), 0.01, kProjectMaxSpeedMps);
  p.min_creep_speed = std::clamp(finiteOr(p.min_creep_speed, 0.035), 0.005, p.max_reverse_speed);
  p.comfortable_deceleration = std::max(0.05, finiteOr(p.comfortable_deceleration, 0.25));
  p.braking_response_time = std::clamp(
    finiteOr(p.braking_response_time, 0.35), 0.0, 2.0);
  p.stop_margin = std::max(0.0, finiteOr(p.stop_margin, 0.015));
  p.final_approach_distance = std::max(0.05, finiteOr(p.final_approach_distance, 0.60));
  p.max_acceleration = std::max(0.05, finiteOr(p.max_acceleration, 0.30));
  p.max_deceleration = std::max(0.05, finiteOr(p.max_deceleration, 0.50));
  p.speed_kp = std::max(0.0, finiteOr(p.speed_kp, 1.50));
  p.speed_ki = std::max(0.0, finiteOr(p.speed_ki, 0.20));
  p.integral_limit = std::max(0.0, finiteOr(p.integral_limit, 0.50));

  p.goal_distance_tolerance = std::max(0.005, finiteOr(p.goal_distance_tolerance, 0.020));
  p.goal_yaw_tolerance = std::max(0.002, finiteOr(p.goal_yaw_tolerance, 0.017453292519943295));
  p.stop_speed_tolerance = std::max(0.005, finiteOr(p.stop_speed_tolerance, 0.025));
  const double max_stop_trigger = std::max(0.0, p.goal_distance_tolerance - 0.002);
  p.stop_trigger_distance = std::clamp(
    finiteOr(p.stop_trigger_distance, 0.005), 0.0, max_stop_trigger);
  p.overshoot_tolerance = std::max(0.005, finiteOr(p.overshoot_tolerance, 0.040));
  p.max_lateral_error = std::max(0.05, finiteOr(p.max_lateral_error, 0.40));
  p.max_heading_error = std::max(0.05, finiteOr(p.max_heading_error, 0.60));
  return p;
}

std::vector<PathPoint> PrecisionReverseController::planReverseDubinsPath(
  const PathPoint & start,
  const PathPoint & goal,
  const ReversePlanParameters & params,
  std::string * reason)
{
  if (
    !std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.yaw) ||
    !std::isfinite(goal.x) || !std::isfinite(goal.y) || !std::isfinite(goal.yaw))
  {
    if (reason) {
      *reason = "start or goal pose is not finite";
    }
    return {};
  }

  const double rho = std::max(0.10, params.turning_radius);
  const double resolution = std::max(0.005, params.path_resolution);
  const double min_len = std::max(0.02, params.min_path_length);
  const double max_len = std::max(min_len + 0.10, params.max_path_length);

  const double dx = goal.x - start.x;
  const double dy = goal.y - start.y;
  const double straight_dist = std::hypot(dx, dy);
  if (straight_dist < kMinimumSegmentLength) {
    if (reason) {
      *reason = "goal is too close to start";
    }
    return {};
  }

  const double start_motion_yaw = normalizeAngle(start.yaw + M_PI);
  const double goal_motion_yaw = normalizeAngle(goal.yaw + M_PI);
  const double theta = std::atan2(dy, dx);
  const double alpha = mod2pi(start_motion_yaw - theta);
  const double beta = mod2pi(goal_motion_yaw - theta);
  const double d = straight_dist / rho;
  const double sa = std::sin(alpha);
  const double ca = std::cos(alpha);
  const double sb = std::sin(beta);
  const double cb = std::cos(beta);
  const double c_ab = std::cos(alpha - beta);

  std::vector<DubinsCandidate> candidates;
  candidates.reserve(6U);

  // LSL
  {
    const double tmp = 2.0 + d * d - 2.0 * c_ab + 2.0 * d * (sa - sb);
    if (tmp >= 0.0) {
      const double p = std::sqrt(tmp);
      const double phi = std::atan2(cb - ca, d + sa - sb);
      candidates.push_back(
        DubinsCandidate{
          {DubinsSegment::LEFT, DubinsSegment::STRAIGHT, DubinsSegment::LEFT},
          {mod2pi(-alpha + phi), p, mod2pi(beta - phi)}});
    }
  }
  // RSR
  {
    const double tmp = 2.0 + d * d - 2.0 * c_ab + 2.0 * d * (sb - sa);
    if (tmp >= 0.0) {
      const double p = std::sqrt(tmp);
      const double phi = std::atan2(ca - cb, d - sa + sb);
      candidates.push_back(
        DubinsCandidate{
          {DubinsSegment::RIGHT, DubinsSegment::STRAIGHT, DubinsSegment::RIGHT},
          {mod2pi(alpha - phi), p, mod2pi(-beta + phi)}});
    }
  }
  // LSR
  {
    const double tmp = -2.0 + d * d + 2.0 * c_ab + 2.0 * d * (sa + sb);
    if (tmp >= 0.0) {
      const double p = std::sqrt(tmp);
      const double phi = std::atan2(-ca - cb, d + sa + sb) - std::atan2(-2.0, p);
      candidates.push_back(
        DubinsCandidate{
          {DubinsSegment::LEFT, DubinsSegment::STRAIGHT, DubinsSegment::RIGHT},
          {mod2pi(-alpha + phi), p, mod2pi(-beta + phi)}});
    }
  }
  // RSL
  {
    const double tmp = d * d - 2.0 + 2.0 * c_ab - 2.0 * d * (sa + sb);
    if (tmp >= 0.0) {
      const double p = std::sqrt(tmp);
      const double phi = std::atan2(ca + cb, d - sa - sb) - std::atan2(2.0, p);
      candidates.push_back(
        DubinsCandidate{
          {DubinsSegment::RIGHT, DubinsSegment::STRAIGHT, DubinsSegment::LEFT},
          {mod2pi(alpha - phi), p, mod2pi(beta - phi)}});
    }
  }
  // RLR
  {
    const double tmp = (6.0 - d * d + 2.0 * c_ab + 2.0 * d * (sa - sb)) / 8.0;
    if (std::abs(tmp) <= 1.0) {
      const double p = mod2pi(kTwoPi - std::acos(tmp));
      const double t = mod2pi(alpha - std::atan2(ca - cb, d - sa + sb) + p * 0.5);
      const double q = mod2pi(alpha - beta - t + p);
      candidates.push_back(
        DubinsCandidate{
          {DubinsSegment::RIGHT, DubinsSegment::LEFT, DubinsSegment::RIGHT},
          {t, p, q}});
    }
  }
  // LRL
  {
    const double tmp = (6.0 - d * d + 2.0 * c_ab + 2.0 * d * (sb - sa)) / 8.0;
    if (std::abs(tmp) <= 1.0) {
      const double p = mod2pi(kTwoPi - std::acos(tmp));
      const double t = mod2pi(-alpha - std::atan2(ca - cb, d + sa - sb) + p * 0.5);
      const double q = mod2pi(beta - alpha - t + p);
      candidates.push_back(
        DubinsCandidate{
          {DubinsSegment::LEFT, DubinsSegment::RIGHT, DubinsSegment::LEFT},
          {t, p, q}});
    }
  }

  const double heading_delta = std::abs(normalizeAngle(goal.yaw - start.yaw));
  const double max_allowed_length = std::min(
    max_len,
    std::max(straight_dist * params.max_detour_ratio, straight_dist + params.max_detour_margin));
  const double max_allowed_turn = std::min(
    params.max_total_turn_rad, heading_delta + params.max_extra_turn_rad);
  const double line_ux = dx / straight_dist;
  const double line_uy = dy / straight_dist;

  double best_length = std::numeric_limits<double>::max();
  std::vector<PathPoint> best_path;
  bool rejected_by_sanity_gate = false;

  for (const auto & cand : candidates) {
    if (
      !std::isfinite(cand.lengths[0]) || !std::isfinite(cand.lengths[1]) ||
      !std::isfinite(cand.lengths[2]))
    {
      continue;
    }
    const double norm_len = cand.lengths[0] + cand.lengths[1] + cand.lengths[2];
    const double actual_len = norm_len * rho;
    if (!std::isfinite(actual_len) || actual_len < min_len || actual_len > max_len) {
      continue;
    }

    // Verify endpoint consistency before applying safety gates.
    const PathPoint endpoint = sampleDubinsNormalized(start, start_motion_yaw, rho, cand, norm_len);
    if (
      std::hypot(endpoint.x - goal.x, endpoint.y - goal.y) > 1.0e-2 ||
      std::abs(normalizeAngle(endpoint.yaw - goal.yaw)) > 1.0e-2)
    {
      continue;
    }

    double total_turn = 0.0;
    for (std::size_t i = 0; i < 3U; ++i) {
      if (cand.segments[i] != DubinsSegment::STRAIGHT) {
        total_turn += cand.lengths[i];
      }
    }
    if (actual_len > max_allowed_length || total_turn > max_allowed_turn) {
      rejected_by_sanity_gate = true;
      continue;
    }

    const std::size_t steps = std::max<std::size_t>(
      2U, static_cast<std::size_t>(std::ceil(actual_len / resolution)) + 1U);
    std::vector<PathPoint> sampled;
    sampled.reserve(steps);
    bool exceeds_corridor = false;
    for (std::size_t i = 0; i < steps; ++i) {
      const double seg = norm_len * static_cast<double>(i) / static_cast<double>(steps - 1U);
      const PathPoint pt = sampleDubinsNormalized(start, start_motion_yaw, rho, cand, seg);
      const double perp = std::abs((pt.x - start.x) * (-line_uy) + (pt.y - start.y) * line_ux);
      if (perp > params.max_corridor_deviation) {
        exceeds_corridor = true;
        break;
      }
      sampled.push_back(pt);
    }
    if (exceeds_corridor) {
      rejected_by_sanity_gate = true;
      continue;
    }

    if (actual_len < best_length) {
      best_length = actual_len;
      best_path = std::move(sampled);
    }
  }

  if (best_path.empty() && reason) {
    *reason = rejected_by_sanity_gate ?
      "reverse-only path rejected by detour/turn/corridor safety gate" :
      "no bounded-curvature reverse-only path within length limits";
  }
  return best_path;
}

PrecisionReverseController::PrecisionReverseController(ControllerParameters parameters)
: parameters_(sanitizeParameters(std::move(parameters)))
{
}

bool PrecisionReverseController::setPath(std::vector<PathPoint> path, std::string * reason)
{
  if (path.size() < 2U) {
    if (reason) {
      *reason = "path must contain at least two points";
    }
    return false;
  }

  double cumulative_s = 0.0;
  for (std::size_t i = 0; i < path.size(); ++i) {
    if (!std::isfinite(path[i].x) || !std::isfinite(path[i].y) || !std::isfinite(path[i].yaw)) {
      if (reason) {
        *reason = "path contains a non-finite point";
      }
      return false;
    }
    if (i > 0U) {
      const double ds = std::hypot(path[i].x - path[i - 1U].x, path[i].y - path[i - 1U].y);
      if (ds < kMinimumSegmentLength) {
        if (reason) {
          *reason = "path contains duplicate adjacent points";
        }
        return false;
      }
      // A reverse-only path advances opposite to the vehicle's reference heading.
      const double motion_projection = (path[i].x - path[i - 1U].x) * std::cos(path[i - 1U].yaw) +
        (path[i].y - path[i - 1U].y) * std::sin(path[i - 1U].yaw);
      if (motion_projection > 0.05 * ds) {
        if (reason) {
          *reason = "path contains a forward segment";
        }
        return false;
      }
      cumulative_s += ds;
    }
    path[i].s = cumulative_s;
  }

  // Curvature uses signed vehicle velocity. Since s increases while reversing,
  // kappa = -d(yaw)/ds for the bicycle model yaw_rate = velocity * kappa.
  std::vector<double> raw_curvature(path.size(), 0.0);
  for (std::size_t i = 0; i < path.size(); ++i) {
    const std::size_t previous = i == 0U ? i : i - 1U;
    const std::size_t next = i + 1U < path.size() ? i + 1U : i;
    const double ds = path[next].s - path[previous].s;
    raw_curvature[i] =
      ds > kMinimumSegmentLength ? -normalizeAngle(path[next].yaw - path[previous].yaw) / ds : 0.0;
  }

  const std::size_t smooth_w = parameters_.curvature_smoothing_window;
  for (std::size_t i = 0; i < path.size(); ++i) {
    if (smooth_w == 0U || path.size() < 3U) {
      path[i].curvature = raw_curvature[i];
      continue;
    }
    const std::size_t begin = i > smooth_w ? i - smooth_w : 0U;
    const std::size_t end = std::min(path.size() - 1U, i + smooth_w);
    double sum = 0.0;
    for (std::size_t k = begin; k <= end; ++k) {
      sum += raw_curvature[k];
    }
    path[i].curvature = sum / static_cast<double>(end - begin + 1U);
  }

  path_ = std::move(path);
  reset();
  return true;
}

TrackingResult PrecisionReverseController::compute(
  const VehicleState & state, double dt, std::optional<double> external_speed_limit)
{
  TrackingResult result;
  if (path_.size() < 2U) {
    result.reason = "no path";
    return result;
  }
  if (
    !std::isfinite(state.x) || !std::isfinite(state.y) || !std::isfinite(state.yaw) ||
    !std::isfinite(state.speed))
  {
    result.reason = "vehicle state is not finite";
    return result;
  }

  const Projection projection = project(state);
  if (!projection.valid) {
    result.reason = "path projection failed";
    return result;
  }

  last_segment_index_ = projection.segment_index;
  has_projected_ = true;
  // Reject large backward jumps caused by a self-intersection, but permit localization corrections.
  last_projected_s_ = std::max(projection.s, last_projected_s_ - 0.10);
  result.projected_s = last_projected_s_;
  result.remaining_s = std::max(0.0, path_.back().s - result.projected_s);
  result.segment_index = projection.segment_index;

  const double dx = state.x - projection.x;
  const double dy = state.y - projection.y;
  result.lateral_error = -std::sin(projection.yaw) * dx + std::cos(projection.yaw) * dy;
  result.heading_error = normalizeAngle(state.yaw - projection.yaw);

  const PathPoint & goal = path_.back();
  result.goal_distance = std::hypot(goal.x - state.x, goal.y - state.y);
  result.goal_yaw_error = std::abs(normalizeAngle(state.yaw - goal.yaw));
  result.goal_reached = result.goal_distance <= parameters_.goal_distance_tolerance &&
    result.goal_yaw_error <= parameters_.goal_yaw_tolerance &&
    std::abs(state.speed) <= parameters_.stop_speed_tolerance;

  const double past_goal =
    -(state.x - goal.x) * std::cos(goal.yaw) - (state.y - goal.y) * std::sin(goal.yaw);
  const double goal_longitudinal_remaining = -past_goal;
  const bool use_goal_longitudinal =
    result.remaining_s <= parameters_.final_approach_distance &&
    result.goal_yaw_error <= kFinalApproachYawGateRad;
  const double effective_remaining =
    use_goal_longitudinal ? std::max(0.0, goal_longitudinal_remaining) : result.remaining_s;
  result.in_stop_zone = effective_remaining <= parameters_.stop_trigger_distance;
  result.stop_zone_out_of_tolerance =
    result.in_stop_zone && !result.goal_reached &&
    std::abs(state.speed) <= parameters_.stop_speed_tolerance;

  result.tracking_error = std::abs(result.lateral_error) > parameters_.max_lateral_error ||
    std::abs(result.heading_error) > parameters_.max_heading_error ||
    past_goal > parameters_.overshoot_tolerance;
  if (result.tracking_error) {
    result.valid = true;
    result.reason = "tracking error exceeds safety limit";
    result.acceleration = -parameters_.max_deceleration;
    return result;
  }
  if (result.goal_reached) {
    result.valid = true;
    result.reason = "goal reached";
    result.acceleration = -parameters_.max_deceleration;
    return result;
  }
  if (result.stop_zone_out_of_tolerance) {
    result.valid = true;
    result.reason = "stopped at goal zone out of tolerance";
    result.steering_angle = last_steering_;
    result.target_speed = 0.0;
    result.acceleration = -parameters_.max_deceleration;
    return result;
  }

  const double speed_magnitude = std::abs(state.speed);
  const double velocity_scale = std::max(speed_magnitude, parameters_.softening_speed);
  const double preview_s = std::min(
    path_.back().s, result.projected_s + speed_magnitude * parameters_.steer_preview_time);
  const double preview_curvature = sampleCurvatureAt(preview_s);
  const double feedforward = std::atan(parameters_.wheel_base * preview_curvature);
  const double lateral_feedback =
    -std::atan2(parameters_.lateral_gain * result.lateral_error, velocity_scale);
  const double heading_feedback = parameters_.heading_gain * result.heading_error;
  const double raw_steering =
    feedforward + lateral_feedback + heading_feedback + parameters_.steering_offset;

  const double bounded_dt = std::clamp(dt, kMinimumDt, kMaximumDt);
  if (!steering_initialized_) {
    if (state.steering_angle && std::isfinite(*state.steering_angle)) {
      last_steering_ = std::clamp(
        *state.steering_angle, -parameters_.max_steering_angle, parameters_.max_steering_angle);
    }
    steering_initialized_ = true;
  }
  const double steering_step = parameters_.max_steering_rate * bounded_dt;
  result.steering_angle =
    std::clamp(raw_steering, last_steering_ - steering_step, last_steering_ + steering_step);
  result.steering_angle = std::clamp(
    result.steering_angle, -parameters_.max_steering_angle, parameters_.max_steering_angle);
  last_steering_ = result.steering_angle;

  if (
    parameters_.enable_startup_steer_align && startup_align_pending_ &&
    state.steering_angle && std::isfinite(*state.steering_angle) &&
    speed_magnitude <= parameters_.stop_speed_tolerance && !result.in_stop_zone)
  {
    const double target_clamped = std::clamp(
      raw_steering, -parameters_.max_steering_angle, parameters_.max_steering_angle);
    const double steer_gap = std::abs(target_clamped - *state.steering_angle);
    if (
      steer_gap > parameters_.startup_steer_align_tolerance &&
      startup_align_elapsed_ < parameters_.startup_steer_align_timeout)
    {
      startup_align_elapsed_ += bounded_dt;
      result.aligning_steering = true;
      result.target_speed = 0.0;
      last_target_speed_ = 0.0;
      result.acceleration = -parameters_.max_deceleration;
      result.valid = true;
      result.reason = "aligning steering before reverse motion";
      return result;
    }
    startup_align_pending_ = false;
  } else if (speed_magnitude > parameters_.stop_speed_tolerance) {
    startup_align_pending_ = false;
  }

  // Reserve the distance traveled at the measured speed while braking takes effect.
  // This shifts the stopping-speed envelope earlier as actual speed rises.
  const double response_distance = speed_magnitude * parameters_.braking_response_time;
  const double braking_distance = std::max(
    0.0, effective_remaining - parameters_.stop_margin - response_distance);
  double desired_speed = std::min(
    parameters_.max_reverse_speed,
    std::sqrt(2.0 * parameters_.comfortable_deceleration * braking_distance));
  if (result.remaining_s < parameters_.final_approach_distance) {
    const double error_scale =
      std::clamp(1.0 - std::abs(result.lateral_error) / parameters_.max_lateral_error, 0.25, 1.0);
    desired_speed *= error_scale;
  }
  if (!result.in_stop_zone) {
    desired_speed = std::max(desired_speed, parameters_.min_creep_speed);
  } else {
    desired_speed = 0.0;
  }
  if (external_speed_limit) {
    desired_speed = std::min(desired_speed, std::max(0.0, *external_speed_limit));
  }
  desired_speed = std::min(desired_speed, parameters_.max_reverse_speed);

  const double maximum_up_step = parameters_.max_acceleration * bounded_dt;
  const double maximum_down_step = parameters_.max_deceleration * bounded_dt;
  result.target_speed = std::clamp(
    desired_speed, std::max(0.0, last_target_speed_ - maximum_down_step),
    last_target_speed_ + maximum_up_step);
  last_target_speed_ = result.target_speed;

  const double speed_error = result.target_speed - speed_magnitude;
  const double candidate_integral = std::clamp(
    speed_integral_ + speed_error * bounded_dt, -parameters_.integral_limit,
    parameters_.integral_limit);
  const double raw_acceleration =
    parameters_.speed_kp * speed_error + parameters_.speed_ki * candidate_integral;
  result.acceleration =
    std::clamp(raw_acceleration, -parameters_.max_deceleration, parameters_.max_acceleration);
  if (
    raw_acceleration == result.acceleration ||
    (raw_acceleration > result.acceleration && speed_error < 0.0) ||
    (raw_acceleration < result.acceleration && speed_error > 0.0))
  {
    speed_integral_ = candidate_integral;
  }

  result.valid = true;
  result.reason = "tracking";
  return result;
}

void PrecisionReverseController::reset()
{
  last_segment_index_ = 0U;
  has_projected_ = false;
  steering_initialized_ = false;
  last_projected_s_ = 0.0;
  last_steering_ = 0.0;
  resetLongitudinalControl();
}

void PrecisionReverseController::resetLongitudinalControl()
{
  last_target_speed_ = 0.0;
  speed_integral_ = 0.0;
  startup_align_pending_ = true;
  startup_align_elapsed_ = 0.0;
}

void PrecisionReverseController::clearPath()
{
  path_.clear();
  reset();
}

PrecisionReverseController::Projection PrecisionReverseController::project(
  const VehicleState & state) const
{
  Projection best;
  best.squared_distance = std::numeric_limits<double>::max();
  if (path_.size() < 2U) {
    return best;
  }
  const std::size_t max_seg = path_.size() - 2U;
  const std::size_t begin = has_projected_ ?
    (last_segment_index_ > kProjectionBackwardWindow ?
    last_segment_index_ - kProjectionBackwardWindow : 0U) :
    0U;
  const std::size_t end = has_projected_ ?
    std::min(max_seg, last_segment_index_ + kProjectionForwardWindow) :
    max_seg;

  for (std::size_t i = begin; i <= end; ++i) {
    const double sx = path_[i + 1U].x - path_[i].x;
    const double sy = path_[i + 1U].y - path_[i].y;
    const double length_squared = sx * sx + sy * sy;
    if (length_squared < kMinimumSegmentLength * kMinimumSegmentLength) {
      continue;
    }
    const double ratio = std::clamp(
      ((state.x - path_[i].x) * sx + (state.y - path_[i].y) * sy) / length_squared, 0.0, 1.0);
    const double x = path_[i].x + ratio * sx;
    const double y = path_[i].y + ratio * sy;
    const double squared_distance = (state.x - x) * (state.x - x) + (state.y - y) * (state.y - y);
    if (squared_distance < best.squared_distance) {
      best.valid = true;
      best.segment_index = i;
      best.ratio = ratio;
      best.x = x;
      best.y = y;
      best.yaw = interpolateAngle(path_[i].yaw, path_[i + 1U].yaw, ratio);
      best.curvature = path_[i].curvature + ratio * (path_[i + 1U].curvature - path_[i].curvature);
      best.s = path_[i].s + ratio * (path_[i + 1U].s - path_[i].s);
      best.squared_distance = squared_distance;
    }
  }
  return best;
}

double PrecisionReverseController::sampleCurvatureAt(double target_s) const
{
  if (path_.empty()) {
    return 0.0;
  }
  if (path_.size() == 1U || target_s <= path_.front().s) {
    return path_.front().curvature;
  }
  if (target_s >= path_.back().s) {
    return path_.back().curvature;
  }
  const auto it = std::lower_bound(
    path_.begin(), path_.end(), target_s,
    [](const PathPoint & point, double s) {return point.s < s;});
  if (it == path_.begin()) {
    return it->curvature;
  }
  const auto prev = std::prev(it);
  const double ds = it->s - prev->s;
  if (ds <= kMinimumSegmentLength) {
    return it->curvature;
  }
  const double ratio = std::clamp((target_s - prev->s) / ds, 0.0, 1.0);
  return prev->curvature + ratio * (it->curvature - prev->curvature);
}

double PrecisionReverseController::normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double PrecisionReverseController::interpolateAngle(double from, double to, double ratio)
{
  return normalizeAngle(from + ratio * normalizeAngle(to - from));
}

}  // namespace agv_high_precision_reverse_controller
