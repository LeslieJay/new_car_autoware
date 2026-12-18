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

#include "agv_high_precision_reverse_controller/high_precision_reverse_node.hpp"

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <tf2/utils.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <optional>
#include <sstream>
#include <string>
#include <utility>

namespace agv_high_precision_reverse_controller
{

namespace
{
constexpr std::uint8_t kRearWarningCaution = 2U;
constexpr std::uint8_t kRearWarningStop = 3U;
constexpr double kProjectMaxSpeedMps = 2.0;
constexpr double kStopCommandFlushMinSec = 0.25;
constexpr double kStopCommandFlushMaxSec = 3.0;

ControllerParameters declareControllerParameters(rclcpp::Node & node)
{
  ControllerParameters p;
  p.wheel_base = node.declare_parameter<double>("vehicle.wheel_base", p.wheel_base);
  p.max_steering_angle =
    node.declare_parameter<double>("lateral.max_steering_angle", p.max_steering_angle);
  p.max_steering_rate =
    node.declare_parameter<double>("lateral.max_steering_rate", p.max_steering_rate);
  p.steering_offset = node.declare_parameter<double>("lateral.steering_offset", p.steering_offset);
  p.lateral_gain = node.declare_parameter<double>("lateral.lateral_gain", p.lateral_gain);
  p.heading_gain = node.declare_parameter<double>("lateral.heading_gain", p.heading_gain);
  p.softening_speed = node.declare_parameter<double>("lateral.softening_speed", p.softening_speed);
  p.steer_preview_time =
    node.declare_parameter<double>("lateral.steer_preview_time", p.steer_preview_time);
  p.curvature_smoothing_window = static_cast<std::size_t>(std::max<std::int64_t>(
      0, node.declare_parameter<std::int64_t>(
        "lateral.curvature_smoothing_window",
        static_cast<std::int64_t>(p.curvature_smoothing_window))));
  p.enable_startup_steer_align = node.declare_parameter<bool>(
    "lateral.enable_startup_steer_align", p.enable_startup_steer_align);
  p.startup_steer_align_tolerance = node.declare_parameter<double>(
    "lateral.startup_steer_align_tolerance", p.startup_steer_align_tolerance);
  p.startup_steer_align_timeout = node.declare_parameter<double>(
    "lateral.startup_steer_align_timeout", p.startup_steer_align_timeout);
  p.max_reverse_speed =
    node.declare_parameter<double>("longitudinal.max_reverse_speed", p.max_reverse_speed);
  p.min_creep_speed =
    node.declare_parameter<double>("longitudinal.min_creep_speed", p.min_creep_speed);
  p.comfortable_deceleration = node.declare_parameter<double>(
    "longitudinal.comfortable_deceleration", p.comfortable_deceleration);
  p.braking_response_time = node.declare_parameter<double>(
    "longitudinal.braking_response_time", p.braking_response_time);
  p.stop_margin = node.declare_parameter<double>("longitudinal.stop_margin", p.stop_margin);
  p.stop_trigger_distance = node.declare_parameter<double>(
    "longitudinal.stop_trigger_distance", p.stop_trigger_distance);
  p.final_approach_distance = node.declare_parameter<double>(
    "longitudinal.final_approach_distance", p.final_approach_distance);
  p.max_acceleration =
    node.declare_parameter<double>("longitudinal.max_acceleration", p.max_acceleration);
  p.max_deceleration =
    node.declare_parameter<double>("longitudinal.max_deceleration", p.max_deceleration);
  p.speed_kp = node.declare_parameter<double>("longitudinal.speed_kp", p.speed_kp);
  p.speed_ki = node.declare_parameter<double>("longitudinal.speed_ki", p.speed_ki);
  p.integral_limit =
    node.declare_parameter<double>("longitudinal.integral_limit", p.integral_limit);
  p.goal_distance_tolerance =
    node.declare_parameter<double>("goal.distance_tolerance", p.goal_distance_tolerance);
  p.goal_yaw_tolerance = node.declare_parameter<double>("goal.yaw_tolerance", p.goal_yaw_tolerance);
  p.stop_speed_tolerance =
    node.declare_parameter<double>("goal.stop_speed_tolerance", p.stop_speed_tolerance);
  p.overshoot_tolerance =
    node.declare_parameter<double>("safety.overshoot_tolerance", p.overshoot_tolerance);
  p.max_lateral_error =
    node.declare_parameter<double>("safety.max_lateral_error", p.max_lateral_error);
  p.max_heading_error =
    node.declare_parameter<double>("safety.max_heading_error", p.max_heading_error);
  const ControllerParameters sanitized = PrecisionReverseController::sanitizeParameters(p);
  if (p.max_reverse_speed > kProjectMaxSpeedMps) {
    RCLCPP_WARN(
      node.get_logger(),
      "longitudinal.max_reverse_speed (%.3f m/s) exceeds project limit %.1f m/s; clamped to %.3f",
      p.max_reverse_speed, kProjectMaxSpeedMps, sanitized.max_reverse_speed);
  }
  if (p.stop_trigger_distance >= p.goal_distance_tolerance) {
    RCLCPP_WARN(
      node.get_logger(),
      "longitudinal.stop_trigger_distance (%.3f m) >= goal.distance_tolerance (%.3f m); "
      "clamped to %.3f m",
      p.stop_trigger_distance, p.goal_distance_tolerance, sanitized.stop_trigger_distance);
  }
  return sanitized;
}
}  // namespace

HighPrecisionReverseNode::HighPrecisionReverseNode(const rclcpp::NodeOptions & options)
: Node("agv_high_precision_reverse_controller", options),
  controller_(declareControllerParameters(*this)),
  last_odometry_receipt_(0, 0, get_clock()->get_clock_type()),
  last_steering_receipt_(0, 0, get_clock()->get_clock_type()),
  last_rear_warning_receipt_(0, 0, get_clock()->get_clock_type()),
  last_observability_publish_(0, 0, get_clock()->get_clock_type()),
  last_control_time_(0, 0, get_clock()->get_clock_type()),
  handoff_retry_after_(0, 0, get_clock()->get_clock_type()),
  handoff_request_sent_at_(0, 0, get_clock()->get_clock_type()),
  stop_flush_started_at_(0, 0, get_clock()->get_clock_type()),
  stuck_since_(0, 0, get_clock()->get_clock_type())
{
  control_rate_ = std::max(1.0, declare_parameter<double>("control_rate", control_rate_));
  trajectory_publish_rate_ = std::max(
    0.1, declare_parameter<double>("trajectory_publish_rate", trajectory_publish_rate_));
  odometry_timeout_ = std::max(
    0.05, declare_parameter<double>("safety.odometry_timeout", odometry_timeout_));
  steering_timeout_ = std::max(
    0.05, declare_parameter<double>("safety.steering_timeout", steering_timeout_));
  rear_warning_timeout_ = std::max(
    0.05, declare_parameter<double>("safety.rear_warning_timeout", rear_warning_timeout_));
  max_stuck_time_ = declare_parameter<double>("safety.max_stuck_time", max_stuck_time_);
  min_stuck_progress_ = std::max(
    0.005, declare_parameter<double>("safety.min_stuck_progress", min_stuck_progress_));
  caution_reverse_speed_ = std::clamp(
    declare_parameter<double>("longitudinal.caution_reverse_speed", caution_reverse_speed_),
    0.0, controller_.parameters().max_reverse_speed);
  use_signed_reverse_velocity_ = declare_parameter<bool>(
    "longitudinal.use_signed_reverse_velocity", use_signed_reverse_velocity_);
  plan_parameters_.turning_radius = std::max(
    0.10, declare_parameter<double>("planning.turning_radius", plan_parameters_.turning_radius));
  plan_parameters_.path_resolution = std::max(
    0.005, declare_parameter<double>("planning.path_resolution", plan_parameters_.path_resolution));
  plan_parameters_.min_path_length = std::max(
    0.02, declare_parameter<double>("planning.min_path_length", plan_parameters_.min_path_length));
  plan_parameters_.max_path_length = std::max(
    plan_parameters_.min_path_length + 0.10,
    declare_parameter<double>("planning.max_path_length", plan_parameters_.max_path_length));
  plan_parameters_.max_detour_ratio = std::max(
    1.05, declare_parameter<double>(
      "planning.max_detour_ratio", plan_parameters_.max_detour_ratio));
  plan_parameters_.max_detour_margin = std::max(
    0.05, declare_parameter<double>(
      "planning.max_detour_margin", plan_parameters_.max_detour_margin));
  plan_parameters_.max_extra_turn_rad = std::max(
    0.10, declare_parameter<double>(
      "planning.max_extra_turn_rad", plan_parameters_.max_extra_turn_rad));
  plan_parameters_.max_total_turn_rad = std::max(
    0.20, declare_parameter<double>(
      "planning.max_total_turn_rad", plan_parameters_.max_total_turn_rad));
  plan_parameters_.max_corridor_deviation = std::max(
    0.20, declare_parameter<double>(
      "planning.max_corridor_deviation", plan_parameters_.max_corridor_deviation));
  required_settled_cycles_ = static_cast<std::size_t>(
    std::max<std::int64_t>(1, declare_parameter<std::int64_t>("goal.required_settled_cycles", 10)));
  handoff_retry_interval_ = std::max(
    0.05, declare_parameter<double>("mode_handoff.retry_interval", handoff_retry_interval_));
  handoff_request_timeout_ = std::max(
    0.10, declare_parameter<double>("mode_handoff.request_timeout", handoff_request_timeout_));
  max_handoff_retries_ = static_cast<std::size_t>(std::max<std::int64_t>(
      1, declare_parameter<std::int64_t>("mode_handoff.max_retries", 40)));
  return_to_autonomous_after_stop_ = declare_parameter<bool>(
    "mode_handoff.return_to_autonomous_after_stop", return_to_autonomous_after_stop_);

  const double planned_max_steer =
    std::atan(controller_.parameters().wheel_base / plan_parameters_.turning_radius);
  if (planned_max_steer > 0.7 * controller_.parameters().max_steering_angle) {
    RCLCPP_WARN(
      get_logger(),
      "Planned max feedforward steering (%.3f rad for R=%.2f m, L=%.3f m) exceeds 70%% of "
      "lateral.max_steering_angle (%.3f rad)",
      planned_max_steer, plan_parameters_.turning_radius, controller_.parameters().wheel_base,
      controller_.parameters().max_steering_angle);
  }

  odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "~/input/odometry", rclcpp::SensorDataQoS(),
    std::bind(&HighPrecisionReverseNode::onOdometry, this, std::placeholders::_1));
  steering_sub_ = create_subscription<autoware_vehicle_msgs::msg::SteeringReport>(
    "~/input/steering_status", rclcpp::SensorDataQoS(),
    std::bind(&HighPrecisionReverseNode::onSteeringStatus, this, std::placeholders::_1));
  operation_mode_sub_ = create_subscription<autoware_adapi_v1_msgs::msg::OperationModeState>(
    "~/input/operation_mode_state", rclcpp::QoS(1).transient_local().reliable(),
    std::bind(&HighPrecisionReverseNode::onOperationModeState, this, std::placeholders::_1));
  rear_warning_sub_ = create_subscription<std_msgs::msg::UInt8>(
    "~/input/rear_warning_level", 1,
    std::bind(&HighPrecisionReverseNode::onRearWarning, this, std::placeholders::_1));
  trajectory_pub_ = create_publisher<autoware_planning_msgs::msg::Trajectory>(
    "~/output/trajectory", rclcpp::QoS(1).transient_local());
  markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/output/path_markers", 1);
  goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
    "~/output/goal", rclcpp::QoS(1).transient_local().reliable());
  control_pub_ = create_publisher<autoware_control_msgs::msg::Control>("~/output/control_cmd", 1);
  gear_pub_ = create_publisher<autoware_vehicle_msgs::msg::GearCommand>("~/output/gear_cmd", 1);
  indicators_pub_ = create_publisher<autoware_vehicle_msgs::msg::TurnIndicatorsCommand>(
    "~/output/turn_indicators_cmd", 1);
  hazards_pub_ = create_publisher<autoware_vehicle_msgs::msg::HazardLightsCommand>(
    "~/output/hazard_lights_cmd", 1);
  debug_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("~/debug/tracking", 1);
  status_pub_ =
    create_publisher<std_msgs::msg::String>("~/debug/status", rclcpp::QoS(1).transient_local());
  state_pub_ =
    create_publisher<std_msgs::msg::UInt8>("~/output/state", rclcpp::QoS(1).transient_local());

  set_goal_service_ = create_service<SetGoalPose>(
    "~/set_goal_pose",
    std::bind(
      &HighPrecisionReverseNode::onSetGoal, this, std::placeholders::_1, std::placeholders::_2));
  replan_service_ = create_service<std_srvs::srv::Trigger>(
    "~/trigger_planning",
    std::bind(
      &HighPrecisionReverseNode::onReplan, this, std::placeholders::_1, std::placeholders::_2));
  cancel_service_ = create_service<std_srvs::srv::Trigger>(
    "~/cancel",
    std::bind(
      &HighPrecisionReverseNode::onCancel, this, std::placeholders::_1, std::placeholders::_2));

  set_pause_client_ =
    create_client<tier4_control_msgs::srv::SetPause>("/control/vehicle_cmd_gate/set_pause");
  clear_route_client_ =
    create_client<autoware_adapi_v1_msgs::srv::ClearRoute>("/api/routing/clear_route");
  change_to_local_client_ =
    create_client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>(
    "/api/operation_mode/change_to_local");
  change_to_autonomous_client_ =
    create_client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>(
    "/api/operation_mode/change_to_autonomous");
  change_to_stop_client_ =
    create_client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>(
    "/api/operation_mode/change_to_stop");
  enable_control_client_ =
    create_client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>(
    "/api/operation_mode/enable_autoware_control");
  engage_client_ =
    create_client<tier4_external_api_msgs::srv::Engage>("/api/autoware/set/engage");

  diagnostic_updater_.setHardwareID("agv_high_precision_reverse_controller");
  diagnostic_updater_.add(
    "reverse_controller_status", this, &HighPrecisionReverseNode::populateDiagnostics);

  const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, control_rate_));
  timer_ = rclcpp::create_timer(
    this, get_clock(),
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&HighPrecisionReverseNode::onTimer, this));
  changeState(State::IDLE, "ready");
  RCLCPP_INFO(
    get_logger(),
    "High precision reverse controller ready (%.0f Hz, %.3f m path resolution, signed_vel=%s)",
    control_rate_, plan_parameters_.path_resolution,
    use_signed_reverse_velocity_ ? "true" : "false");
}

void HighPrecisionReverseNode::onTimer()
{
  processModeHandoff();
  if (state_ == State::IDLE) {
    has_last_control_time_ = false;
    if (handoff_phase_ != HandoffPhase::NONE) {
      publishStop(false);
      publishObservability();
    }
    return;
  }
  if (state_ == State::GOAL_REACHED || state_ == State::ABORTED) {
    has_last_control_time_ = false;
    publishStop(false);
    publishObservability();
    return;
  }
  if (state_ == State::TRACKING && handoff_phase_ != HandoffPhase::REVERSING) {
    has_last_control_time_ = false;
    publishStop(true);
    publishObservability();
    return;
  }
  if (!odometryIsFresh()) {
    enterSafetyHold(HoldCause::ODOMETRY_TIMEOUT, "odometry timeout");
    publishStop(true);
    publishObservability();
    return;
  }
  if (handoff_phase_ == HandoffPhase::REVERSING) {
    const bool rear_warning_is_fresh = rearWarningIsFresh();
    if (!rear_warning_is_fresh || rear_warning_level_ >= kRearWarningStop) {
      enterSafetyHold(
        rear_warning_is_fresh ? HoldCause::REAR_OBSTACLE_STOP : HoldCause::REAR_WARNING_TIMEOUT,
        rear_warning_is_fresh ? "rear obstacle stop warning" : "rear warning timeout");
      publishStop(true);
      publishObservability();
      return;
    }
    if (state_ == State::SAFETY_HOLD) {
      const std::string recovery_reason =
        (hold_cause_ == HoldCause::ODOMETRY_TIMEOUT) ?
        "odometry recovered" :
        "rear safety input recovered";
      hold_cause_ = HoldCause::NONE;
      changeState(State::TRACKING, recovery_reason);
    }
  }

  VehicleState vehicle;
  vehicle.x = odometry_->pose.pose.position.x;
  vehicle.y = odometry_->pose.pose.position.y;
  vehicle.yaw = tf2::getYaw(odometry_->pose.pose.orientation);
  vehicle.speed = odometry_->twist.twist.linear.x;
  if (steeringIsFresh()) {
    vehicle.steering_angle = measured_steering_angle_;
  }
  std::optional<double> speed_limit;
  if (rear_warning_level_ == kRearWarningCaution) {
    speed_limit = caution_reverse_speed_;
  }
  const auto stamp = now();
  const double nominal_dt = 1.0 / std::max(1.0, control_rate_);
  double dt = nominal_dt;
  if (has_last_control_time_) {
    const double elapsed = (stamp - last_control_time_).seconds();
    if (std::isfinite(elapsed) && elapsed > 0.0) {
      dt = elapsed;
    }
  }
  last_control_time_ = stamp;
  has_last_control_time_ = true;

  const auto result = controller_.compute(vehicle, dt, speed_limit);
  if (!result.valid || result.tracking_error) {
    settled_cycles_ = 0U;
    stop_zone_out_of_tolerance_cycles_ = 0U;
    has_last_control_time_ = false;
    has_stuck_anchor_ = false;
    changeState(State::ABORTED, result.reason);
    publishStop(false);
    publishObservability(&result);
    beginReturnToAutonomous();
    return;
  }

  if (result.goal_reached) {
    stop_zone_out_of_tolerance_cycles_ = 0U;
    has_stuck_anchor_ = false;
    ++settled_cycles_;
    publishStop(true);
    if (settled_cycles_ >= required_settled_cycles_) {
      has_last_control_time_ = false;
      changeState(State::GOAL_REACHED, "pose and velocity settled");
      beginReturnToAutonomous();
    }
  } else if (result.stop_zone_out_of_tolerance) {
    settled_cycles_ = 0U;
    has_stuck_anchor_ = false;
    ++stop_zone_out_of_tolerance_cycles_;
    publishStop(true);
    if (stop_zone_out_of_tolerance_cycles_ >= required_settled_cycles_) {
      has_last_control_time_ = false;
      char reason_buf[160];
      std::snprintf(
        reason_buf, sizeof(reason_buf),
        "stopped at goal zone out of tolerance (dist=%.3fm, yaw_err=%.3frad)",
        result.goal_distance, result.goal_yaw_error);
      changeState(State::ABORTED, reason_buf);
      publishStop(false);
      publishObservability(&result);
      beginReturnToAutonomous();
      return;
    }
  } else {
    settled_cycles_ = 0U;
    stop_zone_out_of_tolerance_cycles_ = 0U;
    if (
      max_stuck_time_ > 0.0 && !result.aligning_steering && !result.in_stop_zone &&
      result.target_speed > 0.005)
    {
      if (!has_stuck_anchor_ || (result.projected_s - stuck_ref_s_) >= min_stuck_progress_) {
        stuck_ref_s_ = result.projected_s;
        stuck_since_ = stamp;
        has_stuck_anchor_ = true;
      } else {
        const double stuck_duration = (stamp - stuck_since_).seconds();
        if (stuck_duration >= max_stuck_time_) {
          has_last_control_time_ = false;
          has_stuck_anchor_ = false;
          changeState(State::ABORTED, "reverse progress stalled (stuck timeout)");
          publishStop(false);
          publishObservability(&result);
          beginReturnToAutonomous();
          return;
        }
      }
    } else {
      has_stuck_anchor_ = false;
    }
    publishCommand(result.steering_angle, result.acceleration, result.target_speed, true);
    publishGear(true);
    publishSignals(true, result.target_speed <= 0.001);
  }
  publishObservability(&result);
}

void HighPrecisionReverseNode::onOdometry(nav_msgs::msg::Odometry::ConstSharedPtr message)
{
  odometry_ = std::move(message);
  last_odometry_receipt_ = now();
}

void HighPrecisionReverseNode::onSteeringStatus(
  autoware_vehicle_msgs::msg::SteeringReport::ConstSharedPtr message)
{
  if (std::isfinite(message->steering_tire_angle)) {
    measured_steering_angle_ = static_cast<double>(message->steering_tire_angle);
    last_steering_receipt_ = now();
    has_steering_ = true;
  }
}

void HighPrecisionReverseNode::onOperationModeState(
  autoware_adapi_v1_msgs::msg::OperationModeState::ConstSharedPtr message)
{
  using OperationModeState = autoware_adapi_v1_msgs::msg::OperationModeState;
  if (
    handoff_phase_ != HandoffPhase::REVERSING ||
    (state_ != State::TRACKING && state_ != State::SAFETY_HOLD) ||
    message->is_in_transition)
  {
    return;
  }
  const bool externally_stopped = message->mode == OperationModeState::STOP;
  const bool control_disabled = !message->is_autoware_control_enabled;
  if (externally_stopped || control_disabled) {
    ++handoff_generation_;
    handoff_phase_ = HandoffPhase::NONE;
    external_control_touched_ = false;
    has_handoff_retry_after_ = false;
    has_handoff_request_in_flight_ = false;
    has_last_control_time_ = false;
    has_stuck_anchor_ = false;
    settled_cycles_ = 0U;
    stop_zone_out_of_tolerance_cycles_ = 0U;
    hold_cause_ = HoldCause::NONE;
    controller_.clearPath();
    trajectory_.points.clear();
    const std::string reason = externally_stopped ?
      "external operation mode changed to STOP" :
      "autoware control disabled (manual takeover)";
    changeState(State::ABORTED, reason);
    publishStop(false);
    RCLCPP_WARN(get_logger(), "Reverse aborted: %s", reason.c_str());
  }
}

void HighPrecisionReverseNode::onRearWarning(std_msgs::msg::UInt8::ConstSharedPtr message)
{
  rear_warning_level_ = message->data;
  last_rear_warning_receipt_ = now();
  has_rear_warning_ = true;
}

void HighPrecisionReverseNode::onSetGoal(
  const std::shared_ptr<SetGoalPose::Request> request,
  std::shared_ptr<SetGoalPose::Response> response)
{
  goal_ = request->goal_pose;
  goal_.header.stamp = now();
  if (goal_.header.frame_id.empty()) {
    goal_.header.frame_id = "map";
  }
  has_goal_ = true;
  goal_pub_->publish(goal_);
  std::string reason;
  response->success = plan(reason);
  response->message = reason;
  response->path_points_num = static_cast<std::uint32_t>(controller_.path().size());
  if (!response->success) {
    changeState(State::ABORTED, reason);
    publishStop(false);
    beginReturnToAutonomous();
  } else {
    beginHandoffToReverse();
  }
}

void HighPrecisionReverseNode::processModeHandoff()
{
  if (const auto retry_phase = retryPhaseForWaitPhase(handoff_phase_)) {
    if (has_handoff_request_in_flight_) {
      const double elapsed = (now() - handoff_request_sent_at_).seconds();
      if (elapsed >= handoff_request_timeout_) {
        const std::string timed_out_phase = handoffPhaseName(handoff_phase_);
        ++handoff_generation_;
        has_handoff_request_in_flight_ = false;
        retryModeHandoff(*retry_phase, timed_out_phase + " service response timeout");
      }
    }
    return;
  }
  if (has_handoff_retry_after_) {
    const double remaining = (handoff_retry_after_ - now()).seconds();
    if (remaining > 0.0) {
      return;
    }
    has_handoff_retry_after_ = false;
  }
  const std::uint64_t generation = handoff_generation_;
  switch (handoff_phase_) {
    case HandoffPhase::PAUSE_FOR_REVERSE: {
        if (!set_pause_client_->service_is_ready()) {
          retryModeHandoff(
            HandoffPhase::PAUSE_FOR_REVERSE,
            "vehicle_cmd_gate set_pause service not ready");
          return;
        }
        auto request = std::make_shared<tier4_control_msgs::srv::SetPause::Request>();
        request->pause = true;
        external_control_touched_ = true;
        handoff_phase_ = HandoffPhase::WAIT_PAUSE_FOR_REVERSE;
        markHandoffRequestSent();
        set_pause_client_->async_send_request(
          request,
          [this, generation](
            rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedFuture future) {
            onPauseForReverseResponse(generation, future);
          });
        break;
      }
    case HandoffPhase::CLEAR_FORWARD_ROUTE: {
        if (!clear_route_client_->service_is_ready()) {
          retryModeHandoff(
            HandoffPhase::CLEAR_FORWARD_ROUTE,
            "routing clear_route service not ready");
          return;
        }
        handoff_phase_ = HandoffPhase::WAIT_CLEAR_FORWARD_ROUTE;
        markHandoffRequestSent();
        clear_route_client_->async_send_request(
          std::make_shared<autoware_adapi_v1_msgs::srv::ClearRoute::Request>(),
          [this, generation](
            rclcpp::Client<autoware_adapi_v1_msgs::srv::ClearRoute>::SharedFuture future) {
            onClearForwardRouteResponse(
              generation, HandoffPhase::WAIT_CLEAR_FORWARD_ROUTE, future);
          });
        break;
      }
    case HandoffPhase::CHANGE_TO_LOCAL: {
        if (!change_to_local_client_->service_is_ready()) {
          retryModeHandoff(
            HandoffPhase::CHANGE_TO_LOCAL,
            "operation_mode change_to_local service not ready");
          return;
        }
        handoff_phase_ = HandoffPhase::WAIT_CHANGE_TO_LOCAL;
        markHandoffRequestSent();
        change_to_local_client_->async_send_request(
          std::make_shared<autoware_adapi_v1_msgs::srv::ChangeOperationMode::Request>(),
          [this, generation](
            rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedFuture future) {
            onChangeToLocalResponse(generation, future);
          });
        break;
      }
    case HandoffPhase::ENABLE_CONTROL: {
        if (!enable_control_client_->service_is_ready()) {
          retryModeHandoff(
            HandoffPhase::ENABLE_CONTROL,
            "operation_mode enable_autoware_control service not ready");
          return;
        }
        handoff_phase_ = HandoffPhase::WAIT_ENABLE_CONTROL;
        markHandoffRequestSent();
        enable_control_client_->async_send_request(
          std::make_shared<autoware_adapi_v1_msgs::srv::ChangeOperationMode::Request>(),
          [this, generation](
            rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedFuture future) {
            onEnableControlResponse(generation, future);
          });
        break;
      }
    case HandoffPhase::ENGAGE: {
        if (!engage_client_->service_is_ready()) {
          retryModeHandoff(HandoffPhase::ENGAGE, "engage service not ready");
          return;
        }
        auto request = std::make_shared<tier4_external_api_msgs::srv::Engage::Request>();
        request->engage = true;
        handoff_phase_ = HandoffPhase::WAIT_ENGAGE;
        markHandoffRequestSent();
        engage_client_->async_send_request(
          request,
          [this, generation](
            rclcpp::Client<tier4_external_api_msgs::srv::Engage>::SharedFuture future) {
            onEngageResponse(generation, future);
          });
        break;
      }
    case HandoffPhase::UNPAUSE_REVERSE: {
        if (!set_pause_client_->service_is_ready()) {
          retryModeHandoff(
            HandoffPhase::UNPAUSE_REVERSE,
            "vehicle_cmd_gate set_pause service not ready");
          return;
        }
        auto request = std::make_shared<tier4_control_msgs::srv::SetPause::Request>();
        request->pause = false;
        handoff_phase_ = HandoffPhase::WAIT_UNPAUSE_REVERSE;
        markHandoffRequestSent();
        set_pause_client_->async_send_request(
          request,
          [this, generation](
            rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedFuture future) {
            onUnpauseReverseResponse(generation, future);
          });
        break;
      }
    case HandoffPhase::PAUSE_FOR_AUTO: {
        if (!set_pause_client_->service_is_ready()) {
          retryModeHandoff(
            HandoffPhase::PAUSE_FOR_AUTO,
            "vehicle_cmd_gate set_pause service not ready");
          return;
        }
        auto request = std::make_shared<tier4_control_msgs::srv::SetPause::Request>();
        request->pause = true;
        handoff_phase_ = HandoffPhase::WAIT_PAUSE_FOR_AUTO;
        markHandoffRequestSent();
        set_pause_client_->async_send_request(
          request,
          [this, generation](
            rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedFuture future) {
            onPauseForAutoResponse(generation, future);
          });
        break;
      }
    case HandoffPhase::WAIT_VEHICLE_STOP_BEFORE_AUTO: {
        const double elapsed = (now() - stop_flush_started_at_).seconds();
        const bool vehicle_stopped = !odometryIsFresh() ||
          std::abs(odometry_->twist.twist.linear.x) <=
          controller_.parameters().stop_speed_tolerance;
        if ((elapsed >= kStopCommandFlushMinSec && vehicle_stopped) ||
          elapsed >= kStopCommandFlushMaxSec)
        {
          handoff_phase_ = HandoffPhase::CLEAR_FORWARD_ROUTE_BEFORE_AUTO;
        }
        break;
      }
    case HandoffPhase::CLEAR_FORWARD_ROUTE_BEFORE_AUTO: {
        if (!clear_route_client_->service_is_ready()) {
          retryModeHandoff(
            HandoffPhase::CLEAR_FORWARD_ROUTE_BEFORE_AUTO,
            "routing clear_route service not ready");
          return;
        }
        handoff_phase_ = HandoffPhase::WAIT_CLEAR_FORWARD_ROUTE_BEFORE_AUTO;
        markHandoffRequestSent();
        clear_route_client_->async_send_request(
          std::make_shared<autoware_adapi_v1_msgs::srv::ClearRoute::Request>(),
          [this, generation](
            rclcpp::Client<autoware_adapi_v1_msgs::srv::ClearRoute>::SharedFuture future) {
            onClearForwardRouteResponse(
              generation, HandoffPhase::WAIT_CLEAR_FORWARD_ROUTE_BEFORE_AUTO, future);
          });
        break;
      }
    case HandoffPhase::CHANGE_TO_AUTONOMOUS: {
        if (!change_to_autonomous_client_->service_is_ready()) {
          retryModeHandoff(
            HandoffPhase::CHANGE_TO_AUTONOMOUS,
            "operation_mode change_to_autonomous service not ready");
          return;
        }
        handoff_phase_ = HandoffPhase::WAIT_CHANGE_TO_AUTONOMOUS;
        markHandoffRequestSent();
        change_to_autonomous_client_->async_send_request(
          std::make_shared<autoware_adapi_v1_msgs::srv::ChangeOperationMode::Request>(),
          [this, generation](
            rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedFuture future) {
            onChangeToAutonomousResponse(generation, future);
          });
        break;
      }
    case HandoffPhase::CHANGE_TO_STOP_AFTER_REVERSE: {
        if (!change_to_stop_client_->service_is_ready()) {
          retryModeHandoff(
            HandoffPhase::CHANGE_TO_STOP_AFTER_REVERSE,
            "operation_mode change_to_stop service not ready");
          return;
        }
        handoff_phase_ = HandoffPhase::WAIT_CHANGE_TO_STOP_AFTER_REVERSE;
        markHandoffRequestSent();
        change_to_stop_client_->async_send_request(
          std::make_shared<autoware_adapi_v1_msgs::srv::ChangeOperationMode::Request>(),
          [this, generation](
            rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedFuture future) {
            onChangeToStopAfterReverseResponse(generation, future);
          });
        break;
      }
    case HandoffPhase::UNPAUSE_AUTO: {
        if (!set_pause_client_->service_is_ready()) {
          retryModeHandoff(
            HandoffPhase::UNPAUSE_AUTO,
            "vehicle_cmd_gate set_pause service not ready");
          return;
        }
        auto request = std::make_shared<tier4_control_msgs::srv::SetPause::Request>();
        request->pause = false;
        handoff_phase_ = HandoffPhase::WAIT_UNPAUSE_AUTO;
        markHandoffRequestSent();
        set_pause_client_->async_send_request(
          request,
          [this, generation](
            rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedFuture future) {
            onUnpauseAutoResponse(generation, future);
          });
        break;
      }
    default:
      break;
  }
}

void HighPrecisionReverseNode::markHandoffRequestSent()
{
  handoff_request_sent_at_ = now();
  has_handoff_request_in_flight_ = true;
}

std::optional<HighPrecisionReverseNode::HandoffPhase>
HighPrecisionReverseNode::retryPhaseForWaitPhase(HandoffPhase wait_phase)
{
  switch (wait_phase) {
    case HandoffPhase::WAIT_PAUSE_FOR_REVERSE:
      return HandoffPhase::PAUSE_FOR_REVERSE;
    case HandoffPhase::WAIT_CLEAR_FORWARD_ROUTE:
      return HandoffPhase::CLEAR_FORWARD_ROUTE;
    case HandoffPhase::WAIT_CHANGE_TO_LOCAL:
      return HandoffPhase::CHANGE_TO_LOCAL;
    case HandoffPhase::WAIT_ENABLE_CONTROL:
      return HandoffPhase::ENABLE_CONTROL;
    case HandoffPhase::WAIT_ENGAGE:
      return HandoffPhase::ENGAGE;
    case HandoffPhase::WAIT_UNPAUSE_REVERSE:
      return HandoffPhase::UNPAUSE_REVERSE;
    case HandoffPhase::WAIT_PAUSE_FOR_AUTO:
      return HandoffPhase::PAUSE_FOR_AUTO;
    case HandoffPhase::WAIT_CLEAR_FORWARD_ROUTE_BEFORE_AUTO:
      return HandoffPhase::CLEAR_FORWARD_ROUTE_BEFORE_AUTO;
    case HandoffPhase::WAIT_CHANGE_TO_AUTONOMOUS:
      return HandoffPhase::CHANGE_TO_AUTONOMOUS;
    case HandoffPhase::WAIT_CHANGE_TO_STOP_AFTER_REVERSE:
      return HandoffPhase::CHANGE_TO_STOP_AFTER_REVERSE;
    case HandoffPhase::WAIT_UNPAUSE_AUTO:
      return HandoffPhase::UNPAUSE_AUTO;
    default:
      return std::nullopt;
  }
}

void HighPrecisionReverseNode::beginHandoffToReverse()
{
  ++handoff_generation_;
  handoff_retry_count_ = 0U;
  has_handoff_retry_after_ = false;
  has_handoff_request_in_flight_ = false;
  if (handoff_phase_ == HandoffPhase::REVERSING) {
    return;
  }
  handoff_phase_ = HandoffPhase::PAUSE_FOR_REVERSE;
}

bool HighPrecisionReverseNode::isReturningToAutonomous() const
{
  return handoff_phase_ == HandoffPhase::PAUSE_FOR_AUTO ||
         handoff_phase_ == HandoffPhase::WAIT_PAUSE_FOR_AUTO ||
         handoff_phase_ == HandoffPhase::WAIT_VEHICLE_STOP_BEFORE_AUTO ||
         handoff_phase_ == HandoffPhase::CLEAR_FORWARD_ROUTE_BEFORE_AUTO ||
         handoff_phase_ == HandoffPhase::WAIT_CLEAR_FORWARD_ROUTE_BEFORE_AUTO ||
         handoff_phase_ == HandoffPhase::CHANGE_TO_AUTONOMOUS ||
         handoff_phase_ == HandoffPhase::WAIT_CHANGE_TO_AUTONOMOUS ||
         handoff_phase_ == HandoffPhase::CHANGE_TO_STOP_AFTER_REVERSE ||
         handoff_phase_ == HandoffPhase::WAIT_CHANGE_TO_STOP_AFTER_REVERSE ||
         handoff_phase_ == HandoffPhase::UNPAUSE_AUTO ||
         handoff_phase_ == HandoffPhase::WAIT_UNPAUSE_AUTO;
}

bool HighPrecisionReverseNode::isCurrentHandoffCallback(
  std::uint64_t generation, HandoffPhase expected_phase) const
{
  if (generation != handoff_generation_ || handoff_phase_ != expected_phase) {
    RCLCPP_DEBUG(
      get_logger(),
      "Ignoring stale mode handoff callback (gen=%lu vs %lu, phase=%s vs %s)",
      static_cast<unsigned long>(generation), static_cast<unsigned long>(handoff_generation_),
      handoffPhaseName(expected_phase), handoffPhaseName(handoff_phase_));
    return false;
  }
  return true;
}

void HighPrecisionReverseNode::enterSafetyHold(HoldCause cause, const std::string & reason)
{
  hold_cause_ = cause;
  settled_cycles_ = 0U;
  stop_zone_out_of_tolerance_cycles_ = 0U;
  has_last_control_time_ = false;
  has_stuck_anchor_ = false;
  controller_.resetLongitudinalControl();
  if (state_ != State::SAFETY_HOLD || state_reason_ != reason) {
    changeState(State::SAFETY_HOLD, reason);
  }
}

void HighPrecisionReverseNode::beginReturnToAutonomous()
{
  if (isReturningToAutonomous()) {
    return;
  }
  if (handoff_phase_ == HandoffPhase::REVERSING || external_control_touched_) {
    ++handoff_generation_;
    handoff_retry_count_ = 0U;
    has_handoff_retry_after_ = false;
    has_handoff_request_in_flight_ = false;
    handoff_phase_ = HandoffPhase::PAUSE_FOR_AUTO;
  } else {
    ++handoff_generation_;
    handoff_retry_count_ = 0U;
    has_handoff_retry_after_ = false;
    has_handoff_request_in_flight_ = false;
    handoff_phase_ = HandoffPhase::NONE;
  }
}

void HighPrecisionReverseNode::retryModeHandoff(
  HandoffPhase phase, const std::string & reason)
{
  has_handoff_request_in_flight_ = false;
  ++handoff_retry_count_;
  if (handoff_retry_count_ >= max_handoff_retries_) {
    failModeHandoff(reason + " (retry limit reached)");
    return;
  }
  handoff_retry_after_ = now() + rclcpp::Duration::from_seconds(handoff_retry_interval_);
  has_handoff_retry_after_ = true;
  handoff_phase_ = phase;
  RCLCPP_WARN(
    get_logger(), "%s; retry %zu/%zu", reason.c_str(), handoff_retry_count_,
    max_handoff_retries_);
}

void HighPrecisionReverseNode::failModeHandoff(const std::string & reason)
{
  ++handoff_generation_;
  handoff_phase_ = HandoffPhase::NONE;
  external_control_touched_ = false;
  has_handoff_retry_after_ = false;
  has_handoff_request_in_flight_ = false;
  has_last_control_time_ = false;
  settled_cycles_ = 0U;
  stop_zone_out_of_tolerance_cycles_ = 0U;
  if (state_ != State::GOAL_REACHED) {
    changeState(State::ABORTED, reason);
  }
  publishStop(false);
  RCLCPP_ERROR(get_logger(), "Automatic mode handoff failed: %s", reason.c_str());
}

void HighPrecisionReverseNode::onPauseForReverseResponse(
  std::uint64_t generation,
  rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedFuture future)
{
  if (!isCurrentHandoffCallback(generation, HandoffPhase::WAIT_PAUSE_FOR_REVERSE)) {
    return;
  }
  has_handoff_request_in_flight_ = false;
  const auto response = future.get();
  if (!response->status.success) {
    failModeHandoff("failed to pause command gate: " + response->status.message);
    return;
  }
  handoff_retry_count_ = 0U;
  handoff_phase_ = HandoffPhase::CLEAR_FORWARD_ROUTE;
}

void HighPrecisionReverseNode::onClearForwardRouteResponse(
  std::uint64_t generation,
  HandoffPhase expected_phase,
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ClearRoute>::SharedFuture future)
{
  if (!isCurrentHandoffCallback(generation, expected_phase)) {
    return;
  }
  has_handoff_request_in_flight_ = false;
  const auto response = future.get();
  if (
    !response->status.success &&
    response->status.code != autoware_adapi_v1_msgs::msg::ResponseStatus::NO_EFFECT)
  {
    const std::string reason =
      "failed to clear previous forward route: " + response->status.message;
    if (expected_phase == HandoffPhase::WAIT_CLEAR_FORWARD_ROUTE_BEFORE_AUTO) {
      retryModeHandoff(HandoffPhase::CLEAR_FORWARD_ROUTE_BEFORE_AUTO, reason);
    } else {
      failModeHandoff(reason);
    }
    return;
  }
  handoff_retry_count_ = 0U;
  if (expected_phase == HandoffPhase::WAIT_CLEAR_FORWARD_ROUTE_BEFORE_AUTO) {
    RCLCPP_INFO(
      get_logger(),
      "Forward route cleared; committing STOP before AUTONOMOUS so LOCAL cannot revert");
    handoff_phase_ = HandoffPhase::CHANGE_TO_STOP_AFTER_REVERSE;
  } else {
    handoff_phase_ = HandoffPhase::CHANGE_TO_LOCAL;
  }
}

void HighPrecisionReverseNode::onChangeToLocalResponse(
  std::uint64_t generation,
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedFuture future)
{
  if (!isCurrentHandoffCallback(generation, HandoffPhase::WAIT_CHANGE_TO_LOCAL)) {
    return;
  }
  has_handoff_request_in_flight_ = false;
  const auto response = future.get();
  if (!response->status.success) {
    retryModeHandoff(
      HandoffPhase::CHANGE_TO_LOCAL,
      "failed to change to LOCAL: " + response->status.message);
    return;
  }
  handoff_retry_count_ = 0U;
  handoff_phase_ = HandoffPhase::ENABLE_CONTROL;
}

void HighPrecisionReverseNode::onEnableControlResponse(
  std::uint64_t generation,
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedFuture future)
{
  if (!isCurrentHandoffCallback(generation, HandoffPhase::WAIT_ENABLE_CONTROL)) {
    return;
  }
  has_handoff_request_in_flight_ = false;
  const auto response = future.get();
  if (!response->status.success) {
    retryModeHandoff(
      HandoffPhase::ENABLE_CONTROL,
      "failed to enable Autoware control: " + response->status.message);
    return;
  }
  handoff_retry_count_ = 0U;
  handoff_phase_ = HandoffPhase::ENGAGE;
}

void HighPrecisionReverseNode::onEngageResponse(
  std::uint64_t generation,
  rclcpp::Client<tier4_external_api_msgs::srv::Engage>::SharedFuture future)
{
  if (!isCurrentHandoffCallback(generation, HandoffPhase::WAIT_ENGAGE)) {
    return;
  }
  has_handoff_request_in_flight_ = false;
  const auto response = future.get();
  if (
    response->status.code != tier4_external_api_msgs::msg::ResponseStatus::SUCCESS &&
    response->status.code != tier4_external_api_msgs::msg::ResponseStatus::IGNORED)
  {
    failModeHandoff("failed to engage: " + response->status.message);
    return;
  }
  handoff_retry_count_ = 0U;
  handoff_phase_ = HandoffPhase::UNPAUSE_REVERSE;
}

void HighPrecisionReverseNode::onUnpauseReverseResponse(
  std::uint64_t generation,
  rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedFuture future)
{
  if (!isCurrentHandoffCallback(generation, HandoffPhase::WAIT_UNPAUSE_REVERSE)) {
    return;
  }
  has_handoff_request_in_flight_ = false;
  const auto response = future.get();
  if (!response->status.success) {
    failModeHandoff("failed to unpause reverse control: " + response->status.message);
    return;
  }
  handoff_retry_count_ = 0U;
  handoff_phase_ = HandoffPhase::REVERSING;
  RCLCPP_INFO(get_logger(), "Automatic reverse control handoff completed");
}

void HighPrecisionReverseNode::onPauseForAutoResponse(
  std::uint64_t generation,
  rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedFuture future)
{
  if (!isCurrentHandoffCallback(generation, HandoffPhase::WAIT_PAUSE_FOR_AUTO)) {
    return;
  }
  has_handoff_request_in_flight_ = false;
  const auto response = future.get();
  if (!response->status.success) {
    failModeHandoff("failed to pause before AUTO handoff: " + response->status.message);
    return;
  }
  handoff_retry_count_ = 0U;
  stop_flush_started_at_ = now();
  handoff_phase_ = HandoffPhase::WAIT_VEHICLE_STOP_BEFORE_AUTO;
}

void HighPrecisionReverseNode::onChangeToAutonomousResponse(
  std::uint64_t generation,
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedFuture future)
{
  if (!isCurrentHandoffCallback(generation, HandoffPhase::WAIT_CHANGE_TO_AUTONOMOUS)) {
    return;
  }
  has_handoff_request_in_flight_ = false;
  using ChangeOperationMode = autoware_adapi_v1_msgs::srv::ChangeOperationMode;
  const auto response = future.get();
  if (!response->status.success) {
    if (
      response->status.code == ChangeOperationMode::Response::ERROR_NOT_AVAILABLE ||
      response->status.code == autoware_adapi_v1_msgs::msg::ResponseStatus::NO_EFFECT)
    {
      RCLCPP_INFO(
        get_logger(),
        "AUTONOMOUS not immediately active (%s); remaining in committed STOP and unpausing gate",
        response->status.message.c_str());
      handoff_retry_count_ = 0U;
      handoff_phase_ = HandoffPhase::UNPAUSE_AUTO;
      return;
    }
    retryModeHandoff(
      HandoffPhase::CHANGE_TO_AUTONOMOUS,
      "failed to return to AUTONOMOUS: " + response->status.message);
    return;
  }
  handoff_retry_count_ = 0U;
  handoff_phase_ = HandoffPhase::UNPAUSE_AUTO;
}

void HighPrecisionReverseNode::onChangeToStopAfterReverseResponse(
  std::uint64_t generation,
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedFuture future)
{
  if (!isCurrentHandoffCallback(generation, HandoffPhase::WAIT_CHANGE_TO_STOP_AFTER_REVERSE)) {
    return;
  }
  has_handoff_request_in_flight_ = false;
  const auto response = future.get();
  if (
    !response->status.success &&
    response->status.code != autoware_adapi_v1_msgs::msg::ResponseStatus::NO_EFFECT)
  {
    retryModeHandoff(
      HandoffPhase::CHANGE_TO_STOP_AFTER_REVERSE,
      "failed to change to STOP after reverse: " + response->status.message);
    return;
  }
  handoff_retry_count_ = 0U;
  if (return_to_autonomous_after_stop_ && state_ == State::GOAL_REACHED) {
    handoff_phase_ = HandoffPhase::CHANGE_TO_AUTONOMOUS;
  } else {
    handoff_phase_ = HandoffPhase::UNPAUSE_AUTO;
  }
}

void HighPrecisionReverseNode::onUnpauseAutoResponse(
  std::uint64_t generation,
  rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedFuture future)
{
  if (!isCurrentHandoffCallback(generation, HandoffPhase::WAIT_UNPAUSE_AUTO)) {
    return;
  }
  has_handoff_request_in_flight_ = false;
  const auto response = future.get();
  if (!response->status.success) {
    failModeHandoff("failed to unpause AUTONOMOUS control: " + response->status.message);
    return;
  }
  handoff_retry_count_ = 0U;
  external_control_touched_ = false;
  handoff_phase_ = HandoffPhase::NONE;
  has_goal_ = false;
  controller_.clearPath();
  trajectory_.points.clear();
  RCLCPP_INFO(
    get_logger(),
    "Released LOCAL reverse control (gate unpaused); ready for the next forward goal");
}

void HighPrecisionReverseNode::onReplan(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  std::string reason;
  response->success = plan(reason);
  response->message = reason;
  if (!response->success) {
    changeState(State::ABORTED, reason);
    publishStop(false);
    beginReturnToAutonomous();
  } else {
    beginHandoffToReverse();
  }
}

void HighPrecisionReverseNode::onCancel(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  has_goal_ = false;
  settled_cycles_ = 0U;
  stop_zone_out_of_tolerance_cycles_ = 0U;
  has_last_control_time_ = false;
  has_stuck_anchor_ = false;
  hold_cause_ = HoldCause::NONE;
  controller_.clearPath();
  trajectory_.points.clear();
  changeState(State::IDLE, "cancelled");
  publishStop(false);
  beginReturnToAutonomous();
  response->success = true;
  response->message = "reverse operation cancelled";
}

bool HighPrecisionReverseNode::plan(std::string & reason)
{
  // Never continue an old trajectory while validating or planning a new request.
  controller_.clearPath();
  trajectory_.points.clear();
  if (!has_goal_) {
    reason = "no goal pose";
    return false;
  }
  if (!odometryIsFresh()) {
    reason = "fresh odometry is required";
    return false;
  }
  if (
    !goal_.header.frame_id.empty() && !odometry_->header.frame_id.empty() &&
    goal_.header.frame_id != odometry_->header.frame_id)
  {
    reason = "goal and odometry frame_id must match";
    return false;
  }

  std::string plan_error;
  auto path = generateReversePath(plan_error);
  if (path.empty()) {
    reason = plan_error.empty() ? "no bounded-curvature reverse-only path" : plan_error;
    plan_summary_ = "failed: " + reason;
    return false;
  }
  if (!controller_.setPath(std::move(path), &reason)) {
    plan_summary_ = "failed: " + reason;
    return false;
  }

  const double start_x = odometry_->pose.pose.position.x;
  const double start_y = odometry_->pose.pose.position.y;
  const double start_yaw = tf2::getYaw(odometry_->pose.pose.orientation);
  const double goal_x = goal_.pose.position.x;
  const double goal_y = goal_.pose.position.y;
  const double goal_yaw = tf2::getYaw(goal_.pose.orientation);
  const double dx = goal_x - start_x;
  const double dy = goal_y - start_y;
  const double c = std::cos(start_yaw);
  const double s = std::sin(start_yaw);
  const double dx_body = c * dx + s * dy;
  const double dy_body = -s * dx + c * dy;
  const double dyaw = normalizeAngle(goal_yaw - start_yaw);
  double max_kappa = 0.0;
  for (const auto & pt : controller_.path()) {
    max_kappa = std::max(max_kappa, std::abs(pt.curvature));
  }
  char summary_buf[256];
  std::snprintf(
    summary_buf, sizeof(summary_buf),
    "pts=%zu len=%.3fm max_kappa=%.3f/m rel_goal=(dx=%.3f, dy=%.3f, dyaw=%.3frad/%.1fdeg)",
    controller_.path().size(), controller_.path().back().s, max_kappa,
    dx_body, dy_body, dyaw, dyaw * 180.0 / M_PI);
  plan_summary_ = summary_buf;
  RCLCPP_INFO(get_logger(), "Planned reverse path: %s", plan_summary_.c_str());

  trajectory_ = makeTrajectory();
  trajectory_pub_->publish(trajectory_);
  settled_cycles_ = 0U;
  stop_zone_out_of_tolerance_cycles_ = 0U;
  has_last_control_time_ = false;
  has_stuck_anchor_ = false;
  hold_cause_ = HoldCause::NONE;
  changeState(State::TRACKING, "new path accepted");
  publishObservability();
  reason = "reverse-only path planned; tracking started";
  return true;
}

std::vector<PathPoint> HighPrecisionReverseNode::generateReversePath(std::string & reason) const
{
  const PathPoint start{
    odometry_->pose.pose.position.x, odometry_->pose.pose.position.y,
    tf2::getYaw(odometry_->pose.pose.orientation), 0.0, 0.0};
  const PathPoint goal{
    goal_.pose.position.x, goal_.pose.position.y,
    tf2::getYaw(goal_.pose.orientation), 0.0, 0.0};
  return PrecisionReverseController::planReverseDubinsPath(start, goal, plan_parameters_, &reason);
}

autoware_planning_msgs::msg::Trajectory HighPrecisionReverseNode::makeTrajectory() const
{
  autoware_planning_msgs::msg::Trajectory message;
  message.header.stamp = now();
  message.header.frame_id = goal_.header.frame_id;
  for (const auto & point : controller_.path()) {
    autoware_planning_msgs::msg::TrajectoryPoint output;
    output.pose.position.x = point.x;
    output.pose.position.y = point.y;
    tf2::Quaternion quaternion;
    quaternion.setRPY(0.0, 0.0, point.yaw);
    output.pose.orientation = tf2::toMsg(quaternion);
    const double remaining = controller_.path().back().s - point.s;
    const auto & parameters = controller_.parameters();
    output.longitudinal_velocity_mps = static_cast<float>(-std::min(
        parameters.max_reverse_speed,
        std::sqrt(std::max(0.0, 2.0 * parameters.comfortable_deceleration * remaining))));
    output.front_wheel_angle_rad =
      static_cast<float>(std::atan(parameters.wheel_base * point.curvature));
    message.points.push_back(output);
  }
  if (!message.points.empty()) {
    message.points.back().longitudinal_velocity_mps = 0.0F;
  }
  return message;
}

void HighPrecisionReverseNode::publishObservability(const TrackingResult * result)
{
  const auto stamp = now();
  const double elapsed = (stamp - last_observability_publish_).seconds();
  if (elapsed >= 0.0 && elapsed < 1.0 / std::max(0.1, trajectory_publish_rate_)) {
    return;
  }
  last_observability_publish_ = stamp;
  if (!trajectory_.points.empty()) {
    trajectory_.header.stamp = stamp;
    trajectory_pub_->publish(trajectory_);
  }

  visualization_msgs::msg::MarkerArray array;
  visualization_msgs::msg::Marker line;
  line.header.stamp = stamp;
  line.header.frame_id = goal_.header.frame_id.empty() ? "map" : goal_.header.frame_id;
  line.ns = "high_precision_reverse_path";
  line.id = 0;
  line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  if (controller_.path().empty()) {
    line.action = visualization_msgs::msg::Marker::DELETE;
  } else {
    line.action = visualization_msgs::msg::Marker::ADD;
    line.scale.x = 0.035;
    line.color.r = 0.1F;
    line.color.g = 0.8F;
    line.color.b = 1.0F;
    line.color.a = 1.0F;
    for (const auto & point : controller_.path()) {
      geometry_msgs::msg::Point p;
      p.x = point.x;
      p.y = point.y;
      p.z = 0.08;
      line.points.push_back(p);
    }
  }
  array.markers.push_back(line);
  markers_pub_->publish(array);

  if (result) {
    std_msgs::msg::Float64MultiArray debug;
    // [progress_s, remaining_s, lateral_error, heading_error, goal_distance,
    //  goal_yaw_error, steering_command, target_speed]
    debug.data = {result->projected_s, result->remaining_s, result->lateral_error,
      result->heading_error, result->goal_distance, result->goal_yaw_error,
      result->steering_angle, result->target_speed};
    debug_pub_->publish(debug);
  }
  publishStatus(result);
}

void HighPrecisionReverseNode::publishStatus(const TrackingResult * result)
{
  const auto stamp = now();
  std::ostringstream oss;
  oss.setf(std::ios::fixed);
  oss.precision(3);

  oss << "state=" << stateName(state_) << "(" << static_cast<unsigned>(state_) << ")"
      << " reason=\"" << state_reason_ << "\""
      << " handoff=" << handoffPhaseName(handoff_phase_)
      << "(retry=" << handoff_retry_count_ << "/" << max_handoff_retries_ << ")";

  if (!odometry_) {
    oss << " | odom[~/input/odometry]=NO_MSG";
  } else {
    const double odom_age = (stamp - last_odometry_receipt_).seconds();
    oss << " | odom[~/input/odometry]=" << (odom_age <= odometry_timeout_ ? "FRESH" : "TIMEOUT")
        << "(age=" << odom_age << "s/" << odometry_timeout_ << "s"
        << ", v=" << odometry_->twist.twist.linear.x << "m/s"
        << ", yaw=" << tf2::getYaw(odometry_->pose.pose.orientation) << "rad)";
  }

  if (!has_rear_warning_) {
    oss << " | rear[~/input/rear_warning_level]=NO_MSG";
  } else {
    const double rear_age = (stamp - last_rear_warning_receipt_).seconds();
    oss << " | rear[~/input/rear_warning_level]="
        << (rear_age <= rear_warning_timeout_ ? "FRESH" : "TIMEOUT")
        << "(age=" << rear_age << "s/" << rear_warning_timeout_ << "s"
        << ", level=" << static_cast<unsigned>(rear_warning_level_) << ")";
  }

  oss << " | plan=[" << plan_summary_ << "]";

  if (result && result->valid) {
    const auto & p = controller_.parameters();
    oss << " | track[s=" << result->projected_s << "/"
        << (result->projected_s + result->remaining_s) << "m"
        << ", lat_err=" << result->lateral_error << "/" << p.max_lateral_error << "m"
        << ", hdg_err=" << result->heading_error << "/" << p.max_heading_error << "rad"
        << ", goal_dist=" << result->goal_distance << "m"
        << ", steer=" << result->steering_angle << "rad"
        << ", target_v=" << result->target_speed << "m/s]";
  }

  std_msgs::msg::String msg;
  msg.data = oss.str();
  status_pub_->publish(msg);
}

const char * HighPrecisionReverseNode::stateName(State state)
{
  switch (state) {
    case State::IDLE: return "IDLE";
    case State::TRACKING: return "TRACKING";
    case State::SAFETY_HOLD: return "SAFETY_HOLD";
    case State::GOAL_REACHED: return "GOAL_REACHED";
    case State::ABORTED: return "ABORTED";
  }
  return "UNKNOWN";
}

const char * HighPrecisionReverseNode::handoffPhaseName(HandoffPhase phase)
{
  switch (phase) {
    case HandoffPhase::NONE: return "NONE";
    case HandoffPhase::PAUSE_FOR_REVERSE: return "PAUSE_FOR_REVERSE";
    case HandoffPhase::WAIT_PAUSE_FOR_REVERSE: return "WAIT_PAUSE_FOR_REVERSE";
    case HandoffPhase::CLEAR_FORWARD_ROUTE: return "CLEAR_FORWARD_ROUTE";
    case HandoffPhase::WAIT_CLEAR_FORWARD_ROUTE: return "WAIT_CLEAR_FORWARD_ROUTE";
    case HandoffPhase::CHANGE_TO_LOCAL: return "CHANGE_TO_LOCAL";
    case HandoffPhase::WAIT_CHANGE_TO_LOCAL: return "WAIT_CHANGE_TO_LOCAL";
    case HandoffPhase::ENABLE_CONTROL: return "ENABLE_CONTROL";
    case HandoffPhase::WAIT_ENABLE_CONTROL: return "WAIT_ENABLE_CONTROL";
    case HandoffPhase::ENGAGE: return "ENGAGE";
    case HandoffPhase::WAIT_ENGAGE: return "WAIT_ENGAGE";
    case HandoffPhase::UNPAUSE_REVERSE: return "UNPAUSE_REVERSE";
    case HandoffPhase::WAIT_UNPAUSE_REVERSE: return "WAIT_UNPAUSE_REVERSE";
    case HandoffPhase::REVERSING: return "REVERSING";
    case HandoffPhase::PAUSE_FOR_AUTO: return "PAUSE_FOR_AUTO";
    case HandoffPhase::WAIT_PAUSE_FOR_AUTO: return "WAIT_PAUSE_FOR_AUTO";
    case HandoffPhase::WAIT_VEHICLE_STOP_BEFORE_AUTO: return "WAIT_VEHICLE_STOP_BEFORE_AUTO";
    case HandoffPhase::CLEAR_FORWARD_ROUTE_BEFORE_AUTO: return "CLEAR_FORWARD_ROUTE_BEFORE_AUTO";
    case HandoffPhase::WAIT_CLEAR_FORWARD_ROUTE_BEFORE_AUTO:
      return "WAIT_CLEAR_FORWARD_ROUTE_BEFORE_AUTO";
    case HandoffPhase::CHANGE_TO_AUTONOMOUS: return "CHANGE_TO_AUTONOMOUS";
    case HandoffPhase::WAIT_CHANGE_TO_AUTONOMOUS: return "WAIT_CHANGE_TO_AUTONOMOUS";
    case HandoffPhase::CHANGE_TO_STOP_AFTER_REVERSE: return "CHANGE_TO_STOP_AFTER_REVERSE";
    case HandoffPhase::WAIT_CHANGE_TO_STOP_AFTER_REVERSE:
      return "WAIT_CHANGE_TO_STOP_AFTER_REVERSE";
    case HandoffPhase::UNPAUSE_AUTO: return "UNPAUSE_AUTO";
    case HandoffPhase::WAIT_UNPAUSE_AUTO: return "WAIT_UNPAUSE_AUTO";
  }
  return "UNKNOWN";
}

void HighPrecisionReverseNode::publishCommand(
  double steering, double acceleration, double speed, bool reverse)
{
  last_steering_command_ = steering;
  const double bounded_speed = std::clamp(
    std::abs(speed), 0.0, std::min(kProjectMaxSpeedMps, controller_.parameters().max_reverse_speed));
  const double signed_velocity =
    (reverse && use_signed_reverse_velocity_ && bounded_speed > 0.0) ?
    -bounded_speed :
    bounded_speed;
  autoware_control_msgs::msg::Control command;
  command.stamp = now();
  command.lateral.steering_tire_angle = static_cast<float>(steering);
  command.lateral.steering_tire_rotation_rate = 0.0F;
  command.lateral.is_defined_steering_tire_rotation_rate = false;
  command.longitudinal.velocity = static_cast<float>(signed_velocity);
  command.longitudinal.acceleration = static_cast<float>(acceleration);
  command.longitudinal.is_defined_acceleration = true;
  command.longitudinal.jerk = 0.0F;
  command.longitudinal.is_defined_jerk = false;
  control_pub_->publish(command);
}

void HighPrecisionReverseNode::publishGear(bool reverse)
{
  autoware_vehicle_msgs::msg::GearCommand command;
  command.stamp = now();
  command.command = reverse ? autoware_vehicle_msgs::msg::GearCommand::REVERSE :
    autoware_vehicle_msgs::msg::GearCommand::PARK;
  gear_pub_->publish(command);
}

void HighPrecisionReverseNode::publishSignals(bool reversing, bool stopped)
{
  autoware_vehicle_msgs::msg::TurnIndicatorsCommand indicators;
  indicators.stamp = now();
  indicators.command = autoware_vehicle_msgs::msg::TurnIndicatorsCommand::NO_COMMAND;
  indicators_pub_->publish(indicators);
  autoware_vehicle_msgs::msg::HazardLightsCommand hazards;
  hazards.stamp = now();
  hazards.command = (reversing || stopped) ?
    autoware_vehicle_msgs::msg::HazardLightsCommand::ENABLE :
    autoware_vehicle_msgs::msg::HazardLightsCommand::DISABLE;
  hazards_pub_->publish(hazards);
}

void HighPrecisionReverseNode::publishStop(bool keep_reverse_gear)
{
  const double steering = keep_reverse_gear ? last_steering_command_ : 0.0;
  publishCommand(steering, -controller_.parameters().max_deceleration, 0.0, keep_reverse_gear);
  publishGear(keep_reverse_gear);
  publishSignals(keep_reverse_gear, true);
}

void HighPrecisionReverseNode::changeState(State state, const std::string & reason)
{
  const bool changed = (state_ != state) || (state_reason_ != reason);
  if (state_ != state) {
    RCLCPP_INFO(
      get_logger(), "state %u (%s) -> %u (%s): %s", static_cast<unsigned>(state_),
      stateName(state_), static_cast<unsigned>(state), stateName(state), reason.c_str());
  }
  state_ = state;
  state_reason_ = reason;
  std_msgs::msg::UInt8 message;
  message.data = static_cast<std::uint8_t>(state_);
  state_pub_->publish(message);
  if (changed) {
    publishStatus();
  }
}

void HighPrecisionReverseNode::populateDiagnostics(
  diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;
  if (state_ == State::ABORTED) {
    stat.summary(DiagnosticStatus::ERROR, state_reason_);
  } else if (state_ == State::SAFETY_HOLD) {
    stat.summary(DiagnosticStatus::WARN, state_reason_);
  } else {
    stat.summary(DiagnosticStatus::OK, state_reason_);
  }
  stat.add("state", stateName(state_));
  stat.add("handoff_phase", handoffPhaseName(handoff_phase_));
  stat.add("odometry_fresh", odometryIsFresh());
  stat.add("steering_fresh", steeringIsFresh());
  stat.add("rear_warning_fresh", rearWarningIsFresh());
  stat.add("rear_warning_level", static_cast<unsigned>(rear_warning_level_));
  stat.add("plan_summary", plan_summary_);
}

bool HighPrecisionReverseNode::odometryIsFresh() const
{
  if (!odometry_) {
    return false;
  }
  const auto current = now();
  const double receipt_age = (current - last_odometry_receipt_).seconds();
  if (receipt_age < 0.0 || receipt_age > odometry_timeout_) {
    return false;
  }
  if (odometry_->header.stamp.sec != 0 || odometry_->header.stamp.nanosec != 0U) {
    const rclcpp::Time msg_stamp(odometry_->header.stamp, get_clock()->get_clock_type());
    const double stamp_age = (current - msg_stamp).seconds();
    if (stamp_age < -odometry_timeout_ || stamp_age > odometry_timeout_) {
      return false;
    }
  }
  return true;
}

bool HighPrecisionReverseNode::steeringIsFresh() const
{
  if (!has_steering_) {
    return false;
  }
  const double age = (now() - last_steering_receipt_).seconds();
  return age >= 0.0 && age <= steering_timeout_;
}

bool HighPrecisionReverseNode::rearWarningIsFresh() const
{
  if (!has_rear_warning_) {
    return false;
  }
  const double age = (now() - last_rear_warning_receipt_).seconds();
  return age >= 0.0 && age <= rear_warning_timeout_;
}

double HighPrecisionReverseNode::normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace agv_high_precision_reverse_controller

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<agv_high_precision_reverse_controller::HighPrecisionReverseNode>());
  rclcpp::shutdown();
  return 0;
}
