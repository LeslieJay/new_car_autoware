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

#ifndef AGV_HIGH_PRECISION_REVERSE_CONTROLLER__HIGH_PRECISION_REVERSE_NODE_HPP_
#define AGV_HIGH_PRECISION_REVERSE_CONTROLLER__HIGH_PRECISION_REVERSE_NODE_HPP_

#include "agv_high_precision_reverse_controller/precision_reverse_controller.hpp"
#include "agv_interfaces/srv/set_goal_pose.hpp"

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_adapi_v1_msgs/srv/change_operation_mode.hpp>
#include <autoware_adapi_v1_msgs/srv/clear_route.hpp>
#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <autoware_vehicle_msgs/msg/hazard_lights_command.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_command.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tier4_control_msgs/srv/set_pause.hpp>
#include <tier4_external_api_msgs/srv/engage.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace agv_high_precision_reverse_controller
{

class HighPrecisionReverseNode : public rclcpp::Node
{
public:
  explicit HighPrecisionReverseNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using SetGoalPose = agv_interfaces::srv::SetGoalPose;

  enum class State : std::uint8_t
  {
    IDLE = 0,
    TRACKING = 1,
    SAFETY_HOLD = 2,
    GOAL_REACHED = 3,
    ABORTED = 4
  };

  enum class HandoffPhase : std::uint8_t
  {
    NONE,
    PAUSE_FOR_REVERSE,
    WAIT_PAUSE_FOR_REVERSE,
    CLEAR_FORWARD_ROUTE,
    WAIT_CLEAR_FORWARD_ROUTE,
    CHANGE_TO_LOCAL,
    WAIT_CHANGE_TO_LOCAL,
    ENABLE_CONTROL,
    WAIT_ENABLE_CONTROL,
    ENGAGE,
    WAIT_ENGAGE,
    UNPAUSE_REVERSE,
    WAIT_UNPAUSE_REVERSE,
    REVERSING,
    PAUSE_FOR_AUTO,
    WAIT_PAUSE_FOR_AUTO,
    WAIT_VEHICLE_STOP_BEFORE_AUTO,
    CLEAR_FORWARD_ROUTE_BEFORE_AUTO,
    WAIT_CLEAR_FORWARD_ROUTE_BEFORE_AUTO,
    CHANGE_TO_AUTONOMOUS,
    WAIT_CHANGE_TO_AUTONOMOUS,
    CHANGE_TO_STOP_AFTER_REVERSE,
    WAIT_CHANGE_TO_STOP_AFTER_REVERSE,
    UNPAUSE_AUTO,
    WAIT_UNPAUSE_AUTO
  };

  enum class HoldCause : std::uint8_t
  {
    NONE = 0,
    ODOMETRY_TIMEOUT = 1,
    REAR_WARNING_TIMEOUT = 2,
    REAR_OBSTACLE_STOP = 3
  };

  void onTimer();
  void onOdometry(nav_msgs::msg::Odometry::ConstSharedPtr message);
  void onSteeringStatus(autoware_vehicle_msgs::msg::SteeringReport::ConstSharedPtr message);
  void onOperationModeState(autoware_adapi_v1_msgs::msg::OperationModeState::ConstSharedPtr message);
  void onRearWarning(std_msgs::msg::UInt8::ConstSharedPtr message);
  void onSetGoal(
    const std::shared_ptr<SetGoalPose::Request> request,
    std::shared_ptr<SetGoalPose::Response> response);
  void onReplan(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void onCancel(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  void processModeHandoff();
  void beginHandoffToReverse();
  void beginReturnToAutonomous();
  bool isReturningToAutonomous() const;
  bool isCurrentHandoffCallback(std::uint64_t generation, HandoffPhase expected_phase) const;
  static std::optional<HandoffPhase> retryPhaseForWaitPhase(HandoffPhase wait_phase);
  void markHandoffRequestSent();
  void enterSafetyHold(HoldCause cause, const std::string & reason);
  void retryModeHandoff(HandoffPhase phase, const std::string & reason);
  void failModeHandoff(const std::string & reason);
  void onPauseForReverseResponse(
    std::uint64_t generation,
    rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedFuture future);
  void onClearForwardRouteResponse(
    std::uint64_t generation,
    HandoffPhase expected_phase,
    rclcpp::Client<autoware_adapi_v1_msgs::srv::ClearRoute>::SharedFuture future);
  void onChangeToLocalResponse(
    std::uint64_t generation,
    rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedFuture future);
  void onEnableControlResponse(
    std::uint64_t generation,
    rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedFuture future);
  void onEngageResponse(
    std::uint64_t generation,
    rclcpp::Client<tier4_external_api_msgs::srv::Engage>::SharedFuture future);
  void onUnpauseReverseResponse(
    std::uint64_t generation,
    rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedFuture future);
  void onPauseForAutoResponse(
    std::uint64_t generation,
    rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedFuture future);
  void onChangeToAutonomousResponse(
    std::uint64_t generation,
    rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedFuture future);
  void onChangeToStopAfterReverseResponse(
    std::uint64_t generation,
    rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedFuture future);
  void onUnpauseAutoResponse(
    std::uint64_t generation,
    rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedFuture future);

  bool plan(std::string & reason);
  std::vector<PathPoint> generateReversePath(std::string & reason) const;
  autoware_planning_msgs::msg::Trajectory makeTrajectory() const;
  void populateDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void publishObservability(const TrackingResult * result = nullptr);
  void publishStatus(const TrackingResult * result = nullptr);
  static const char * stateName(State state);
  static const char * handoffPhaseName(HandoffPhase phase);
  void publishCommand(double steering, double acceleration, double speed, bool reverse);
  void publishGear(bool reverse);
  void publishSignals(bool reversing, bool stopped);
  void publishStop(bool keep_reverse_gear);
  void changeState(State state, const std::string & reason);
  bool odometryIsFresh() const;
  bool steeringIsFresh() const;
  bool rearWarningIsFresh() const;
  static double normalizeAngle(double angle);

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<autoware_vehicle_msgs::msg::SteeringReport>::SharedPtr steering_sub_;
  rclcpp::Subscription<autoware_adapi_v1_msgs::msg::OperationModeState>::SharedPtr
    operation_mode_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr rear_warning_sub_;
  rclcpp::Publisher<autoware_planning_msgs::msg::Trajectory>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<autoware_control_msgs::msg::Control>::SharedPtr control_pub_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::GearCommand>::SharedPtr gear_pub_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::TurnIndicatorsCommand>::SharedPtr indicators_pub_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::HazardLightsCommand>::SharedPtr hazards_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr debug_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr state_pub_;
  rclcpp::Service<SetGoalPose>::SharedPtr set_goal_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr replan_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;
  rclcpp::Client<tier4_control_msgs::srv::SetPause>::SharedPtr set_pause_client_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ClearRoute>::SharedPtr clear_route_client_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr
    change_to_local_client_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr
    change_to_autonomous_client_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr
    change_to_stop_client_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr
    enable_control_client_;
  rclcpp::Client<tier4_external_api_msgs::srv::Engage>::SharedPtr engage_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  diagnostic_updater::Updater diagnostic_updater_{this};

  PrecisionReverseController controller_;
  nav_msgs::msg::Odometry::ConstSharedPtr odometry_;
  geometry_msgs::msg::PoseStamped goal_;
  autoware_planning_msgs::msg::Trajectory trajectory_;
  rclcpp::Time last_odometry_receipt_;
  rclcpp::Time last_steering_receipt_;
  rclcpp::Time last_rear_warning_receipt_;
  rclcpp::Time last_observability_publish_;
  rclcpp::Time last_control_time_;
  rclcpp::Time handoff_retry_after_;
  rclcpp::Time handoff_request_sent_at_;
  rclcpp::Time stop_flush_started_at_;
  rclcpp::Time stuck_since_;
  State state_{State::IDLE};
  HoldCause hold_cause_{HoldCause::NONE};
  HandoffPhase handoff_phase_{HandoffPhase::NONE};
  std::string state_reason_{"ready"};
  std::string plan_summary_{"none"};
  std::uint8_t rear_warning_level_{0U};
  std::size_t settled_cycles_{0U};
  std::size_t stop_zone_out_of_tolerance_cycles_{0U};
  bool has_goal_{false};
  bool has_steering_{false};
  bool has_rear_warning_{false};
  bool has_last_control_time_{false};
  bool has_handoff_retry_after_{false};
  bool has_handoff_request_in_flight_{false};
  bool has_stuck_anchor_{false};
  bool external_control_touched_{false};
  bool return_to_autonomous_after_stop_{false};
  bool use_signed_reverse_velocity_{true};
  double measured_steering_angle_{0.0};
  double stuck_ref_s_{0.0};
  double last_steering_command_{0.0};

  double control_rate_{50.0};
  double trajectory_publish_rate_{10.0};
  double odometry_timeout_{0.20};
  double steering_timeout_{0.50};
  double rear_warning_timeout_{0.50};
  double max_stuck_time_{5.0};
  double min_stuck_progress_{0.03};
  double caution_reverse_speed_{0.10};
  ReversePlanParameters plan_parameters_{};
  std::size_t required_settled_cycles_{10U};
  std::uint64_t handoff_generation_{0U};
  std::size_t handoff_retry_count_{0U};
  std::size_t max_handoff_retries_{40U};
  double handoff_retry_interval_{0.5};
  double handoff_request_timeout_{2.0};
};

}  // namespace agv_high_precision_reverse_controller

#endif  // AGV_HIGH_PRECISION_REVERSE_CONTROLLER__HIGH_PRECISION_REVERSE_NODE_HPP_
