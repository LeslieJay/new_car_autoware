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

#ifndef AUTOWARE__BEHAVIOR_PATH_SIMPLE_AVOIDANCE_MODULE__SCENE_HPP_
#define AUTOWARE__BEHAVIOR_PATH_SIMPLE_AVOIDANCE_MODULE__SCENE_HPP_

#include "autoware/behavior_path_planner_common/interface/scene_module_interface.hpp"
#include "autoware/behavior_path_simple_avoidance_module/data_structs.hpp"

#include <unique_identifier_msgs/msg/uuid.hpp>

#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::behavior_path_planner
{

struct SimpleAvoidanceBoundaryValidationCache;

class SimpleAvoidanceModule : public SceneModuleInterface
{
public:
  SimpleAvoidanceModule(
    const std::string & name, rclcpp::Node & node,
    const std::shared_ptr<SimpleAvoidanceParameters> & parameters,
    const std::shared_ptr<TrailerConfigurationStore> & trailer_configuration_store,
    const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> & rtc_interface_ptr_map,
    std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>> &
      objects_of_interest_marker_interface_ptr_map,
    const std::shared_ptr<PlanningFactorInterface> & planning_factor_interface);

  bool isExecutionRequested() const override;
  bool isExecutionReady() const override { return true; }
  void updateData() override;
  BehaviorModuleOutput plan() override;
  CandidateOutput planCandidate() const override;
  void processOnEntry() override;
  void processOnExit() override;
  void acceptVisitor(
    [[maybe_unused]] const std::shared_ptr<SceneModuleVisitor> & visitor) const override
  {
  }

  void updateModuleParams(const std::any & parameters) override
  {
    parameters_ = std::any_cast<std::shared_ptr<SimpleAvoidanceParameters>>(parameters);
  }

private:
  ModuleStatus setInitState() const override { return ModuleStatus::RUNNING; }

  bool canTransitSuccessState() override;
  bool canTransitFailureState() override { return false; }

  void initVariables();
  void clearAvoidanceStateForPassThrough();
  std::optional<AvoidanceTarget> detectTarget(
    const std::optional<std::string> & preferred_uuid = std::nullopt,
    bool use_hold_hysteresis = false) const;
  std::optional<AvoidanceTarget> updateTargetMetrics(const AvoidanceTarget & target) const;
  std::optional<AvoidanceTarget> getActiveTargetOrHeldTarget();
  bool isEgoOnShiftLine() const;
  NoTargetDiagnosis diagnoseNoTarget() const;
  ShiftLineArray buildShiftLines(
    const AvoidanceTarget & target, double shift_length, double extra_return_distance = 0.0,
    double minimum_transition_distance = 0.0) const;
  InfeasibleReason validateVehicleRoadBoundary(const PathWithLaneId & path) const;
  InfeasibleReason validatePublishedRoadBoundary(const PathWithLaneId & path) const;
  PathWithLaneId cropOutputPath(PathWithLaneId path) const;
  InfeasibleReason validateVehicleRoadBoundaryLegacy(const PathWithLaneId & path) const;
  BehaviorModuleOutput stopBeforeTarget(
    const AvoidanceTarget & target, InfeasibleReason reason,
    const PassThroughDebugInfo & debug_info) const;
  bool isLateralExecutionIncomplete() const;
  InfeasibleReason validateArticulatedPath(const PathWithLaneId & path) const;
  std::optional<ShiftedPath> generateTrailerAwarePath(
    const AvoidanceTarget & target, double initial_shift_length, ShiftLineArray & selected_lines,
    InfeasibleReason & failure_reason) const;
  BehaviorModuleOutput stopForInfeasiblePath(
    InfeasibleReason reason, const PassThroughDebugInfo & debug_info) const;
  BehaviorModuleOutput handlePathGenerationFailure(const PassThroughDebugInfo & debug_info);
  BehaviorModuleOutput stopCommitted(InfeasibleReason reason);
  BehaviorModuleOutput continueCommittedPath(const PassThroughDebugInfo & debug_info);
  bool ensureBackwardReferenceForEgoAligned(PathWithLaneId & ref_path, size_t & ego_idx) const;
  std::optional<ShiftedPath> generateEgoAlignedReturnPath();
  std::optional<ShiftedPath> generateEgoAlignedHoldAndReturnPath(
    const AvoidanceTarget & target, double actual_offset);
  std::optional<ShiftedPath> generateEgoAlignedAvoidancePath(
    const AvoidanceTarget & target, double shift_length, ShiftLineArray & selected_lines);
  double getEgoLateralOffsetToReference() const;
  bool isCommittedOrReturning() const;
  bool tryExtendReturn(ShiftedPath & path);
  bool hasOppositeLaneConflict() const;
  bool isGeneratedPathContinuous(const ShiftedPath & path) const;
  bool isCommitmentDetected() const;
  bool hasReusablePreviousPath() const;
  struct PreparedPath
  {
    ShiftLengthResult shift;
    ShiftLineArray lines;
    ShiftedPath path;
  };
  void prepareUnarticulatedPath(const AvoidanceTarget & target);
  std::optional<PreparedPath> prepared_path_;
  lanelet::ConstLanelets committed_source_lanelets_;
  lanelet::ConstLanelets committed_adjacent_lanelets_;
  std::optional<bool> committed_side_;
  bool committed_opposite_{false};
  void updateAdjacentLaneContext(
    double shift_length, const PathWithLaneId * candidate = nullptr,
    bool include_occupied_committed = false);
  bool isAdjacentLaneOccupied(const AvoidanceTarget & target, double shift_length) const;
  double calcPostReturnCheckMargin(double return_length) const;
  std::optional<double> calcAvoidanceCheckEndS(
    const PathWithLaneId & path, const ShiftLineArray & shift_lines) const;
  InfeasibleReason validateCandidateObjectSafety(
    const PathWithLaneId & path, double clearance = 0.0, size_t * conflict_index = nullptr,
    size_t * object_index = nullptr,
    std::optional<double> max_check_arc_length = std::nullopt) const;
  std::optional<std::string> staged_first_uuid_;
  bool tryStopAfterReturn(ShiftedPath & path, size_t conflict_index, size_t object_index);
  BehaviorModuleOutput make_safe_stop_output() const;
  BehaviorModuleOutput adjustDrivableArea(const ShiftedPath & path) const;
  BehaviorModuleOutput passThrough(
    InfeasibleReason reason, const PassThroughDebugInfo & debug_info = {}) const;
  PathWithLaneId extendBackwardLength(const PathWithLaneId & original_path) const;
  void setDebugMarkersVisualization() const;

  PathWithLaneId reference_path_{};
  lanelet::ConstLanelets current_lanelets_{};
  lanelet::ConstLanelets adjacent_lanelets_{};
  std::optional<bool> adjacent_lane_is_left_{};
  bool opposite_lane_borrowing_{false};
  double committed_shift_{0.0};
  std::optional<geometry_msgs::msg::Point> initial_return_end_;
  std::optional<ShiftedPath> extended_return_path_;
  std::shared_ptr<SimpleAvoidanceParameters> parameters_;
  std::shared_ptr<TrailerConfigurationStore> trailer_configuration_store_;
  ResolvedTrailerConfiguration active_trailer_configuration_;
  PathShifter path_shifter_;
  ShiftedPath prev_output_{};
  std::optional<AvoidanceTarget> active_target_;
  bool committed_target_uncertain_{false};
  AvoidanceLifecycleState lifecycle_state_{AvoidanceLifecycleState::IDLE};
  size_t completion_stable_count_{0};
  bool ego_aligned_return_active_{false};
  mutable std::optional<rclcpp::Time> lateral_lag_started_;
  std::optional<rclcpp::Time> path_generation_failure_started_;
  std::optional<unique_identifier_msgs::msg::UUID> route_id_;
  mutable std::unordered_map<std::string, size_t> unknown_opposite_confirm_counts_;
  mutable std::shared_ptr<SimpleAvoidanceBoundaryValidationCache> boundary_validation_cache_;
  mutable SimpleAvoidanceDebugData debug_data_;
};

}  // namespace autoware::behavior_path_planner

#endif  // AUTOWARE__BEHAVIOR_PATH_SIMPLE_AVOIDANCE_MODULE__SCENE_HPP_
