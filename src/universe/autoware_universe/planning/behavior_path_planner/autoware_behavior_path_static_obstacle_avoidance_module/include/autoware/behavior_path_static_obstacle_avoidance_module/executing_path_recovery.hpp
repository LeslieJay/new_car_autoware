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

#ifndef AUTOWARE__STATIC_AVOIDANCE__EXECUTING_PATH_RECOVERY_HPP_
#define AUTOWARE__STATIC_AVOIDANCE__EXECUTING_PATH_RECOVERY_HPP_

#include <chrono>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace autoware::behavior_path_planner::static_recovery
{
struct Parameters
{
  bool enable{true};
  double max_return_extension_distance{20.0};
  double return_extension_step{1.0};
  double lateral_search_step{0.1};
  double max_planning_time_ms{50.0};
  double data_timeout{0.5};
  void validate() const;
};
struct Point
{
  double x{}, y{}, yaw{}, curvature{}, velocity{}, shift{};
};
struct Prediction
{
  double time{};
  std::vector<Point> polygon;
};
struct Obstacle
{
  std::string id;
  std::vector<Point> polygon;
  std::vector<Prediction> predictions;
  double speed{}, hard_margin{0.2}, longitudinal_margin{};
  bool stationary{};
};
struct Input
{
  std::vector<Point> reference, path, left_bound, right_bound;
  std::vector<Obstacle> obstacles;
  Point ego;
  Point original_return_end;
  double speed{}, now{};
  double front{1.554}, rear{0.676}, width{1.305}, wheel_base{1.008};
  double max_steer{1.0}, max_steer_rate{0.5};
  double max_lateral_acc{0.4}, max_lateral_jerk{0.4};
  double max_left_shift{5.0}, max_right_shift{5.0}, road_margin{0.1};
  double return_transition_length{15.0};
  double return_deadline{1e9};  // signed arc from ego along reference
  bool fresh{true}, approved{true};
};
enum class State { CLEAR, RECOVERED, HOLDING, BLOCKED, SEARCHING, COMPLETE };
struct Result
{
  State state{State::CLEAR};
  std::vector<Point> path;
  std::string reason, conflict_id;
  double stop_distance{}, original_return_s{}, planned_return_s{}, hold_until_s{}, hold_offset{};
  double min_clearance{};
  bool changed{};
  bool blocked() const { return state == State::BLOCKED || state == State::SEARCHING; }
};
// Stateful seam shared by the scene adapter and regression tests. No ROS, RTC or vehicle I/O.
class ExecutingPathRecovery
{
public:
  Result update(const Input & input, const Parameters & parameters);
  void reset();
  bool active() const { return active_; }
  // Checks the exact output geometry, including interpolated swept vehicle footprints.
  Result check(const Input & input, const std::vector<Point> & path) const;

private:
  Result checkWithDeadline(
    const Input &, const std::vector<Point> &, std::chrono::steady_clock::time_point) const;
  bool active_{false};
  std::vector<Point> committed_;
  Point original_end_, planned_end_;
  double side_{}, maximum_offset_{}, original_return_length_{15.0};
  size_t search_cursor_{};
  std::string search_conflict_;
};
}  // namespace autoware::behavior_path_planner::static_recovery
#endif
