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

#include "autoware/behavior_path_static_obstacle_avoidance_module/recovery_geometry.hpp"
#include "autoware/behavior_path_static_obstacle_avoidance_module/scene.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
using autoware::behavior_path_planner::static_recovery::toOutline;
using autoware_perception_msgs::msg::Shape;
TEST(RecoveryGeometry, OwnsValidBoundingBoxVerticesAfterCanonicalPolygonDestruction)
{
  Shape shape;
  shape.type = Shape::BOUNDING_BOX;
  shape.dimensions.x = 4;
  shape.dimensions.y = 2;
  geometry_msgs::msg::Pose pose;
  pose.position.x = 5;
  pose.position.y = 7;
  pose.orientation.z = std::sqrt(.5);
  pose.orientation.w = std::sqrt(.5);
  const auto points = toOutline(shape, pose);
  ASSERT_GE(points.size(), 4u);
  double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
  for (const auto & p : points) {
    EXPECT_TRUE(std::isfinite(p.x) && std::isfinite(p.y));
    min_x = std::min(min_x, p.x);
    max_x = std::max(max_x, p.x);
    min_y = std::min(min_y, p.y);
    max_y = std::max(max_y, p.y);
  }
  EXPECT_NEAR(min_x, 4, 1e-6);
  EXPECT_NEAR(max_x, 6, 1e-6);
  EXPECT_NEAR(min_y, 5, 1e-6);
  EXPECT_NEAR(max_y, 9, 1e-6);
}
TEST(RecoveryGeometry, PreservesPolygonOutlineRatherThanItsBoundingBox)
{
  Shape shape;
  shape.type = Shape::POLYGON;
  for (const auto & xy : std::vector<std::pair<float, float>>{{0, 0}, {2, 0}, {0, 1}}) {
    geometry_msgs::msg::Point32 p;
    p.x = xy.first;
    p.y = xy.second;
    shape.footprint.points.push_back(p);
  }
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1;
  pose.position.x = 10;
  const auto points = toOutline(shape, pose);
  ASSERT_GE(points.size(), 3u);
  bool corner = false;
  for (const auto & p : points) {
    EXPECT_GE(p.x, 10);
    EXPECT_LE(p.x, 12);
    corner |= std::abs(p.x - 12) < 1e-6 && std::abs(p.y - 1) < 1e-6;
  }
  EXPECT_FALSE(corner);
}

namespace autoware::behavior_path_planner
{
class RecoveryHistoryTestAccess
{
public:
  static void exercise(
    StaticObstacleAvoidanceModule & module, const std::shared_ptr<PlannerData> & planner,
    const PathWithLaneId & reference, const ShiftedPath & dense)
  {
    module.setData(planner);
    module.helper_->setData(planner);
    module.path_shifter_.setPath(reference);
    ShiftLine returning;
    returning.start_idx = 1;
    returning.end_idx = 2;
    returning.start = reference.points[1].point.pose;
    returning.end = reference.points[2].point.pose;
    returning.start_shift_length = 0.5;
    module.path_shifter_.setShiftLines({returning});

    // This was the first recovery cycle's mismatched history.
    module.helper_->setPreviousReferencePath(reference);
    module.helper_->setPreviousLinearShiftPath(dense);
    module.helper_->setPreviousSplineShiftPath(dense);
    EXPECT_THROW(module.getTurnSignal(dense, dense), std::logic_error);

    ASSERT_TRUE(module.helper_->setPreviousRecoveryPath(reference, dense));
    const auto linear = module.helper_->getPreviousLinearShiftPath();
    EXPECT_NO_THROW(module.getTurnSignal(dense, linear));
    EXPECT_EQ(linear.path.points.size(), reference.points.size());
    EXPECT_NEAR(module.helper_->getEgoShift(), 0.5, 1e-8);
    EXPECT_NEAR(module.helper_->getEgoLinearShift(), 0.5, 1e-8);

    // The next cycle reads the existing history before a new candidate is produced.
    auto next_odometry = std::make_shared<nav_msgs::msg::Odometry>(*planner->self_odometry);
    next_odometry->pose.pose.position.x = 3.0;
    next_odometry->pose.pose.position.y = 0.0;
    planner->self_odometry = next_odometry;
    EXPECT_NEAR(module.helper_->getEgoShift(), 0.0, 1e-8);

    auto invalid = dense;
    invalid.shift_length.pop_back();
    EXPECT_FALSE(module.helper_->setPreviousRecoveryPath(reference, invalid));
    EXPECT_NEAR(module.helper_->getEgoShift(), 0.0, 1e-8);
  }
};

TEST(RecoveryGeometry, RecoveryHistorySupportsTurnSignalAndNextCycle)
{
  const auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::Node node("recovery_history_test", rclcpp::NodeOptions{}.context(context));
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>> markers;
  StaticObstacleAvoidanceModule module(
    "static_recovery", node, std::make_shared<AvoidanceParameters>(), {}, markers, nullptr);
  auto planner = std::make_shared<PlannerData>();
  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.position.x = 1.1;
  odometry->pose.pose.position.y = 0.5;
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  planner->self_odometry = odometry;
  planner->parameters.ego_nearest_dist_threshold = 0.2;
  planner->parameters.ego_nearest_yaw_threshold = 0.5;
  planner->parameters.turn_signal_on_swerving = false;

  PathWithLaneId reference;
  for (double x : {0.0, 1.1, 3.0}) {
    auto & pose = reference.points.emplace_back().point.pose;
    pose.position.x = x;
    pose.orientation.w = 1.0;
  }
  ShiftedPath dense;
  for (int i = 0; i <= 30; ++i) {
    const double x = i * 0.1;
    const double shift = std::min(0.5, std::max(0.0, (3.0 - x) * 0.5));
    auto & pose = dense.path.points.emplace_back().point.pose;
    pose.position.x = x;
    pose.position.y = shift;
    pose.orientation.w = 1.0;
    dense.shift_length.push_back(shift);
  }
  const auto original_points = dense.path.points;
  const auto original_shifts = dense.shift_length;
  RecoveryHistoryTestAccess::exercise(module, planner, reference, dense);
  EXPECT_EQ(dense.path.points, original_points);
  EXPECT_EQ(dense.shift_length, original_shifts);
}
}  // namespace autoware::behavior_path_planner
