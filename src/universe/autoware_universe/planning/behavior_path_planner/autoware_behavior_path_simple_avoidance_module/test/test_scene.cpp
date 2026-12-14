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

#include "../src/borrow_sources.hpp"

#include "autoware/behavior_path_simple_avoidance_module/scene.hpp"

#include <autoware/route_handler/route_handler.hpp>
#include <autoware/vehicle_info_utils/vehicle_info.hpp>
#include <autoware_test_utils/autoware_test_utils.hpp>
#include <autoware_test_utils/mock_data_parser.hpp>
#include <tf2/utils.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>

namespace autoware::behavior_path_planner
{
namespace
{
BehaviorModuleOutput makeStraightOutput(const size_t point_count = 4, const double start_x = 0.0)
{
  BehaviorModuleOutput output;
  for (size_t i = 0; i < point_count; ++i) {
    autoware_internal_planning_msgs::msg::PathPointWithLaneId point;
    point.point.pose.position.x = start_x + static_cast<double>(i);
    point.point.pose.orientation.w = 1.0;
    point.point.longitudinal_velocity_mps = 1.0;
    output.path.points.push_back(point);
  }
  output.path.header.frame_id = "map";
  for (const auto & path_point : output.path.points) {
    auto left = path_point.point.pose.position;
    left.y = 2.0;
    output.path.left_bound.push_back(left);

    auto right = path_point.point.pose.position;
    right.y = -2.0;
    output.path.right_bound.push_back(right);
  }
  output.reference_path = output.path;
  return output;
}

// The first lane permits a borrow, the following lane has a solid shared-side edge.
TEST(BorrowWindow, SelectsOnlyBoundariesReachedByTheSweptBody)
{
  const auto source = [](const long id, const double begin, const double end) {
    const auto side = [&](const double y) {
      return lanelet::LineString3d(
        lanelet::InvalId, {lanelet::Point3d(lanelet::InvalId, begin, y, 0.0),
                           lanelet::Point3d(lanelet::InvalId, end, y, 0.0)});
    };
    return lanelet::Lanelet(id, side(2.0), side(-2.0));
  };
  const lanelet::ConstLanelets lanes{source(1, 0, 20), source(2, 20, 40)};
  const autoware_utils::LinearRing2d body{{-1, -.5}, {-1, .5}, {1, .5}, {1, -.5}, {-1, -.5}};
  auto path = makeStraightOutput(3).path;
  path.points[0].point.pose.position.x = 10.0;
  path.points[1].point.pose.position.x = 15.0;
  path.points[1].point.pose.position.y = 2.0;
  path.points[2].point.pose.position.x = 19.0;
  auto needed = requiredBorrowSources(lanes, true, path, 0, body, 0.0);
  ASSERT_EQ(needed.size(), 1U);
  EXPECT_EQ(needed.front().id(), 1);
  // Delay the return. This identical check must now include the second boundary.
  path.points[1].point.pose.position.x = 20.5;
  path.points[2].point.pose.position.x = 27.0;
  needed = requiredBorrowSources(lanes, true, path, 0, body, 0.0);
  ASSERT_EQ(needed.size(), 2U);
  EXPECT_EQ(needed.back().id(), 2);
  // Both sampled poses clear the boundary, but the segment sweeps across it.
  path.points.resize(2);
  path.points[0].point.pose.position.x = 24.0;
  path.points[1].point.pose.position.x = 26.0;
  path.points[1].point.pose.position.y = 4.0;
  needed = requiredBorrowSources(lanes, true, path, 0, body, 0.0);
  ASSERT_EQ(needed.size(), 1U);
  EXPECT_EQ(needed.front().id(), 2);
}

TEST(BorrowWindow, IncludesOccupiedCommittedNeighborBeforeDownstreamReturn)
{
  const auto edge = [](long id, double x, double y) {
    return lanelet::LineString3d(id, {lanelet::Point3d(id + 100, x, y, 0.0),
                                     lanelet::Point3d(id + 200, x + 20.0, y, 0.0)});
  };
  const auto shared_edge = edge(11, 0, 2);
  const lanelet::Lanelet first(10, shared_edge, edge(12, 0, -2));
  const lanelet::Lanelet second(20, edge(21, 20, 2), edge(22, 20, -2));
  const lanelet::Lanelet neighbor(30, edge(31, 0, 6), shared_edge);
  const autoware_utils::LinearRing2d body{{-1, -.5}, {-1, .5}, {1, .5}, {1, -.5}, {-1, -.5}};
  auto path = makeStraightOutput(3).path;
  auto & points = path.points;
  points[0].point.pose.position.x = 10;
  points[0].point.pose.position.y = 4;
  points[1].point.pose.position.x = 25;
  points[1].point.pose.position.y = 4;
  points[2].point.pose.position.x = 32;
  auto ego = points.front().point.pose;
  auto needed = requiredBorrowSources({first, second}, true, path, 0, body, 0, {neighbor}, &ego);
  ASSERT_EQ(needed.size(), 2U);
  EXPECT_EQ(needed.front().id(), first.id());
  EXPECT_EQ(needed.back().id(), second.id());

  ego = points[1].point.pose;
  needed = requiredBorrowSources({first, second}, true, path, 1, body, 0, {neighbor}, &ego);
  ASSERT_EQ(needed.size(), 1U);
  EXPECT_EQ(needed.front().id(), second.id());
}

void addStraightLaneBounds(BehaviorModuleOutput & output, const double half_width)
{
  output.path.left_bound.clear();
  output.path.right_bound.clear();
  for (const auto & path_point : output.path.points) {
    auto left = path_point.point.pose.position;
    left.y = half_width;
    output.path.left_bound.push_back(left);

    auto right = path_point.point.pose.position;
    right.y = -half_width;
    output.path.right_bound.push_back(right);
  }
  output.reference_path = output.path;
}

std::shared_ptr<SimpleAvoidanceParameters> makeParameters()
{
  auto parameters = std::make_shared<SimpleAvoidanceParameters>();
  parameters->lateral_margin = 0.4;
  parameters->max_shift_length = 4.0;
  parameters->avoidance_start_distance_before_object_front = 10.0;
  parameters->min_shifting_distance = 10.0;
  parameters->shifting_lateral_jerk = 0.5;
  parameters->min_shifting_speed = 1.0;
  parameters->return_distance_after_object = 5.0;
  return parameters;
}

autoware_perception_msgs::msg::PredictedObjects::SharedPtr makeStaticObstacle(
  const double x = 25.0, const uint8_t id = 0, const double speed = 0.0)
{
  auto objects = std::make_shared<autoware_perception_msgs::msg::PredictedObjects>();
  autoware_perception_msgs::msg::PredictedObject object;
  object.object_id.uuid.front() = id;
  object.kinematics.initial_pose_with_covariance.pose.position.x = x;
  object.kinematics.initial_pose_with_covariance.pose.position.y = 0.5;
  object.kinematics.initial_pose_with_covariance.pose.orientation.w = 1.0;
  object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  object.shape.dimensions.x = 1.0;
  object.shape.dimensions.y = 1.0;
  object.shape.dimensions.z = 1.0;
  object.kinematics.initial_twist_with_covariance.twist.linear.x = speed;
  objects->objects.push_back(object);
  return objects;
}

autoware_planning_msgs::msg::LaneletRoute loadLaneChangeRoute()
{
  const auto route_path = autoware::test_utils::get_absolute_path_to_route(
    "autoware_route_handler", "lane_change_test_route.yaml");
  return autoware::test_utils::parse<autoware_planning_msgs::msg::LaneletRoute>(
    YAML::LoadFile(route_path));
}

std::shared_ptr<autoware::route_handler::RouteHandler> makeRouteHandler(
  const autoware_planning_msgs::msg::LaneletRoute & route)
{
  const auto map_path =
    autoware::test_utils::get_absolute_path_to_lanelet_map("autoware_test_utils", "2km_test.osm");
  const auto map_bin = autoware::test_utils::make_map_bin_msg(map_path, 1.0);
  auto route_handler = std::make_shared<autoware::route_handler::RouteHandler>(map_bin);
  route_handler->setRoute(route);
  return route_handler;
}

autoware_perception_msgs::msg::PredictedObjects::SharedPtr makeObstacleAt(
  const autoware_internal_planning_msgs::msg::PathPointWithLaneId & path_point,
  const uint8_t id = 0, const double speed = 0.0)
{
  auto objects = std::make_shared<autoware_perception_msgs::msg::PredictedObjects>();
  autoware_perception_msgs::msg::PredictedObject object;
  object.object_id.uuid.front() = id;
  object.kinematics.initial_pose_with_covariance.pose = path_point.point.pose;
  object.kinematics.initial_twist_with_covariance.twist.linear.x = speed;
  object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  object.shape.dimensions.x = 1.0;
  object.shape.dimensions.y = 1.0;
  object.shape.dimensions.z = 1.0;
  objects->objects.push_back(object);
  return objects;
}

std::shared_ptr<PlannerData> makeBoundaryTestPlannerData(
  const std::shared_ptr<nav_msgs::msg::Odometry> & odometry)
{
  auto planner_data = std::make_shared<PlannerData>();
  planner_data->self_odometry = odometry;
  planner_data->dynamic_object = makeStaticObstacle();
  planner_data->parameters.vehicle_width = 1.0;
  planner_data->parameters.vehicle_info.wheel_tread_m = 0.6;
  planner_data->parameters.vehicle_info.left_overhang_m = 0.2;
  planner_data->parameters.vehicle_info.right_overhang_m = 0.2;
  planner_data->parameters.vehicle_info.wheel_base_m = 1.0;
  planner_data->parameters.vehicle_info.front_overhang_m = 0.5;
  planner_data->parameters.vehicle_info.rear_overhang_m = 0.5;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;
  return planner_data;
}
}  // namespace

class SimpleAvoidanceSceneTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(SimpleAvoidanceSceneTest, CandidateGenerationFailurePublishesSafeStop)
{
  rclcpp::Node node{"simple_avoidance_candidate_failure_test"};
  auto parameters = makeParameters();
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto planner_data = std::make_shared<PlannerData>();
  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  planner_data->self_odometry = odometry;
  planner_data->dynamic_object = makeStaticObstacle();
  planner_data->parameters.vehicle_width = 1.0;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;
  module.setData(planner_data);

  const auto upstream_output = makeStraightOutput(61);
  module.setPreviousModuleOutput(upstream_output);
  module.onEntry();
  ASSERT_FALSE(module.run().path.points.empty());

  auto failing_parameters = std::make_shared<SimpleAvoidanceParameters>(*parameters);
  failing_parameters->avoidance_start_distance_before_object_front = 0.0;
  failing_parameters->min_shifting_distance = 0.0;
  failing_parameters->shifting_lateral_jerk = 1.0e9;
  failing_parameters->min_shifting_speed = 0.01;
  module.updateModuleParams(failing_parameters);
  module.setPreviousModuleOutput(BehaviorModuleOutput{});

  BehaviorModuleOutput fallback_output;
  ASSERT_NO_THROW(fallback_output = module.run());
  ASSERT_FALSE(fallback_output.path.points.empty());
  EXPECT_TRUE(
    std::all_of(
      fallback_output.path.points.begin(), fallback_output.path.points.end(),
      [](const auto & point) { return point.point.longitudinal_velocity_mps == 0.0; }));
}

TEST_F(SimpleAvoidanceSceneTest, InfeasibleNewTargetStopsOnlyWhenLongitudinalStopIsFeasible)
{
  rclcpp::Node node{"simple_avoidance_conditional_stop_test"};
  auto parameters = makeParameters();
  parameters->stop_max_jerk = 1.0;
  parameters->stop_low_speed_threshold = 0.2;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto planner_data = std::make_shared<PlannerData>();
  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  planner_data->self_odometry = odometry;
  auto acceleration = std::make_shared<geometry_msgs::msg::AccelWithCovarianceStamped>();
  planner_data->self_acceleration = acceleration;
  planner_data->parameters.min_acc = -1.0;
  planner_data->parameters.vehicle_width = 1.0;
  planner_data->parameters.base_link2front = 0.5;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;
  module.setData(planner_data);

  const auto upstream_output = makeStraightOutput(61);
  planner_data->dynamic_object = makeStaticObstacle(8.0, 41);
  module.setPreviousModuleOutput(upstream_output);
  module.onEntry();
  const auto pass_through_infeasible = module.run();
  ASSERT_FALSE(pass_through_infeasible.path.points.empty());
  EXPECT_TRUE(
    std::all_of(
      pass_through_infeasible.path.points.begin(), pass_through_infeasible.path.points.end(),
      [](const auto & point) { return std::abs(point.point.pose.position.y) <= 1e-3; }));

  module.onExit();
  planner_data->dynamic_object = makeStaticObstacle(0.75, 42);
  module.setPreviousModuleOutput(upstream_output);
  module.onEntry();
  const auto pass_through_output = module.run();
  ASSERT_EQ(pass_through_output.path.points.size(), upstream_output.path.points.size());
  EXPECT_TRUE(
    std::all_of(
      pass_through_output.path.points.begin(), pass_through_output.path.points.end(),
      [](const auto & point) { return point.point.longitudinal_velocity_mps > 0.0; }));

  module.onExit();
  odometry->twist.twist.linear.x = 2.0;
  planner_data->self_acceleration.reset();
  planner_data->dynamic_object = makeStaticObstacle(8.0, 43);
  module.setPreviousModuleOutput(upstream_output);
  module.onEntry();
  const auto missing_acceleration_output = module.run();
  EXPECT_TRUE(
    std::all_of(
      missing_acceleration_output.path.points.begin(),
      missing_acceleration_output.path.points.end(),
      [](const auto & point) { return point.point.longitudinal_velocity_mps > 0.0; }));
}

TEST_F(SimpleAvoidanceSceneTest, CandidateCanUseShiftSideAdjacentLaneAndPublishesItAsDrivable)
{
  rclcpp::Node node{"simple_avoidance_adjacent_lane_test"};
  auto parameters = makeParameters();
  parameters->min_shifting_distance = 5.0;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  const auto route = loadLaneChangeRoute();
  auto planner_data = std::make_shared<PlannerData>();
  planner_data->route_handler = makeRouteHandler(route);
  planner_data->prev_route_id = route.uuid;
  planner_data->parameters.vehicle_info = autoware::vehicle_info_utils::createVehicleInfo(
    0.3, 0.2, 2.5, 1.4, 0.5, 0.5, 0.2, 0.2, 1.5, 0.5);
  planner_data->parameters.vehicle_width = planner_data->parameters.vehicle_info.vehicle_width_m;
  planner_data->parameters.base_link2front =
    planner_data->parameters.vehicle_info.max_longitudinal_offset_m;
  planner_data->parameters.base_link2rear =
    -planner_data->parameters.vehicle_info.min_longitudinal_offset_m;
  planner_data->parameters.wheel_base = planner_data->parameters.vehicle_info.wheel_base_m;
  planner_data->parameters.front_overhang = planner_data->parameters.vehicle_info.front_overhang_m;
  planner_data->parameters.rear_overhang = planner_data->parameters.vehicle_info.rear_overhang_m;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;

  const auto start_pose = autoware::test_utils::createPose(-50.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  lanelet::ConstLanelet source_lane;
  ASSERT_TRUE(planner_data->route_handler->getClosestLaneletWithinRoute(start_pose, &source_lane));
  const auto source_lanes = planner_data->route_handler->getLaneletSequence(
    source_lane, start_pose, planner_data->parameters.backward_path_length,
    planner_data->parameters.forward_path_length);
  ASSERT_FALSE(source_lanes.empty());
  const auto right_lane = planner_data->route_handler->getRightLanelet(source_lane, false, false);
  ASSERT_TRUE(right_lane.has_value());

  BehaviorModuleOutput upstream;
  upstream.path = planner_data->route_handler->getCenterLinePath(
    source_lanes, 0.0, std::numeric_limits<double>::max());
  ASSERT_GT(upstream.path.points.size(), 30U);
  upstream.path.points.resize(35);
  for (auto & point : upstream.path.points) {
    point.point.longitudinal_velocity_mps = 1.0;
  }
  upstream.reference_path = upstream.path;

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose = upstream.path.points.front().point.pose;
  odometry->twist.twist.linear.x = 1.0;
  planner_data->self_odometry = odometry;
  planner_data->dynamic_object = makeObstacleAt(upstream.path.points.at(20), 51);
  module.setData(planner_data);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();

  const auto output = module.run();
  ASSERT_FALSE(output.path.points.empty());
  EXPECT_TRUE(
    std::all_of(output.path.points.begin(), output.path.points.end(), [](const auto & point) {
      return point.point.longitudinal_velocity_mps > 0.0;
    }));
  std::string drivable_lane_ids;
  for (const auto & lanes : output.drivable_area_info.drivable_lanes) {
    drivable_lane_ids +=
      std::to_string(lanes.left_lane.id()) + "/" + std::to_string(lanes.right_lane.id()) + " ";
  }
  EXPECT_TRUE(
    std::any_of(
      output.drivable_area_info.drivable_lanes.begin(),
      output.drivable_area_info.drivable_lanes.end(),
      [&](const auto & lanes) {
        if (lanes.left_lane.id() == lanes.right_lane.id()) {
          return false;
        }
        const auto expected_right =
          planner_data->route_handler->getRightLanelet(lanes.left_lane, false, false);
        return expected_right.has_value() && expected_right->id() == lanes.right_lane.id();
      }))
    << "initial adjacent=" << right_lane->id() << " output=" << drivable_lane_ids;

  const auto adjacent_lanes = planner_data->route_handler->getLaneletSequence(
    *right_lane, start_pose, planner_data->parameters.backward_path_length,
    planner_data->parameters.forward_path_length);
  const auto adjacent_path = planner_data->route_handler->getCenterLinePath(
    adjacent_lanes, 0.0, std::numeric_limits<double>::max());
  ASSERT_GT(adjacent_path.points.size(), 15U);
  for (const double adjacent_object_speed : {0.0, 2.0}) {
    auto occupied_objects = makeObstacleAt(upstream.path.points.at(20), 51);
    const auto adjacent_object = makeObstacleAt(
      adjacent_path.points.at(10), adjacent_object_speed == 0.0 ? 52 : 53, adjacent_object_speed);
    occupied_objects->objects.push_back(adjacent_object->objects.front());
    planner_data->dynamic_object = occupied_objects;
    module.onExit();
    module.setPreviousModuleOutput(upstream);
    module.onEntry();
    const auto occupied_output = module.run();
    ASSERT_FALSE(occupied_output.path.points.empty());
    ASSERT_EQ(occupied_output.path.points.size(), upstream.path.points.size());
    for (size_t i = 0; i < occupied_output.path.points.size(); ++i) {
      EXPECT_NEAR(
        autoware_utils::calc_distance2d(
          occupied_output.path.points[i].point.pose.position,
          upstream.path.points[i].point.pose.position),
        0.0, 1e-3)
        << "occupied adjacent lane must not trigger borrowing; speed=" << adjacent_object_speed;
    }
  }

  auto narrow_objects = makeObstacleAt(upstream.path.points.at(20), 55);
  auto & narrow = narrow_objects->objects.front();
  narrow.shape.dimensions.y = 0.4;
  auto & narrow_position = narrow.kinematics.initial_pose_with_covariance.pose.position;
  narrow_position.y += 1.2;
  narrow_objects->objects.push_back(
    makeObstacleAt(adjacent_path.points.at(10), 56)->objects.front());
  planner_data->dynamic_object = narrow_objects;
  module.onExit();
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  const auto in_lane = module.run();
  ASSERT_FALSE(in_lane.path.points.empty());
  EXPECT_TRUE(
    std::all_of(in_lane.path.points.begin(), in_lane.path.points.end(), [](const auto & point) {
      return point.point.longitudinal_velocity_mps > 0.0;
    }));
  ASSERT_FALSE(in_lane.drivable_area_info.drivable_lanes.empty());
  EXPECT_TRUE(
    std::all_of(
      in_lane.drivable_area_info.drivable_lanes.begin(),
      in_lane.drivable_area_info.drivable_lanes.end(),
      [](const auto & lanes) { return lanes.left_lane.id() == lanes.right_lane.id(); }));
  EXPECT_TRUE(
    std::any_of(in_lane.path.points.begin(), in_lane.path.points.end(), [](const auto & point) {
      return point.point.pose.position.y < 1.5;
    }));

  auto objects_with_distant_rear_object = makeObstacleAt(upstream.path.points.at(20), 51);
  auto rear_pose = adjacent_path.points.front();
  rear_pose.point.pose.position.x -= planner_data->parameters.backward_path_length + 5.0;
  const auto distant_rear_object = makeObstacleAt(rear_pose, 54, 2.0);
  objects_with_distant_rear_object->objects.push_back(distant_rear_object->objects.front());
  planner_data->dynamic_object = objects_with_distant_rear_object;
  module.onExit();
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  const auto distant_rear_output = module.run();
  EXPECT_TRUE(
    std::all_of(
      distant_rear_output.path.points.begin(), distant_rear_output.path.points.end(),
      [](const auto & point) { return point.point.longitudinal_velocity_mps > 0.0; }));
}

TEST_F(SimpleAvoidanceSceneTest, CommittedAvoidanceStopsAfterUnresolvedTargetLoss)
{
  rclcpp::Node node{"simple_avoidance_committed_target_loss_test"};
  auto parameters = makeParameters();
  parameters->target_lost_time_threshold = 0.0;
  parameters->lateral_execution_threshold = 0.1;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto planner_data = std::make_shared<PlannerData>();
  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  planner_data->self_odometry = odometry;
  planner_data->dynamic_object = makeStaticObstacle();
  planner_data->parameters.vehicle_width = 1.0;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;
  module.setData(planner_data);

  const auto initial_upstream = makeStraightOutput(61);
  module.setPreviousModuleOutput(initial_upstream);
  module.onEntry();
  module.updateCurrentState();
  ASSERT_EQ(module.getCurrentStatus(), ModuleStatus::RUNNING);
  ASSERT_FALSE(module.run().path.points.empty());

  const auto lateral_offset_near = [](const BehaviorModuleOutput & output, const double x) {
    const auto closest = std::min_element(
      output.path.points.begin(), output.path.points.end(),
      [x](const auto & left, const auto & right) {
        return std::abs(left.point.pose.position.x - x) < std::abs(right.point.pose.position.x - x);
      });
    return closest->point.pose.position.y;
  };
  const auto is_driving_path = [](const BehaviorModuleOutput & output) {
    return !output.path.points.empty() &&
           std::all_of(output.path.points.begin(), output.path.points.end(), [](const auto & p) {
             return p.point.longitudinal_velocity_mps > 0.0;
           });
  };
  planner_data->dynamic_object =
    std::make_shared<autoware_perception_msgs::msg::PredictedObjects>();
  module.setPreviousModuleOutput(initial_upstream);
  const auto cancelled_candidate_output = module.run();
  ASSERT_TRUE(is_driving_path(cancelled_candidate_output));
  EXPECT_NEAR(lateral_offset_near(cancelled_candidate_output, 16.0), 0.0, 1.0e-6);

  planner_data->dynamic_object = makeStaticObstacle();
  module.setPreviousModuleOutput(initial_upstream);
  ASSERT_FALSE(module.run().path.points.empty());

  odometry->pose.pose.position.x = 6.0;
  module.setPreviousModuleOutput(initial_upstream);
  ASSERT_FALSE(module.run().path.points.empty());

  // The same target is now too close to create a fresh avoidance maneuver. Once committed, the
  // module must keep the continuous avoidance path instead of inserting a new stop.
  odometry->pose.pose.position.x = 16.0;
  odometry->pose.pose.position.y = 0.5;
  module.setPreviousModuleOutput(initial_upstream);
  const auto close_target_output = module.run();
  ASSERT_TRUE(is_driving_path(close_target_output));

  planner_data->dynamic_object =
    std::make_shared<autoware_perception_msgs::msg::PredictedObjects>();
  module.setPreviousModuleOutput(initial_upstream);
  const auto lost_target_output = module.run();
  ASSERT_FALSE(lost_target_output.path.points.empty());
  // O2: when target disappears while ego is laterally offset in COMMITTED, transition to
  // RETURNING and keep driving smoothly back to center instead of deadlocking at 0 m/s.
  EXPECT_GT(lost_target_output.path.points.back().point.longitudinal_velocity_mps, 0.0);
  module.updateCurrentState();
  EXPECT_EQ(module.getCurrentStatus(), ModuleStatus::RUNNING);
}

TEST_F(SimpleAvoidanceSceneTest, PassedTargetKeepsRunningWhileVehicleIsOffset)
{
  rclcpp::Node node{"simple_avoidance_passed_target_test"};
  auto parameters = makeParameters();
  parameters->target_lost_time_threshold = 1.0;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto planner_data = std::make_shared<PlannerData>();
  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  planner_data->self_odometry = odometry;
  planner_data->dynamic_object = makeStaticObstacle(25.0, 61);
  planner_data->parameters.vehicle_width = 1.0;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;
  module.setData(planner_data);

  const auto upstream = makeStraightOutput(61);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  ASSERT_FALSE(module.run().path.points.empty());
  module.updateCurrentState();
  ASSERT_EQ(module.getCurrentStatus(), ModuleStatus::RUNNING);

  odometry->pose.pose.position.x = 6.0;
  module.setPreviousModuleOutput(upstream);
  ASSERT_FALSE(module.run().path.points.empty());

  // Commit the avoidance maneuver before moving past the target.
  odometry->pose.pose.position.x = 16.0;
  odometry->pose.pose.position.y = 0.5;
  module.setPreviousModuleOutput(upstream);
  ASSERT_FALSE(module.run().path.points.empty());

  // Keep the obstacle in the perception message, but place it behind the ego so the active
  // target is classified as passed rather than lost.
  odometry->pose.pose.position.x = 35.0;
  module.setPreviousModuleOutput(upstream);
  const auto passed_output = module.run();
  ASSERT_FALSE(passed_output.path.points.empty());
  module.updateCurrentState();
  EXPECT_EQ(module.getCurrentStatus(), ModuleStatus::RUNNING);
}

TEST_F(SimpleAvoidanceSceneTest, NewObstacleDelaysCommittedReturn)
{
  rclcpp::Node node{"simple_avoidance_returning_new_target_test"};
  auto parameters = makeParameters();
  parameters->target_lost_time_threshold = 0.0;
  parameters->lateral_execution_threshold = 0.1;
  parameters->commitment_distance_before_shift_start = 2.0;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  auto planner_data = makeBoundaryTestPlannerData(odometry);
  planner_data->dynamic_object = makeStaticObstacle(20.0, 31);
  module.setData(planner_data);

  const auto upstream = makeStraightOutput(101);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  ASSERT_FALSE(module.run().path.points.empty());
  module.updateCurrentState();
  ASSERT_EQ(module.getCurrentStatus(), ModuleStatus::RUNNING);

  // Enter the commitment window while the first target is still present.
  odometry->pose.pose.position.x = 8.0;
  module.setPreviousModuleOutput(upstream);
  ASSERT_FALSE(module.run().path.points.empty());

  auto observations = makeStaticObstacle(20.0, 31);
  observations->objects.push_back(makeStaticObstacle(34.0, 32)->objects.front());
  planner_data->dynamic_object = observations;
  odometry->pose.pose.position.x = 19.0;
  odometry->pose.pose.position.y = -0.9;
  module.setPreviousModuleOutput(upstream);
  const auto output = module.run();
  ASSERT_FALSE(output.path.points.empty());

  const auto nearest_at = [&](const double x) -> const auto & {
    return *std::min_element(
      output.path.points.begin(), output.path.points.end(), [x](const auto & a, const auto & b) {
        return std::abs(a.point.pose.position.x - x) < std::abs(b.point.pose.position.x - x);
      });
  };
  EXPECT_LT(nearest_at(34.0).point.pose.position.y, -0.5);
  EXPECT_GT(nearest_at(34.0).point.longitudinal_velocity_mps, 0.0);
  EXPECT_NEAR(nearest_at(55.0).point.pose.position.y, 0.0, 1e-3);
  module.updateCurrentState();
  EXPECT_EQ(module.getCurrentStatus(), ModuleStatus::RUNNING);
}

TEST_F(SimpleAvoidanceSceneTest, NewObstacleDuringReturnBlendsToBorrowedOffset)
{
  rclcpp::Node node{"simple_avoidance_extend_return_test"};
  auto parameters = makeParameters();
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  auto planner_data = makeBoundaryTestPlannerData(odometry);
  planner_data->parameters.vehicle_info.max_steer_angle_rad = 1.0;
  planner_data->dynamic_object = makeStaticObstacle(20.0, 31);
  module.setData(planner_data);
  const auto upstream = makeStraightOutput(101);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  ASSERT_FALSE(module.run().path.points.empty());

  odometry->pose.pose.position.x = 8.0;
  const auto original = module.run();
  ASSERT_FALSE(original.path.points.empty());
  const auto nearest_at = [](const auto & path, const double x) -> const auto & {
    return *std::min_element(
      path.points.begin(), path.points.end(), [x](const auto & a, const auto & b) {
        return std::abs(a.point.pose.position.x - x) < std::abs(b.point.pose.position.x - x);
      });
  };

  // Use the saved return curvature at the measured pose instead of assuming
  // the vehicle remains parallel to the reference during return.
  odometry->pose.pose = nearest_at(original.path, 27.0).point.pose;
  ASSERT_GT(odometry->pose.pose.position.y, -0.9);
  ASSERT_LT(odometry->pose.pose.position.y, -0.5);

  constexpr double blocker_x = 38.0;
  EXPECT_NEAR(nearest_at(original.path, blocker_x).point.pose.position.y, 0.0, 1e-3);
  auto observations = makeStaticObstacle(20.0, 31);
  auto blocker = makeStaticObstacle(blocker_x, 32)->objects.front();
  blocker.shape.dimensions.y -= 0.2;
  observations->objects.push_back(std::move(blocker));
  planner_data->dynamic_object = observations;
  const auto measured = odometry->pose.pose;
  const auto extended = module.run();
  ASSERT_FALSE(extended.path.points.empty());
  const auto & anchor = nearest_at(extended.path, measured.position.x).point.pose;
  EXPECT_NEAR(anchor.position.y, measured.position.y, 1e-6);
  EXPECT_NEAR(tf2::getYaw(anchor.orientation), tf2::getYaw(measured.orientation), 1e-6);
  EXPECT_LT(nearest_at(extended.path, blocker_x).point.pose.position.y, -0.5);
  EXPECT_GT(nearest_at(extended.path, blocker_x).point.longitudinal_velocity_mps, 0.30F);
  EXPECT_NEAR(nearest_at(extended.path, 55.0).point.pose.position.y, 0.0, 1e-3);

  odometry->pose.pose.position.y -= 0.15;
  odometry->pose.pose.orientation = geometry_msgs::msg::Quaternion{};
  odometry->pose.pose.orientation.w = 1.0;
  const auto clear_tracking_offset = module.run();
  ASSERT_FALSE(clear_tracking_offset.path.points.empty());
  EXPECT_GT(
    nearest_at(clear_tracking_offset.path, blocker_x).point.longitudinal_velocity_mps, 0.30F);

  odometry->pose.pose = nearest_at(extended.path, blocker_x).point.pose;
  module.updateData();
  const auto continued = module.run();
  ASSERT_FALSE(continued.path.points.empty());
  EXPECT_NEAR(
    nearest_at(continued.path, blocker_x).point.pose.position.y, odometry->pose.pose.position.y,
    1e-6);
  EXPECT_GT(nearest_at(continued.path, blocker_x).point.longitudinal_velocity_mps, 0.30F);

  observations->objects.push_back(makeStaticObstacle(blocker_x, 33)->objects.front());
  observations->objects.back().shape.dimensions.y = 20.0;
  const auto blocked = module.run();
  ASSERT_FALSE(blocked.path.points.empty());
  EXPECT_DOUBLE_EQ(blocked.path.points.back().point.longitudinal_velocity_mps, 0.0);
  observations->objects.pop_back();
  const auto unblocked = module.run();
  ASSERT_FALSE(unblocked.path.points.empty());
  EXPECT_GT(nearest_at(unblocked.path, blocker_x).point.longitudinal_velocity_mps, 0.30F);

  odometry->pose.pose.position.y += 0.15;
  const auto slight_offset_output = module.run();
  ASSERT_FALSE(slight_offset_output.path.points.empty());
  EXPECT_GT(slight_offset_output.path.points.back().point.longitudinal_velocity_mps, 0.0);
}

TEST_F(SimpleAvoidanceSceneTest, AvoidanceStartCommitmentWindowPreventsLateStop)
{
  rclcpp::Node node{"simple_avoidance_commitment_window_test"};
  auto parameters = makeParameters();
  parameters->lateral_margin = 0.5;
  parameters->max_shift_length = 3.0;
  parameters->avoidance_start_distance_before_object_front = 10.0;
  parameters->min_shifting_distance = 5.0;
  parameters->shifting_lateral_jerk = 0.8;
  parameters->min_shifting_speed = 1.2;
  parameters->lateral_execution_threshold = 0.2;
  parameters->commitment_distance_before_shift_start = 2.0;

  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  auto planner_data = std::make_shared<PlannerData>();
  planner_data->self_odometry = odometry;
  planner_data->dynamic_object = makeStaticObstacle(34.62, 35);
  planner_data->parameters.vehicle_width = 1.0;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;
  module.setData(planner_data);

  const auto upstream_output = makeStraightOutput(101);
  module.setPreviousModuleOutput(upstream_output);
  module.onEntry();
  const auto initial_output = module.run();
  ASSERT_FALSE(initial_output.path.points.empty());

  const auto has_stop = [](const BehaviorModuleOutput & output) {
    return std::any_of(output.path.points.begin(), output.path.points.end(), [](const auto & p) {
      return p.point.longitudinal_velocity_mps == 0.0;
    });
  };

  // This corresponds to the 35m runtime trace at target_lon ~= 11.62m and
  // dist_to_avoid_start ~= 1.12m. The candidate must be committed before the
  // discrete shift-line start index is reached.
  odometry->twist.twist.linear.x = 2.0;
  odometry->pose.pose.position.x = 23.0;
  module.setPreviousModuleOutput(upstream_output);
  const auto near_start_output = module.run();
  ASSERT_FALSE(near_start_output.path.points.empty());
  EXPECT_FALSE(has_stop(near_start_output));

  // At target_lon ~= 10.39m, the continuously computed start point is just
  // behind ego. A committed maneuver must keep the previously generated path
  // instead of converting it into a safety stop.
  odometry->pose.pose.position.x = 24.23;
  module.setPreviousModuleOutput(upstream_output);
  const auto boundary_output = module.run();
  ASSERT_FALSE(boundary_output.path.points.empty());
  EXPECT_FALSE(has_stop(boundary_output));
}

TEST_F(SimpleAvoidanceSceneTest, NewTargetReplanDoesNotReuseStaleBaseOffsetAtEgo)
{
  rclcpp::Node node{"simple_avoidance_stale_base_offset_test"};
  auto parameters = makeParameters();
  parameters->target_lost_time_threshold = 0.0;
  parameters->lateral_execution_threshold = 0.1;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto planner_data = std::make_shared<PlannerData>();
  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  planner_data->self_odometry = odometry;
  planner_data->dynamic_object = makeStaticObstacle(40.0, 1);
  planner_data->parameters.vehicle_width = 1.0;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;
  module.setData(planner_data);

  const auto upstream_output = makeStraightOutput(81);
  module.setPreviousModuleOutput(upstream_output);
  module.onEntry();
  ASSERT_FALSE(module.run().path.points.empty());

  // Move beyond the first avoidance shift. PathShifter folds its planned end shift into
  // base_offset, although odometry and the freshly supplied upstream path are still centered.
  odometry->pose.pose.position.x = 16.0;
  module.setPreviousModuleOutput(upstream_output);
  ASSERT_FALSE(module.run().path.points.empty());

  // A different, feasible target triggers a replan while the old planned base offset is stale.
  planner_data->dynamic_object = makeStaticObstacle(41.0, 2, 1.0);
  module.setPreviousModuleOutput(upstream_output);
  const auto replanned_output = module.run();
  ASSERT_FALSE(replanned_output.path.points.empty());

  const auto closest = std::min_element(
    replanned_output.path.points.begin(), replanned_output.path.points.end(),
    [&odometry](const auto & left, const auto & right) {
      const double ego_x = odometry->pose.pose.position.x;
      return std::abs(left.point.pose.position.x - ego_x) <
             std::abs(right.point.pose.position.x - ego_x);
    });
  ASSERT_NE(closest, replanned_output.path.points.end());
  EXPECT_LT(std::abs(closest->point.pose.position.y - odometry->pose.pose.position.y), 0.5)
    << "new-target replan must be anchored to measured ego pose, not the old planned base offset";

  const auto upstream_closest = std::min_element(
    upstream_output.path.points.begin(), upstream_output.path.points.end(),
    [&odometry](const auto & left, const auto & right) {
      const double ego_x = odometry->pose.pose.position.x;
      return std::abs(left.point.pose.position.x - ego_x) <
             std::abs(right.point.pose.position.x - ego_x);
    });
  ASSERT_NE(upstream_closest, upstream_output.path.points.end());
  EXPECT_LT(std::abs(closest->point.pose.position.y - upstream_closest->point.pose.position.y), 0.5)
    << "new-target replan must remain continuous with the last valid upstream path at ego";
}

TEST_F(SimpleAvoidanceSceneTest, AvoidanceStartTracksObjectFrontForDifferentDistances)
{
  const auto first_shift_x = [](const BehaviorModuleOutput & output) {
    const auto shifted = std::find_if(
      output.path.points.begin(), output.path.points.end(),
      [](const auto & point) { return std::abs(point.point.pose.position.y) > 1.0e-4; });
    return shifted == output.path.points.end() ? -1.0 : shifted->point.pose.position.x;
  };

  for (const double obstacle_x : {20.0, 40.0, 60.0}) {
    rclcpp::Node node{
      "simple_avoidance_front_relative_start_" + std::to_string(static_cast<int>(obstacle_x))};
    auto parameters = makeParameters();
    auto trailer_store = std::make_shared<TrailerConfigurationStore>();
    const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
    std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
      marker_interfaces;
    SimpleAvoidanceModule module{
      "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
      marker_interfaces,  nullptr};

    auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
    odometry->pose.pose.orientation.w = 1.0;
    odometry->twist.twist.linear.x = 1.0;
    auto planner_data = std::make_shared<PlannerData>();
    planner_data->self_odometry = odometry;
    planner_data->dynamic_object = makeStaticObstacle(obstacle_x, 10);
    planner_data->parameters.vehicle_width = 1.0;
    planner_data->parameters.backward_path_length = 10.0;
    planner_data->parameters.forward_path_length = 100.0;
    planner_data->parameters.input_path_interval = 1.0;
    planner_data->parameters.ego_nearest_dist_threshold = 3.0;
    planner_data->parameters.ego_nearest_yaw_threshold = 1.57;
    module.setData(planner_data);

    module.setPreviousModuleOutput(makeStraightOutput(101));
    module.onEntry();
    const auto output = module.run();

    ASSERT_FALSE(output.path.points.empty());
    const double actual_start_x = first_shift_x(output);
    ASSERT_GT(actual_start_x, 0.0);
    // The obstacle front is obstacle_x - 0.5 and the configured minimum is
    // max(10.0, 10.0 + 0.4) = 10.4m. The path is sampled at approximately 1m.
    EXPECT_NEAR(actual_start_x, obstacle_x - 0.5 - 10.4, 2.0);
  }
}

TEST_F(SimpleAvoidanceSceneTest, InfeasibleNearestObstacleRemainsActiveTarget)
{
  rclcpp::Node node{"simple_avoidance_skips_infeasible_nearest_target"};
  auto parameters = makeParameters();
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  auto planner_data = std::make_shared<PlannerData>();
  planner_data->self_odometry = odometry;
  auto objects = makeStaticObstacle(10.0, 20);
  const auto farther_object = makeStaticObstacle(40.0, 21);
  objects->objects.push_back(farther_object->objects.front());
  planner_data->dynamic_object = objects;
  planner_data->parameters.vehicle_width = 1.0;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;
  module.setData(planner_data);

  module.setPreviousModuleOutput(makeStraightOutput(81));
  module.onEntry();
  const auto output = module.run();

  ASSERT_FALSE(output.path.points.empty());
  const auto shifted = std::find_if(
    output.path.points.begin(), output.path.points.end(),
    [](const auto & point) { return std::abs(point.point.pose.position.y) > 0.01; });
  EXPECT_EQ(shifted, output.path.points.end())
    << "the farther feasible obstacle must not replace the nearest active target";
}

TEST_F(SimpleAvoidanceSceneTest, CandidateCrossingLaneBoundaryPassesThroughWithoutShift)
{
  rclcpp::Node node{"simple_avoidance_lane_boundary_test"};
  auto parameters = makeParameters();
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  auto planner_data = makeBoundaryTestPlannerData(odometry);
  planner_data->self_acceleration =
    std::make_shared<geometry_msgs::msg::AccelWithCovarianceStamped>();
  planner_data->parameters.min_acc = -1.0;
  module.setData(planner_data);

  auto upstream_output = makeStraightOutput(61);
  addStraightLaneBounds(upstream_output, 0.75);
  module.setPreviousModuleOutput(upstream_output);
  module.onEntry();

  const auto output = module.run();

  ASSERT_FALSE(output.path.points.empty());
  EXPECT_TRUE(
    std::all_of(
      output.path.points.begin(), output.path.points.end(),
      [](const auto & p) { return std::abs(p.point.pose.position.y) < 0.01; }))
    << "a boundary-related infeasible candidate must pass through without shifting outside lane";
}

TEST_F(SimpleAvoidanceSceneTest, CandidateWithIncompleteBoundaryPassesThrough)
{
  rclcpp::Node node{"simple_avoidance_single_lane_boundary_test"};
  auto parameters = makeParameters();
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  auto planner_data = makeBoundaryTestPlannerData(odometry);
  module.setData(planner_data);

  auto upstream_output = makeStraightOutput(61);
  addStraightLaneBounds(upstream_output, 0.75);
  upstream_output.path.left_bound.clear();
  upstream_output.reference_path = upstream_output.path;
  module.setPreviousModuleOutput(upstream_output);
  module.onEntry();

  const auto output = module.run();

  ASSERT_FALSE(output.path.points.empty());
  EXPECT_TRUE(
    std::all_of(
      output.path.points.begin(), output.path.points.end(),
      [](const auto & p) { return p.point.longitudinal_velocity_mps > 0.0; }))
    << "incomplete boundary data must not trigger an active stop";
}

TEST_F(SimpleAvoidanceSceneTest, CandidateWithoutAnyBoundaryPassesThrough)
{
  rclcpp::Node node{"simple_avoidance_missing_boundary_test"};
  auto parameters = makeParameters();
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  auto planner_data = makeBoundaryTestPlannerData(odometry);
  module.setData(planner_data);

  auto upstream_output = makeStraightOutput(61);
  upstream_output.path.left_bound.clear();
  upstream_output.path.right_bound.clear();
  upstream_output.reference_path = upstream_output.path;
  module.setPreviousModuleOutput(upstream_output);
  module.onEntry();

  const auto output = module.run();

  ASSERT_FALSE(output.path.points.empty());
  EXPECT_TRUE(
    std::all_of(
      output.path.points.begin(), output.path.points.end(),
      [](const auto & p) { return p.point.longitudinal_velocity_mps > 0.0; }))
    << "missing boundary data must not trigger an active stop";
}

TEST_F(SimpleAvoidanceSceneTest, CommittedInvalidatedPathRequestsStop)
{
  rclcpp::Node node{"simple_avoidance_committed_lane_boundary_test"};
  auto parameters = makeParameters();
  parameters->target_lost_time_threshold = 0.0;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  auto planner_data = makeBoundaryTestPlannerData(odometry);
  module.setData(planner_data);

  auto wide_lane_output = makeStraightOutput(61);
  addStraightLaneBounds(wide_lane_output, 2.0);
  module.setPreviousModuleOutput(wide_lane_output);
  module.onEntry();
  ASSERT_FALSE(module.run().path.points.empty());

  odometry->pose.pose.position.x = 6.0;
  module.setPreviousModuleOutput(wide_lane_output);
  ASSERT_FALSE(module.run().path.points.empty());

  odometry->pose.pose.position.x = 16.0;
  module.setPreviousModuleOutput(wide_lane_output);
  ASSERT_FALSE(module.run().path.points.empty());

  auto narrow_lane_output = makeStraightOutput(61);
  addStraightLaneBounds(narrow_lane_output, 0.75);
  module.setPreviousModuleOutput(narrow_lane_output);
  const auto output = module.run();

  ASSERT_FALSE(output.path.points.empty());
  EXPECT_DOUBLE_EQ(output.path.points.back().point.longitudinal_velocity_mps, 0.0);
  EXPECT_TRUE(
    std::any_of(
      output.path.points.begin(), output.path.points.end(),
      [](const auto & p) { return std::abs(p.point.pose.position.y) > 0.1; }))
    << "braking must keep the committed path instead of jumping onto the centreline";
  module.updateCurrentState();
  EXPECT_EQ(module.getCurrentStatus(), ModuleStatus::RUNNING);
}

TEST_F(SimpleAvoidanceSceneTest, TargetLossInSourceLaneResetsToIdleWithoutDeadlock)
{
  // U1: Reproduces 14:23 deadlock — target disappears after commitment while ego is still in
  // source lane (|actual_offset| <= lateral_execution_threshold). Must reset to IDLE and cruise.
  rclcpp::Node node{"simple_avoidance_u1_target_loss_in_lane"};
  auto parameters = makeParameters();
  parameters->target_lost_time_threshold = 0.0;
  parameters->lateral_execution_threshold = 0.2;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  auto planner_data = makeBoundaryTestPlannerData(odometry);
  planner_data->dynamic_object = makeStaticObstacle(25.0, 71);
  module.setData(planner_data);

  const auto upstream = makeStraightOutput(61);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  ASSERT_FALSE(module.run().path.points.empty());
  module.updateCurrentState();
  ASSERT_EQ(module.getCurrentStatus(), ModuleStatus::RUNNING);

  // Enter commitment window while still on centerline (y = 0.0)
  odometry->pose.pose.position.x = 12.0;
  odometry->pose.pose.position.y = 0.0;
  module.setPreviousModuleOutput(upstream);
  ASSERT_FALSE(module.run().path.points.empty());

  // Target vanishes completely
  planner_data->dynamic_object =
    std::make_shared<autoware_perception_msgs::msg::PredictedObjects>();
  module.setPreviousModuleOutput(upstream);
  const auto output = module.run();
  ASSERT_FALSE(output.path.points.empty());
  EXPECT_GT(output.path.points.back().point.longitudinal_velocity_mps, 0.0);
  module.updateCurrentState();
  EXPECT_EQ(module.getCurrentStatus(), ModuleStatus::SUCCESS);
}

TEST_F(SimpleAvoidanceSceneTest, CommittedLateralJumpAndTrackingErrorRealignWithoutStop)
{
  // U3 & U4: Reproduces 14:43 continuity jump & large lateral tracking error in COMMITTED.
  // Must realign from measured ego offset and continue driving instead of deadlocking at 0 m/s.
  rclcpp::Node node{"simple_avoidance_u3_u4_realign"};
  auto parameters = makeParameters();
  parameters->target_lost_time_threshold = 2.0;
  parameters->lateral_execution_threshold = 0.2;
  parameters->lateral_tracking_error_threshold = 0.4;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  auto planner_data = makeBoundaryTestPlannerData(odometry);
  planner_data->dynamic_object = makeStaticObstacle(25.0, 72);
  module.setData(planner_data);

  auto upstream = makeStraightOutput(81);
  addStraightLaneBounds(upstream, 3.0);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  ASSERT_FALSE(module.run().path.points.empty());

  // Commit and advance past shift_out end with a large measured lateral tracking discrepancy
  odometry->pose.pose.position.x = 14.0;
  module.setPreviousModuleOutput(upstream);
  ASSERT_FALSE(module.run().path.points.empty());

  odometry->pose.pose.position.x = 22.0;
  odometry->pose.pose.position.y = -1.6;
  module.setPreviousModuleOutput(upstream);
  const auto output = module.run();
  ASSERT_FALSE(output.path.points.empty());
  EXPECT_GT(output.path.points.back().point.longitudinal_velocity_mps, 0.0);
}

TEST_F(SimpleAvoidanceSceneTest, RelaxedYawToleranceAllowsCompletionExit)
{
  // U6: After passing target and returning near center with 10 deg yaw error, module exits.
  rclcpp::Node node{"simple_avoidance_u6_relaxed_yaw"};
  auto parameters = makeParameters();
  parameters->lateral_execution_threshold = 0.2;
  parameters->completion_stable_count = 1;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  auto planner_data = makeBoundaryTestPlannerData(odometry);
  planner_data->dynamic_object = makeStaticObstacle(20.0, 73);
  module.setData(planner_data);

  auto upstream = makeStraightOutput(81);
  addStraightLaneBounds(upstream, 3.0);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  ASSERT_FALSE(module.run().path.points.empty());
  module.updateCurrentState();
  ASSERT_EQ(module.getCurrentStatus(), ModuleStatus::RUNNING);

  odometry->pose.pose.position.x = 10.0;
  module.setPreviousModuleOutput(upstream);
  ASSERT_FALSE(module.run().path.points.empty());

  // Move past obstacle and return end, near centerline with 10 degrees yaw error
  odometry->pose.pose.position.x = 45.0;
  odometry->pose.pose.position.y = 0.15;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, 10.0 * M_PI / 180.0);
  odometry->pose.pose.orientation = tf2::toMsg(q);
  module.setPreviousModuleOutput(upstream);
  ASSERT_FALSE(module.run().path.points.empty());
  module.updateCurrentState();
  EXPECT_EQ(module.getCurrentStatus(), ModuleStatus::SUCCESS);
}

TEST_F(SimpleAvoidanceSceneTest, TargetLossWhileLaterallyOffsetHoldsGeometryUntilPassed)
{
  // v4 U2: When ego is already laterally offset in COMMITTED and the target disappears past
  // target_lost_time_threshold, keep the last known target geometry until ego passes it instead
  // of stopping or returning immediately into a missed static obstacle.
  rclcpp::Node node{"simple_avoidance_v4_u2_offset_target_loss"};
  auto parameters = makeParameters();
  parameters->target_lost_time_threshold = 0.0;
  parameters->lateral_execution_threshold = 0.2;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  auto planner_data = makeBoundaryTestPlannerData(odometry);
  planner_data->dynamic_object = makeStaticObstacle(25.0, 81);
  module.setData(planner_data);

  auto upstream = makeStraightOutput(81);
  addStraightLaneBounds(upstream, 3.0);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  ASSERT_FALSE(module.run().path.points.empty());

  // Enter COMMITTED and move laterally onto the avoidance offset before the target
  odometry->pose.pose.position.x = 12.0;
  odometry->pose.pose.position.y = 0.0;
  module.setPreviousModuleOutput(upstream);
  ASSERT_FALSE(module.run().path.points.empty());

  odometry->pose.pose.position.x = 19.0;
  odometry->pose.pose.position.y = -1.4;
  module.setPreviousModuleOutput(upstream);
  ASSERT_FALSE(module.run().path.points.empty());

  // Target vanishes while ego is still before x = 25.0 m
  planner_data->dynamic_object =
    std::make_shared<autoware_perception_msgs::msg::PredictedObjects>();
  module.setPreviousModuleOutput(upstream);
  const auto output = module.run();
  ASSERT_FALSE(output.path.points.empty());
  EXPECT_GT(output.path.points.back().point.longitudinal_velocity_mps, 0.0);

  const auto closest_at_target = std::min_element(
    output.path.points.begin(), output.path.points.end(),
    [](const auto & a, const auto & b) {
      return std::abs(a.point.pose.position.x - 25.0) < std::abs(b.point.pose.position.x - 25.0);
    });
  ASSERT_NE(closest_at_target, output.path.points.end());
  EXPECT_GT(std::abs(closest_at_target->point.pose.position.y), 0.5)
    << "must keep avoidance offset past last known target position instead of returning early";
}

TEST_F(SimpleAvoidanceSceneTest, RealignWhileOffsetBeforeLongTruckHoldsOffsetAndHandlesShortBack)
{
  // v4 U3: Reproduces 14:43 — ego is already laterally offset right in front of a 10 m truck and
  // triggers realignment (including ego_idx == 0). Must hold offset past the truck and return
  // afterward rather than falling back to an immediate return into the truck.
  rclcpp::Node node{"simple_avoidance_v4_u3_hold_and_return"};
  auto parameters = makeParameters();
  parameters->target_lost_time_threshold = 2.0;
  parameters->lateral_execution_threshold = 0.2;
  parameters->lateral_tracking_error_threshold = 0.4;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose.orientation.w = 1.0;
  odometry->twist.twist.linear.x = 1.0;
  auto planner_data = makeBoundaryTestPlannerData(odometry);

  auto truck = makeStaticObstacle(30.0, 82);
  truck->objects.front().shape.dimensions.x = 10.0;
  truck->objects.front().shape.dimensions.y = 2.0;
  truck->objects.front().kinematics.initial_pose_with_covariance.pose.position.y = 0.5;
  planner_data->dynamic_object = truck;
  module.setData(planner_data);

  auto upstream = makeStraightOutput(81);
  addStraightLaneBounds(upstream, 4.0);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  ASSERT_FALSE(module.run().path.points.empty());

  // Commit before truck
  odometry->pose.pose.position.x = 12.0;
  module.setPreviousModuleOutput(upstream);
  ASSERT_FALSE(module.run().path.points.empty());

  // Advance to 2 m before truck front edge (x = 23.0, truck spans [25, 35]) with large lateral
  // offset (-2.2 m) and a cropped upstream path starting at ego (ego_idx == 0).
  odometry->pose.pose.position.x = 23.0;
  odometry->pose.pose.position.y = -2.2;
  auto cropped = upstream;
  cropped.path.points.erase(cropped.path.points.begin(), cropped.path.points.begin() + 23);
  cropped.reference_path = cropped.path;
  module.setPreviousModuleOutput(cropped);
  const auto output = module.run();
  ASSERT_FALSE(output.path.points.empty());
  EXPECT_GT(output.path.points.back().point.longitudinal_velocity_mps, 0.0);

  // Along the truck body [25, 35], path must stay laterally clear (< -1.5 m)
  for (const auto & pt : output.path.points) {
    if (pt.point.pose.position.x >= 25.0 && pt.point.pose.position.x <= 35.0) {
      EXPECT_LT(pt.point.pose.position.y, -1.5)
        << "path returned into truck body at x=" << pt.point.pose.position.x;
    }
  }
}

TEST_F(SimpleAvoidanceSceneTest, AdjacentLaneRearAndOffPathStaticObjectsDoNotBlockBorrowing)
{
  // v4 U5: Reproduces 14:41 false stops — a static object behind ego or off the swept path in the
  // adjacent lane must not block borrowing, whereas a moving vehicle ahead still triggers stop.
  rclcpp::Node node{"simple_avoidance_v4_u5_adjacent_filter"};
  auto parameters = makeParameters();
  parameters->min_shifting_distance = 5.0;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  const auto route = loadLaneChangeRoute();
  auto planner_data = std::make_shared<PlannerData>();
  planner_data->route_handler = makeRouteHandler(route);
  planner_data->prev_route_id = route.uuid;
  planner_data->parameters.vehicle_info = autoware::vehicle_info_utils::createVehicleInfo(
    0.3, 0.2, 2.5, 1.4, 0.5, 0.5, 0.2, 0.2, 1.5, 0.5);
  planner_data->parameters.vehicle_width = planner_data->parameters.vehicle_info.vehicle_width_m;
  planner_data->parameters.base_link2front =
    planner_data->parameters.vehicle_info.max_longitudinal_offset_m;
  planner_data->parameters.base_link2rear =
    -planner_data->parameters.vehicle_info.min_longitudinal_offset_m;
  planner_data->parameters.wheel_base = planner_data->parameters.vehicle_info.wheel_base_m;
  planner_data->parameters.front_overhang = planner_data->parameters.vehicle_info.front_overhang_m;
  planner_data->parameters.rear_overhang = planner_data->parameters.vehicle_info.rear_overhang_m;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;

  const auto start_pose = autoware::test_utils::createPose(-50.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  lanelet::ConstLanelet source_lane;
  ASSERT_TRUE(planner_data->route_handler->getClosestLaneletWithinRoute(start_pose, &source_lane));
  const auto source_lanes = planner_data->route_handler->getLaneletSequence(
    source_lane, start_pose, planner_data->parameters.backward_path_length,
    planner_data->parameters.forward_path_length);
  const auto right_lane = planner_data->route_handler->getRightLanelet(source_lane, false, false);
  ASSERT_TRUE(right_lane.has_value());

  BehaviorModuleOutput upstream;
  upstream.path = planner_data->route_handler->getCenterLinePath(
    source_lanes, 0.0, std::numeric_limits<double>::max());
  ASSERT_GT(upstream.path.points.size(), 35U);
  upstream.path.points.resize(35);
  for (auto & point : upstream.path.points) {
    point.point.longitudinal_velocity_mps = 1.0;
  }
  upstream.reference_path = upstream.path;

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose = upstream.path.points.at(5).point.pose;
  odometry->twist.twist.linear.x = 1.0;
  planner_data->self_odometry = odometry;

  const auto adjacent_lanes = planner_data->route_handler->getLaneletSequence(
    *right_lane, start_pose, planner_data->parameters.backward_path_length,
    planner_data->parameters.forward_path_length);
  const auto adjacent_path = planner_data->route_handler->getCenterLinePath(
    adjacent_lanes, 0.0, std::numeric_limits<double>::max());
  ASSERT_GT(adjacent_path.points.size(), 15U);

  // Place a static object in the adjacent lane behind ego (reproducing 14:41:07 3e3c at lon=-4 m)
  auto objs = makeObstacleAt(upstream.path.points.at(25), 83);
  auto rear_static = makeObstacleAt(adjacent_path.points.at(1), 84, 0.0);
  objs->objects.push_back(rear_static->objects.front());
  planner_data->dynamic_object = objs;

  module.setData(planner_data);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  const auto output = module.run();
  ASSERT_FALSE(output.path.points.empty());
  EXPECT_TRUE(
    std::all_of(output.path.points.begin(), output.path.points.end(), [](const auto & p) {
      return p.point.longitudinal_velocity_mps > 0.0;
    }))
    << "rear static object in adjacent lane must not block borrowing";
}

TEST_F(SimpleAvoidanceSceneTest, TwoStaticObstaclesMediumSpacingExtendsReturnPastSecond)
{
  // Reproduces gap_15: obs2 lies beyond end_s + return_distance_after_object, but within the
  // post-return re-avoidance margin. Both validateCandidateObjectSafety() and tryExtendReturn()
  // share the same horizon so the module extends the return past obs2 in one continuous borrow.
  rclcpp::Node node{"simple_avoidance_two_static_gap15"};
  auto parameters = makeParameters();
  parameters->min_shifting_distance = 2.0;
  parameters->shifting_lateral_jerk = 1.5;
  parameters->return_distance_after_object = 1.4;
  parameters->max_return_extension_distance = 20.0;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  const auto route = loadLaneChangeRoute();
  auto planner_data = std::make_shared<PlannerData>();
  planner_data->route_handler = makeRouteHandler(route);
  planner_data->prev_route_id = route.uuid;
  planner_data->parameters.vehicle_info = autoware::vehicle_info_utils::createVehicleInfo(
    0.2165, 0.125, 1.008, 0.835, 0.546, 0.676, 0.235, 0.235, 2.4, 1.0);
  planner_data->parameters.vehicle_width = planner_data->parameters.vehicle_info.vehicle_width_m;
  planner_data->parameters.base_link2front =
    planner_data->parameters.vehicle_info.max_longitudinal_offset_m;
  planner_data->parameters.base_link2rear =
    -planner_data->parameters.vehicle_info.min_longitudinal_offset_m;
  planner_data->parameters.wheel_base = planner_data->parameters.vehicle_info.wheel_base_m;
  planner_data->parameters.front_overhang = planner_data->parameters.vehicle_info.front_overhang_m;
  planner_data->parameters.rear_overhang = planner_data->parameters.vehicle_info.rear_overhang_m;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;

  const auto start_pose = autoware::test_utils::createPose(-50.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  lanelet::ConstLanelet source_lane;
  ASSERT_TRUE(planner_data->route_handler->getClosestLaneletWithinRoute(start_pose, &source_lane));
  const auto source_lanes = planner_data->route_handler->getLaneletSequence(
    source_lane, start_pose, planner_data->parameters.backward_path_length,
    planner_data->parameters.forward_path_length);

  BehaviorModuleOutput upstream;
  upstream.path = planner_data->route_handler->getCenterLinePath(
    source_lanes, 0.0, std::numeric_limits<double>::max());
  ASSERT_GT(upstream.path.points.size(), 65U);
  upstream.path.points.resize(65);
  for (auto & point : upstream.path.points) {
    point.point.longitudinal_velocity_mps = 2.0;
  }
  upstream.reference_path = upstream.path;

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose = upstream.path.points.at(5).point.pose;
  odometry->twist.twist.linear.x = 2.0;
  planner_data->self_odometry = odometry;

  const double source_y = upstream.path.points.at(25).point.pose.position.y;
  const double obs1_x = upstream.path.points.at(25).point.pose.position.x;
  const double obs2_x = upstream.path.points.at(40).point.pose.position.x;
  auto objs = makeObstacleAt(upstream.path.points.at(25), 91);
  auto obs2 = makeObstacleAt(upstream.path.points.at(40), 92);
  objs->objects.push_back(obs2->objects.front());
  planner_data->dynamic_object = objs;

  module.setData(planner_data);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  const auto output = module.run();
  ASSERT_FALSE(output.path.points.empty());

  double max_offset_at_obs1 = 0.0;
  double max_offset_at_obs2 = 0.0;
  for (const auto & pt : output.path.points) {
    const double dy = std::abs(pt.point.pose.position.y - source_y);
    if (std::abs(pt.point.pose.position.x - obs1_x) <= 1.0) {
      max_offset_at_obs1 = std::max(max_offset_at_obs1, dy);
    }
    if (std::abs(pt.point.pose.position.x - obs2_x) <= 1.0) {
      max_offset_at_obs2 = std::max(max_offset_at_obs2, dy);
    }
  }
  EXPECT_GT(max_offset_at_obs1, 1.0) << "must shift around first obstacle";
  EXPECT_GT(max_offset_at_obs2, 1.0) << "must extend return past second obstacle at 15m spacing";
}

TEST_F(SimpleAvoidanceSceneTest, TwoStaticObstaclesFarSpacingDoesNotRejectFirstCandidate)
{
  // Reproduces gap_20+: obs2 lies beyond end_s + post_return_margin so the first avoidance
  // candidate must not be falsely rejected by the unmodified straight tail hitting obs2.
  rclcpp::Node node{"simple_avoidance_two_static_gap20"};
  auto parameters = makeParameters();
  parameters->min_shifting_distance = 2.0;
  parameters->shifting_lateral_jerk = 1.5;
  parameters->return_distance_after_object = 1.4;
  parameters->max_return_extension_distance = 30.0;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  const std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  const auto route = loadLaneChangeRoute();
  auto planner_data = std::make_shared<PlannerData>();
  planner_data->route_handler = makeRouteHandler(route);
  planner_data->prev_route_id = route.uuid;
  planner_data->parameters.vehicle_info = autoware::vehicle_info_utils::createVehicleInfo(
    0.2165, 0.125, 1.008, 0.835, 0.546, 0.676, 0.235, 0.235, 2.4, 1.0);
  planner_data->parameters.vehicle_width = planner_data->parameters.vehicle_info.vehicle_width_m;
  planner_data->parameters.base_link2front =
    planner_data->parameters.vehicle_info.max_longitudinal_offset_m;
  planner_data->parameters.base_link2rear =
    -planner_data->parameters.vehicle_info.min_longitudinal_offset_m;
  planner_data->parameters.wheel_base = planner_data->parameters.vehicle_info.wheel_base_m;
  planner_data->parameters.front_overhang = planner_data->parameters.vehicle_info.front_overhang_m;
  planner_data->parameters.rear_overhang = planner_data->parameters.vehicle_info.rear_overhang_m;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;

  const auto start_pose = autoware::test_utils::createPose(-50.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  lanelet::ConstLanelet source_lane;
  ASSERT_TRUE(planner_data->route_handler->getClosestLaneletWithinRoute(start_pose, &source_lane));
  const auto source_lanes = planner_data->route_handler->getLaneletSequence(
    source_lane, start_pose, planner_data->parameters.backward_path_length,
    planner_data->parameters.forward_path_length);

  BehaviorModuleOutput upstream;
  upstream.path = planner_data->route_handler->getCenterLinePath(
    source_lanes, 0.0, std::numeric_limits<double>::max());
  ASSERT_GT(upstream.path.points.size(), 70U);
  upstream.path.points.resize(70);
  for (auto & point : upstream.path.points) {
    point.point.longitudinal_velocity_mps = 2.0;
  }
  upstream.reference_path = upstream.path;

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose = upstream.path.points.at(5).point.pose;
  odometry->twist.twist.linear.x = 2.0;
  planner_data->self_odometry = odometry;

  const double source_y = upstream.path.points.at(25).point.pose.position.y;
  const double obs1_x = upstream.path.points.at(25).point.pose.position.x;
  const double mid_x = upstream.path.points.at(40).point.pose.position.x;
  auto objs = makeObstacleAt(upstream.path.points.at(25), 93);
  auto obs2 = makeObstacleAt(upstream.path.points.at(47), 94);
  objs->objects.push_back(obs2->objects.front());
  planner_data->dynamic_object = objs;

  module.setData(planner_data);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  const auto output = module.run();
  ASSERT_FALSE(output.path.points.empty());

  double max_offset_at_obs1 = 0.0;
  double offset_after_return = 999.0;
  for (const auto & pt : output.path.points) {
    const double dy = std::abs(pt.point.pose.position.y - source_y);
    if (std::abs(pt.point.pose.position.x - obs1_x) <= 1.0) {
      max_offset_at_obs1 = std::max(max_offset_at_obs1, dy);
    }
    if (std::abs(pt.point.pose.position.x - mid_x) <= 1.0) {
      offset_after_return = std::min(offset_after_return, dy);
    }
  }
  EXPECT_GT(max_offset_at_obs1, 1.0) << "first avoidance candidate must not be rejected by far obs2";
  EXPECT_LT(offset_after_return, 0.2) << "first avoidance should return to source lane before far obs2";

  // Widen the collision-check window without moving the nominal return start.
  parameters->post_return_check_min_distance = 14.0;
  SimpleAvoidanceModule extended_module{
    "simple_avoidance", node, parameters, trailer_store, rtc_interfaces, marker_interfaces, nullptr};
  extended_module.setData(planner_data);
  extended_module.setPreviousModuleOutput(upstream);
  extended_module.onEntry();
  const auto extended = extended_module.run();
  ASSERT_FALSE(extended.path.points.empty());

  const double obs2_x = upstream.path.points.at(47).point.pose.position.x;
  double max_offset_at_obs2 = 0.0;
  for (const auto & point : extended.path.points) {
    const auto & position = point.point.pose.position;
    if (std::abs(position.x - obs2_x) <= 1.0) {
      max_offset_at_obs2 = std::max(max_offset_at_obs2, std::abs(position.y - source_y));
    }
  }
  EXPECT_GT(max_offset_at_obs2, 1.0);
}

TEST_F(SimpleAvoidanceSceneTest, SwitchesToNearerWiderObstacleBeforeCommit)
{
  auto node = rclcpp::Node("simple_avoidance_nearer_switch_test");
  auto parameters = makeParameters();
  parameters->lateral_margin = 0.1;
  parameters->max_shift_length = 5.0;
  parameters->max_forward_distance = 50.0;
  parameters->enable_opposite_lane_borrowing = true;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  const auto route = loadLaneChangeRoute();
  auto planner_data = std::make_shared<PlannerData>();
  planner_data->route_handler = makeRouteHandler(route);
  planner_data->prev_route_id = route.uuid;
  planner_data->parameters.vehicle_info = autoware::vehicle_info_utils::createVehicleInfo(
    0.2165, 0.125, 1.008, 0.835, 0.546, 0.676, 0.235, 0.235, 2.4, 1.0);
  planner_data->parameters.vehicle_width = planner_data->parameters.vehicle_info.vehicle_width_m;
  planner_data->parameters.base_link2front =
    planner_data->parameters.vehicle_info.max_longitudinal_offset_m;
  planner_data->parameters.base_link2rear =
    -planner_data->parameters.vehicle_info.min_longitudinal_offset_m;
  planner_data->parameters.wheel_base = planner_data->parameters.vehicle_info.wheel_base_m;
  planner_data->parameters.front_overhang = planner_data->parameters.vehicle_info.front_overhang_m;
  planner_data->parameters.rear_overhang = planner_data->parameters.vehicle_info.rear_overhang_m;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;

  const auto start_pose = autoware::test_utils::createPose(-50.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  lanelet::ConstLanelet source_lane;
  ASSERT_TRUE(planner_data->route_handler->getClosestLaneletWithinRoute(start_pose, &source_lane));
  const auto source_lanes = planner_data->route_handler->getLaneletSequence(
    source_lane, start_pose, planner_data->parameters.backward_path_length,
    planner_data->parameters.forward_path_length);

  BehaviorModuleOutput upstream;
  upstream.path = planner_data->route_handler->getCenterLinePath(
    source_lanes, 0.0, std::numeric_limits<double>::max());
  ASSERT_GT(upstream.path.points.size(), 60U);
  upstream.path.points.resize(60);
  for (auto & point : upstream.path.points) {
    point.point.longitudinal_velocity_mps = 2.0;
  }
  upstream.reference_path = upstream.path;

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose = upstream.path.points.at(5).point.pose;
  odometry->twist.twist.linear.x = 2.0;
  planner_data->self_odometry = odometry;

  const double source_y = upstream.path.points.at(30).point.pose.position.y;
  const double front_x = upstream.path.points.at(30).point.pose.position.x;

  // Frame 1: only rear narrow obstacle is perceived and locked as active_target.
  auto rear_narrow = makeObstacleAt(upstream.path.points.at(32), 101);
  rear_narrow->objects.front().shape.dimensions.x = 0.8;
  rear_narrow->objects.front().shape.dimensions.y = 0.9;
  rear_narrow->objects.front().kinematics.initial_pose_with_covariance.pose.position.y =
    source_y - 0.5;
  planner_data->dynamic_object = rear_narrow;

  module.setData(planner_data);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  const auto first_output = module.run();
  ASSERT_FALSE(first_output.path.points.empty());

  // Frame 2: nearer wider obstacle appears 2m ahead before commit.
  auto front_wide = makeObstacleAt(upstream.path.points.at(30), 102);
  front_wide->objects.front().shape.dimensions.x = 0.8;
  front_wide->objects.front().shape.dimensions.y = 2.6;
  front_wide->objects.front().kinematics.initial_pose_with_covariance.pose.position.y = source_y;
  auto both = std::make_shared<autoware_perception_msgs::msg::PredictedObjects>(*rear_narrow);
  both->objects.push_back(front_wide->objects.front());
  planner_data->dynamic_object = both;

  module.setData(planner_data);
  module.setPreviousModuleOutput(upstream);
  const auto second_output = module.run();
  ASSERT_FALSE(second_output.path.points.empty());

  double max_offset_at_front = 0.0;
  for (const auto & pt : second_output.path.points) {
    if (std::abs(pt.point.pose.position.x - front_x) <= 1.5) {
      max_offset_at_front = std::max(max_offset_at_front, std::abs(pt.point.pose.position.y - source_y));
    }
  }
  EXPECT_GT(max_offset_at_front, 1.5)
    << "must switch to nearer wider obstacle and plan sufficient lateral offset instead of pass-through";
}

TEST_F(SimpleAvoidanceSceneTest, ClipsRoadsideGiantPolygonToRoadForAvoidance)
{
  auto node = rclcpp::Node("simple_avoidance_roadside_clip_test");
  auto parameters = makeParameters();
  parameters->lateral_margin = 0.1;
  parameters->max_shift_length = 5.0;
  parameters->max_forward_distance = 50.0;
  parameters->avoidance_start_distance_before_object_front = 2.0;
  parameters->min_shifting_distance = 2.0;
  parameters->longitudinal_margin_before_object_front = 0.1;
  parameters->enable_opposite_lane_borrowing = true;
  auto trailer_store = std::make_shared<TrailerConfigurationStore>();
  std::unordered_map<std::string, std::shared_ptr<RTCInterface>> rtc_interfaces;
  std::unordered_map<std::string, std::shared_ptr<ObjectsOfInterestMarkerInterface>>
    marker_interfaces;
  SimpleAvoidanceModule module{
    "simple_avoidance", node,   parameters, trailer_store, rtc_interfaces,
    marker_interfaces,  nullptr};

  const auto route = loadLaneChangeRoute();
  auto planner_data = std::make_shared<PlannerData>();
  planner_data->route_handler = makeRouteHandler(route);
  planner_data->prev_route_id = route.uuid;
  planner_data->parameters.vehicle_info = autoware::vehicle_info_utils::createVehicleInfo(
    0.2165, 0.125, 1.008, 0.835, 0.546, 0.676, 0.235, 0.235, 2.4, 1.0);
  planner_data->parameters.vehicle_width = planner_data->parameters.vehicle_info.vehicle_width_m;
  planner_data->parameters.base_link2front =
    planner_data->parameters.vehicle_info.max_longitudinal_offset_m;
  planner_data->parameters.base_link2rear =
    -planner_data->parameters.vehicle_info.min_longitudinal_offset_m;
  planner_data->parameters.wheel_base = planner_data->parameters.vehicle_info.wheel_base_m;
  planner_data->parameters.front_overhang = planner_data->parameters.vehicle_info.front_overhang_m;
  planner_data->parameters.rear_overhang = planner_data->parameters.vehicle_info.rear_overhang_m;
  planner_data->parameters.backward_path_length = 10.0;
  planner_data->parameters.forward_path_length = 100.0;
  planner_data->parameters.input_path_interval = 1.0;
  planner_data->parameters.ego_nearest_dist_threshold = 3.0;
  planner_data->parameters.ego_nearest_yaw_threshold = 1.57;

  const auto start_pose = autoware::test_utils::createPose(-50.0, 1.75, 0.0, 0.0, 0.0, 0.0);
  lanelet::ConstLanelet source_lane;
  ASSERT_TRUE(planner_data->route_handler->getClosestLaneletWithinRoute(start_pose, &source_lane));
  const auto source_lanes = planner_data->route_handler->getLaneletSequence(
    source_lane, start_pose, planner_data->parameters.backward_path_length,
    planner_data->parameters.forward_path_length);

  BehaviorModuleOutput upstream;
  upstream.path = planner_data->route_handler->getCenterLinePath(
    source_lanes, 0.0, std::numeric_limits<double>::max());
  ASSERT_GT(upstream.path.points.size(), 60U);
  upstream.path.points.resize(60);
  for (auto & point : upstream.path.points) {
    point.point.longitudinal_velocity_mps = 2.0;
  }
  upstream.reference_path = upstream.path;

  auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
  odometry->pose.pose = upstream.path.points.at(15).point.pose;
  odometry->twist.twist.linear.x = 2.0;
  planner_data->self_odometry = odometry;

  const double ego_x = odometry->pose.pose.position.x;
  const double source_y = odometry->pose.pose.position.y;

  // Build an inverted-T 30m roadside polygon (mirroring 10:50 bag):
  // - Off-road wall/hedge spanning lon=[-10, +20]m, lat=[-6.6, -2.5]m (outside right lane edge)
  // - Small in-lane protrusion at lon=[+10.5, +12.5]m, lat=[-2.5, -0.4]m
  autoware_perception_msgs::msg::PredictedObject obj;
  obj.object_id.uuid.fill(0);
  obj.object_id.uuid[0] = 0x25;
  obj.object_id.uuid[1] = 0x96;
  autoware_perception_msgs::msg::ObjectClassification cls;
  cls.label = autoware_perception_msgs::msg::ObjectClassification::UNKNOWN;
  cls.probability = 1.0f;
  obj.classification.push_back(cls);
  obj.kinematics.initial_pose_with_covariance.pose.position.x = ego_x + 5.0;
  obj.kinematics.initial_pose_with_covariance.pose.position.y = source_y - 3.6;
  obj.kinematics.initial_pose_with_covariance.pose.orientation.w = 1.0;
  obj.shape.type = autoware_perception_msgs::msg::Shape::POLYGON;
  obj.shape.dimensions.z = 4.5;

  const std::vector<std::pair<double, double>> local_pts = {
    {-15.0, -3.0}, {15.0, -3.0}, {15.0, 1.1}, {7.5, 1.1},
    {7.5, 3.2},    {5.5, 3.2},   {5.5, 1.1},  {-15.0, 1.1},
  };
  for (const auto & [lx, ly] : local_pts) {
    geometry_msgs::msg::Point32 pt;
    pt.x = static_cast<float>(lx);
    pt.y = static_cast<float>(ly);
    pt.z = 0.0f;
    obj.shape.footprint.points.push_back(pt);
  }

  auto objs = std::make_shared<autoware_perception_msgs::msg::PredictedObjects>();
  objs->header.frame_id = "map";
  objs->objects.push_back(obj);
  planner_data->dynamic_object = objs;

  module.setData(planner_data);
  module.setPreviousModuleOutput(upstream);
  module.onEntry();
  const auto output = module.run();
  ASSERT_FALSE(output.path.points.empty());

  double max_offset_at_protrusion = 0.0;
  for (const auto & pt : output.path.points) {
    if (std::abs(pt.point.pose.position.x - (ego_x + 11.5)) <= 1.5) {
      max_offset_at_protrusion =
        std::max(max_offset_at_protrusion, std::abs(pt.point.pose.position.y - source_y));
    }
  }
  EXPECT_GT(max_offset_at_protrusion, 0.25)
    << "off-road 30m tail must be clipped so in-lane protrusion at +10.5m is avoided instead of infeasible_distance";
}

}  // namespace autoware::behavior_path_planner
