// Copyright 2021 The Autoware Foundation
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

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "autoware/fake_test_node/fake_test_node.hpp"
#include "autoware/trajectory_follower_node/controller_node.hpp"
#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/time.hpp"
#include "trajectory_follower_test_utils.hpp"

#include "autoware_adapi_v1_msgs/msg/operation_mode_state.hpp"
#include "autoware_control_msgs/msg/control.hpp"
#include "autoware_planning_msgs/msg/trajectory.hpp"
#include "autoware_vehicle_msgs/msg/steering_report.hpp"
#include "geometry_msgs/msg/accel_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <thread>
#include <vector>

using Controller = autoware::motion::control::trajectory_follower_node::Controller;
using Control = autoware_control_msgs::msg::Control;
using Trajectory = autoware_planning_msgs::msg::Trajectory;
using TrajectoryPoint = autoware_planning_msgs::msg::TrajectoryPoint;
using VehicleOdometry = nav_msgs::msg::Odometry;
using SteeringReport = autoware_vehicle_msgs::msg::SteeringReport;
using autoware_adapi_v1_msgs::msg::OperationModeState;
using geometry_msgs::msg::AccelWithCovarianceStamped;

using FakeNodeFixture = autoware::fake_test_node::FakeTestNode;

const rclcpp::Duration one_second(1, 0);

rclcpp::NodeOptions makeNodeOptions(const bool enable_keep_stopped_until_steer_convergence = false)
{
  // Pass default parameter file to the node
  const auto share_dir =
    ament_index_cpp::get_package_share_directory("autoware_trajectory_follower_node");
  const auto longitudinal_share_dir =
    ament_index_cpp::get_package_share_directory("autoware_pid_longitudinal_controller");
  const auto lateral_share_dir =
    ament_index_cpp::get_package_share_directory("autoware_mpc_lateral_controller");
  rclcpp::NodeOptions node_options;
  node_options.append_parameter_override("lateral_controller_mode", "mpc");
  node_options.append_parameter_override("longitudinal_controller_mode", "pid");
  node_options.append_parameter_override(
    "enable_keep_stopped_until_steer_convergence",
    enable_keep_stopped_until_steer_convergence);  // longitudinal
  node_options.arguments(
    {"--ros-args", "--params-file",
     lateral_share_dir + "/param/lateral_controller_defaults.param.yaml", "--params-file",
     longitudinal_share_dir + "/config/autoware_pid_longitudinal_controller.param.yaml",
     "--params-file", share_dir + "/test/test_vehicle_info.param.yaml", "--params-file",
     share_dir + "/test/test_nearest_search.param.yaml", "--params-file",
     share_dir + "/param/trajectory_follower_node.param.yaml"});

  return node_options;
}

std::shared_ptr<Controller> makeNode(const rclcpp::NodeOptions & node_options)
{
  std::shared_ptr<Controller> node = std::make_shared<Controller>(node_options);

  // Enable all logging in the node
  auto ret =
    rcutils_logging_set_logger_level(node->get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);
  if (ret != RCUTILS_RET_OK) {
    std::cout << "Failed to set logging severity to DEBUG\n";
  }
  return node;
}

class ControllerTester
{
public:
  explicit ControllerTester(FakeNodeFixture * _fnf, const rclcpp::NodeOptions & node_options)
  : fnf(_fnf), node(makeNode(node_options))
  {
  }

  FakeNodeFixture * fnf;
  std::shared_ptr<Controller> node;

  Control::SharedPtr cmd_msg;
  bool received_control_command = false;

  void publish_default_odom()
  {
    VehicleOdometry odom_msg;
    odom_msg.header.stamp = node->now();
    odom_pub->publish(odom_msg);
  };

  void publish_odom_vx(const double vx)
  {
    VehicleOdometry odom_msg;
    odom_msg.header.stamp = node->now();
    odom_msg.twist.twist.linear.x = vx;
    odom_pub->publish(odom_msg);
  };

  void publish_default_steer()
  {
    SteeringReport steer_msg;
    steer_msg.stamp = node->now();
    steer_pub->publish(steer_msg);
  };

  void publish_steer_angle(const double steer)
  {
    SteeringReport steer_msg;
    steer_msg.stamp = node->now();
    steer_msg.steering_tire_angle = steer;
    steer_pub->publish(steer_msg);
  };

  void publish_default_acc()
  {
    AccelWithCovarianceStamped acc_msg;
    acc_msg.header.stamp = node->now();
    accel_pub->publish(acc_msg);
  };

  void publish_autonomous_operation_mode()
  {
    OperationModeState msg;
    msg.stamp = node->now();
    msg.mode = OperationModeState::AUTONOMOUS;
    msg.is_autoware_control_enabled = true;
    operation_mode_pub->publish(msg);
  };

  void publish_default_traj()
  {
    Trajectory traj_msg;
    traj_msg.header.stamp = node->now();
    traj_msg.header.frame_id = "map";
    traj_pub->publish(traj_msg);
  };

  void send_default_transform()
  {
    // Dummy transform: ego is at (0.0, 0.0) in map frame
    geometry_msgs::msg::TransformStamped transform = test_utils::getDummyTransform();
    transform.header.stamp = node->now();
    br->sendTransform(transform);

    // Spin for transform to be published
    test_utils::spinWhile(node);
  };

  rclcpp::Publisher<Trajectory>::SharedPtr traj_pub =
    fnf->create_publisher<Trajectory>("controller/input/reference_trajectory");

  rclcpp::Publisher<VehicleOdometry>::SharedPtr odom_pub =
    fnf->create_publisher<VehicleOdometry>("controller/input/current_odometry");

  rclcpp::Publisher<SteeringReport>::SharedPtr steer_pub =
    fnf->create_publisher<SteeringReport>("controller/input/current_steering");

  rclcpp::Publisher<AccelWithCovarianceStamped>::SharedPtr accel_pub =
    fnf->create_publisher<AccelWithCovarianceStamped>("controller/input/current_accel");

  rclcpp::Publisher<OperationModeState>::SharedPtr operation_mode_pub =
    fnf->create_publisher<OperationModeState>(
      "controller/input/current_operation_mode", std::chrono::milliseconds{100},
      rclcpp::QoS(1).transient_local());

  rclcpp::Subscription<Control>::SharedPtr cmd_sub = fnf->create_subscription<Control>(
    "controller/output/control_cmd", *fnf->get_fake_node(), [this](const Control::SharedPtr msg) {
      cmd_msg = msg;
      received_control_command = true;
    });

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> br =
    std::make_shared<tf2_ros::StaticTransformBroadcaster>(fnf->get_fake_node());
};

TrajectoryPoint make_traj_point(const double px, const double py, const float vx)
{
  TrajectoryPoint p;
  p.pose.position.x = px;
  p.pose.position.y = py;
  p.longitudinal_velocity_mps = vx;
  return p;
}

TEST_F(FakeNodeFixture, no_input)
{
  const auto node_options = makeNodeOptions();
  ControllerTester tester(this, node_options);

  // No published data: expect a stopped command
  test_utils::waitForMessage(
    tester.node, this, tester.received_control_command, std::chrono::seconds{1LL}, false);
  ASSERT_FALSE(tester.received_control_command);
}

TEST_F(FakeNodeFixture, empty_trajectory)
{
  const auto node_options = makeNodeOptions();
  ControllerTester tester(this, node_options);

  tester.send_default_transform();

  // Empty trajectory: expect a stopped command
  tester.publish_default_traj();
  tester.publish_default_odom();
  tester.publish_autonomous_operation_mode();
  tester.publish_default_acc();
  tester.publish_default_steer();

  test_utils::waitForMessage(
    tester.node, this, tester.received_control_command, std::chrono::seconds{1LL}, false);
  ASSERT_FALSE(tester.received_control_command);
}

// lateral
TEST_F(FakeNodeFixture, straight_trajectory)
{
  const auto node_options = makeNodeOptions();
  ControllerTester tester(this, node_options);

  tester.send_default_transform();
  tester.publish_odom_vx(1.0);
  tester.publish_autonomous_operation_mode();
  tester.publish_default_steer();
  tester.publish_default_acc();

  Trajectory traj_msg;
  traj_msg.header.stamp = tester.node->now();
  traj_msg.header.frame_id = "map";
  traj_msg.points.push_back(make_traj_point(-1.0, 0.0, 1.0f));
  traj_msg.points.push_back(make_traj_point(0.0, 0.0, 1.0f));
  traj_msg.points.push_back(make_traj_point(1.0, 0.0, 1.0f));
  traj_msg.points.push_back(make_traj_point(2.0, 0.0, 1.0f));
  tester.traj_pub->publish(traj_msg);

  test_utils::waitForMessage(tester.node, this, tester.received_control_command);
  ASSERT_TRUE(tester.received_control_command);
  // following conditions will pass even if the MPC solution does not converge
  EXPECT_EQ(tester.cmd_msg->lateral.steering_tire_angle, 0.0f);
  EXPECT_EQ(tester.cmd_msg->lateral.steering_tire_rotation_rate, 0.0f);
  EXPECT_GT(tester.cmd_msg->longitudinal.velocity, 0.0f);
  EXPECT_GT(rclcpp::Time(tester.cmd_msg->stamp), rclcpp::Time(traj_msg.header.stamp));
}

TEST_F(FakeNodeFixture, right_turn)
{
  const auto node_options = makeNodeOptions();
  ControllerTester tester(this, node_options);

  tester.send_default_transform();
  tester.publish_odom_vx(1.0);
  tester.publish_autonomous_operation_mode();
  tester.publish_default_steer();
  tester.publish_default_acc();

  // Right turning trajectory: expect right steering
  Trajectory traj_msg;
  traj_msg.header.stamp = tester.node->now();
  traj_msg.header.frame_id = "map";
  traj_msg.points.push_back(make_traj_point(-1.0, -1.0, 1.0f));
  traj_msg.points.push_back(make_traj_point(0.0, 0.0, 1.0f));
  traj_msg.points.push_back(make_traj_point(1.0, -1.0, 1.0f));
  traj_msg.points.push_back(make_traj_point(2.0, -2.0, 1.0f));
  tester.traj_pub->publish(traj_msg);

  test_utils::waitForMessage(tester.node, this, tester.received_control_command);
  ASSERT_TRUE(tester.received_control_command);
  EXPECT_LT(tester.cmd_msg->lateral.steering_tire_angle, 0.0f);
  EXPECT_LT(tester.cmd_msg->lateral.steering_tire_rotation_rate, 0.0f);
  EXPECT_GT(rclcpp::Time(tester.cmd_msg->stamp), rclcpp::Time(traj_msg.header.stamp));
}

TEST_F(FakeNodeFixture, left_turn)
{
  const auto node_options = makeNodeOptions();
  ControllerTester tester(this, node_options);

  tester.send_default_transform();
  tester.publish_odom_vx(1.0);
  tester.publish_autonomous_operation_mode();
  tester.publish_default_steer();
  tester.publish_default_acc();

  // Left turning trajectory: expect left steering
  Trajectory traj_msg;
  traj_msg.header.stamp = tester.node->now();
  traj_msg.header.frame_id = "map";
  traj_msg.points.push_back(make_traj_point(-1.0, 1.0, 1.0f));
  traj_msg.points.push_back(make_traj_point(0.0, 0.0, 1.0f));
  traj_msg.points.push_back(make_traj_point(1.0, 1.0, 1.0f));
  traj_msg.points.push_back(make_traj_point(2.0, 2.0, 1.0f));
  tester.traj_pub->publish(traj_msg);

  test_utils::waitForMessage(tester.node, this, tester.received_control_command);
  ASSERT_TRUE(tester.received_control_command);
  EXPECT_GT(tester.cmd_msg->lateral.steering_tire_angle, 0.0f);
  EXPECT_GT(tester.cmd_msg->lateral.steering_tire_rotation_rate, 0.0f);
  EXPECT_GT(rclcpp::Time(tester.cmd_msg->stamp), rclcpp::Time(traj_msg.header.stamp));
}

TEST_F(FakeNodeFixture, stopped)
{
  const auto node_options = makeNodeOptions();
  ControllerTester tester(this, node_options);

  tester.send_default_transform();
  tester.publish_default_odom();
  tester.publish_autonomous_operation_mode();
  tester.publish_default_acc();

  const double steering_tire_angle = -0.5;
  tester.publish_steer_angle(steering_tire_angle);

  // Straight trajectory: expect no steering
  Trajectory traj_msg;
  traj_msg.header.stamp = tester.node->now();
  traj_msg.header.frame_id = "map";
  traj_msg.points.push_back(make_traj_point(-1.0, 0.0, 0.0f));
  traj_msg.points.push_back(make_traj_point(0.0, 0.0, 0.0f));
  traj_msg.points.push_back(make_traj_point(1.0, 0.0, 0.0f));
  traj_msg.points.push_back(make_traj_point(2.0, 0.0, 0.0f));
  tester.traj_pub->publish(traj_msg);

  test_utils::waitForMessage(tester.node, this, tester.received_control_command);
  ASSERT_TRUE(tester.received_control_command);
  EXPECT_EQ(tester.cmd_msg->lateral.steering_tire_angle, steering_tire_angle);
  EXPECT_EQ(tester.cmd_msg->lateral.steering_tire_rotation_rate, 0.0f);
  EXPECT_GT(rclcpp::Time(tester.cmd_msg->stamp), rclcpp::Time(traj_msg.header.stamp));
}

// longitudinal
TEST_F(FakeNodeFixture, longitudinal_keep_velocity)
{
  const auto node_options = makeNodeOptions();
  ControllerTester tester(this, node_options);

  tester.send_default_transform();
  tester.publish_odom_vx(1.0);
  tester.publish_autonomous_operation_mode();
  tester.publish_default_steer();
  tester.publish_default_acc();

  // Publish non stopping trajectory
  Trajectory traj_msg;
  traj_msg.header.stamp = tester.node->now();
  traj_msg.header.frame_id = "map";
  traj_msg.points.push_back(make_traj_point(0.0, 0.0, 1.0f));
  traj_msg.points.push_back(make_traj_point(50.0, 0.0, 1.0f));
  traj_msg.points.push_back(make_traj_point(100.0, 0.0, 1.0f));
  tester.traj_pub->publish(traj_msg);

  test_utils::waitForMessage(tester.node, this, tester.received_control_command);

  ASSERT_TRUE(tester.received_control_command);
  EXPECT_DOUBLE_EQ(tester.cmd_msg->longitudinal.velocity, 1.0);
  EXPECT_DOUBLE_EQ(tester.cmd_msg->longitudinal.acceleration, 0.0);

  // Generate another control message
  tester.traj_pub->publish(traj_msg);
  test_utils::waitForMessage(tester.node, this, tester.received_control_command);
  ASSERT_TRUE(tester.received_control_command);
  EXPECT_DOUBLE_EQ(tester.cmd_msg->longitudinal.velocity, 1.0);
  EXPECT_DOUBLE_EQ(tester.cmd_msg->longitudinal.acceleration, 0.0);
}

TEST_F(FakeNodeFixture, longitudinal_slow_down)
{
  const auto node_options = makeNodeOptions();
  ControllerTester tester(this, node_options);

  tester.send_default_transform();
  tester.publish_default_acc();
  tester.publish_default_steer();

  const double odom_vx = 1.0;
  tester.publish_odom_vx(odom_vx);

  tester.publish_autonomous_operation_mode();

  // Publish non stopping trajectory
  Trajectory traj;
  traj.header.stamp = tester.node->now();
  traj.header.frame_id = "map";
  traj.points.push_back(make_traj_point(0.0, 0.0, 0.5f));
  traj.points.push_back(make_traj_point(50.0, 0.0, 0.5f));
  traj.points.push_back(make_traj_point(100.0, 0.0, 0.5f));
  tester.traj_pub->publish(traj);

  test_utils::waitForMessage(tester.node, this, tester.received_control_command);

  ASSERT_TRUE(tester.received_control_command);
  EXPECT_LT(tester.cmd_msg->longitudinal.velocity, static_cast<float>(odom_vx));
  EXPECT_LT(tester.cmd_msg->longitudinal.acceleration, 0.0f);

  // Generate another control message
  tester.traj_pub->publish(traj);
  test_utils::waitForMessage(tester.node, this, tester.received_control_command);
  ASSERT_TRUE(tester.received_control_command);
  EXPECT_LT(tester.cmd_msg->longitudinal.velocity, static_cast<float>(odom_vx));
  EXPECT_LT(tester.cmd_msg->longitudinal.acceleration, 0.0f);
}

TEST_F(FakeNodeFixture, longitudinal_accelerate)
{
  const auto node_options = makeNodeOptions();
  ControllerTester tester(this, node_options);

  tester.send_default_transform();
  tester.publish_default_steer();
  tester.publish_default_acc();

  const double odom_vx = 0.5;
  tester.publish_odom_vx(odom_vx);

  tester.publish_autonomous_operation_mode();

  // Publish non stopping trajectory
  Trajectory traj;
  traj.header.stamp = tester.node->now();
  traj.header.frame_id = "map";
  traj.points.push_back(make_traj_point(0.0, 0.0, 1.0f));
  traj.points.push_back(make_traj_point(50.0, 0.0, 1.0f));
  traj.points.push_back(make_traj_point(100.0, 0.0, 1.0f));
  tester.traj_pub->publish(traj);

  test_utils::waitForMessage(tester.node, this, tester.received_control_command);

  ASSERT_TRUE(tester.received_control_command);
  EXPECT_GT(tester.cmd_msg->longitudinal.velocity, static_cast<float>(odom_vx));
  EXPECT_GT(tester.cmd_msg->longitudinal.acceleration, 0.0f);

  // Generate another control message
  tester.traj_pub->publish(traj);
  test_utils::waitForMessage(tester.node, this, tester.received_control_command);
  ASSERT_TRUE(tester.received_control_command);
  EXPECT_GT(tester.cmd_msg->longitudinal.velocity, static_cast<float>(odom_vx));
  EXPECT_GT(tester.cmd_msg->longitudinal.acceleration, 0.0f);
}

TEST_F(FakeNodeFixture, longitudinal_stopped)
{
  const auto node_options = makeNodeOptions();
  ControllerTester tester(this, node_options);

  tester.send_default_transform();
  tester.publish_default_odom();
  tester.publish_autonomous_operation_mode();
  tester.publish_default_steer();
  tester.publish_default_acc();

  // Publish stopping trajectory
  Trajectory traj;
  traj.header.stamp = tester.node->now();
  traj.header.frame_id = "map";
  traj.points.push_back(make_traj_point(0.0, 0.0, 0.0f));
  traj.points.push_back(make_traj_point(50.0, 0.0, 0.0f));
  traj.points.push_back(make_traj_point(100.0, 0.0, 0.0f));
  tester.traj_pub->publish(traj);

  test_utils::waitForMessage(tester.node, this, tester.received_control_command);

  ASSERT_TRUE(tester.received_control_command);
  EXPECT_DOUBLE_EQ(tester.cmd_msg->longitudinal.velocity, 0.0f);
  EXPECT_LT(
    tester.cmd_msg->longitudinal.acceleration,
    0.0f);  // when stopped negative acceleration to brake
}

TEST_F(FakeNodeFixture, longitudinal_reverse)
{
  const auto node_options = makeNodeOptions();
  ControllerTester tester(this, node_options);

  tester.send_default_transform();

  tester.publish_default_odom();
  tester.publish_autonomous_operation_mode();
  tester.publish_default_steer();
  tester.publish_default_acc();

  // Publish reverse
  Trajectory traj;
  traj.header.stamp = tester.node->now();
  traj.header.frame_id = "map";
  traj.points.push_back(make_traj_point(0.0, 0.0, -1.0f));
  traj.points.push_back(make_traj_point(50.0, 0.0, -1.0f));
  traj.points.push_back(make_traj_point(100.0, 0.0, -1.0f));
  tester.traj_pub->publish(traj);

  test_utils::waitForMessage(tester.node, this, tester.received_control_command);

  ASSERT_TRUE(tester.received_control_command);
  EXPECT_LT(tester.cmd_msg->longitudinal.velocity, 0.0f);
  EXPECT_GT(tester.cmd_msg->longitudinal.acceleration, 0.0f);
}

TEST_F(FakeNodeFixture, longitudinal_not_check_steer_converged)
{
  const auto node_options = makeNodeOptions();
  ControllerTester tester(this, node_options);

  tester.send_default_transform();
  tester.publish_default_odom();
  tester.publish_autonomous_operation_mode();
  tester.publish_default_acc();

  // steering_tire_angle has to be larger than the threshold to check convergence.
  const double steering_tire_angle = -0.5;
  tester.publish_steer_angle(steering_tire_angle);

  // Publish trajectory starting away from the current ego pose
  Trajectory traj;
  traj.header.stamp = tester.node->now();
  traj.header.frame_id = "map";
  traj.points.push_back(make_traj_point(0.0, 0.0, 1.0f));
  traj.points.push_back(make_traj_point(50.0, 0.0, 1.0f));
  traj.points.push_back(make_traj_point(100.0, 0.0, 1.0f));
  tester.traj_pub->publish(traj);

  test_utils::waitForMessage(tester.node, this, tester.received_control_command);

  ASSERT_TRUE(tester.received_control_command);
  // Not keep stopped state when the lateral control is not converged.
  EXPECT_DOUBLE_EQ(tester.cmd_msg->longitudinal.velocity, 1.0f);
}

TEST_F(FakeNodeFixture, longitudinal_check_steer_converged)
{
  // set enable_keep_stopped_until_steer_convergence true
  const auto node_options = makeNodeOptions(true);
  ControllerTester tester(this, node_options);

  tester.send_default_transform();
  tester.publish_default_odom();
  tester.publish_autonomous_operation_mode();
  tester.publish_default_acc();

  // steering_tire_angle has to be larger than the threshold to check convergence.
  const double steering_tire_angle = -0.5;
  tester.publish_steer_angle(steering_tire_angle);

  // Publish trajectory starting away from the current ego pose
  Trajectory traj;
  traj.header.stamp = tester.node->now();
  traj.header.frame_id = "map";
  traj.points.push_back(make_traj_point(0.0, 0.0, 1.0f));
  traj.points.push_back(make_traj_point(50.0, 0.0, 1.0f));
  traj.points.push_back(make_traj_point(100.0, 0.0, 1.0f));

  {  // Check if the ego can keep stopped when the steering is not converged.
    tester.traj_pub->publish(traj);
    test_utils::waitForMessage(tester.node, this, tester.received_control_command);

    ASSERT_TRUE(tester.received_control_command);
    // Keep stopped state when the lateral control is not converged.
    EXPECT_DOUBLE_EQ(tester.cmd_msg->longitudinal.velocity, 0.0f);
  }

  {  // Check if the ego can keep stopped after the following sequence
    // 1. not converged -> 2. converged -> 3. not converged
    tester.publish_steer_angle(0.0);
    tester.traj_pub->publish(traj);
    test_utils::waitForMessage(tester.node, this, tester.received_control_command);

    tester.publish_steer_angle(steering_tire_angle);
    tester.traj_pub->publish(traj);
    test_utils::waitForMessage(tester.node, this, tester.received_control_command);

    ASSERT_TRUE(tester.received_control_command);
    // Keep stopped state when the lateral control is not converged.
    EXPECT_DOUBLE_EQ(tester.cmd_msg->longitudinal.velocity, 0.0f);
  }
}

namespace
{
enum class InputFault { DROP, OLD_STAMP, FUTURE_STAMP, ZERO_STAMP };

rclcpp::NodeOptions makeInputFreshnessOptions(const std::string & lateral_mode)
{
  auto options = makeNodeOptions();
  options.append_parameter_override("lateral_controller_mode", lateral_mode);
  options.append_parameter_override("input_timeout_sec", 0.2);
  options.append_parameter_override("input_future_tolerance_sec", 0.05);
  if (lateral_mode == "pure_pursuit") {
    auto args = options.arguments();
    const auto share =
      ament_index_cpp::get_package_share_directory("autoware_trajectory_follower_node");
    args.insert(args.end(), {"--params-file", share + "/param/lateral/pure_pursuit.param.yaml"});
    options.arguments(args);
  }
  return options;
}

void verifyInputFreshness(
  FakeNodeFixture * fixture, const std::string & lateral_mode, const int faulted_input,
  const InputFault fault)
{
  ControllerTester tester(fixture, makeInputFreshnessOptions(lateral_mode));
  ASSERT_EQ(
    rcutils_logging_set_logger_level(
      tester.node->get_logger().get_name(), RCUTILS_LOG_SEVERITY_WARN),
    RCUTILS_RET_OK);
  tester.publish_autonomous_operation_mode();
  const auto publish_inputs = [&](bool inject_fault) {
    const auto current = tester.node->now();
    auto faulty_stamp = current;
    if (fault == InputFault::OLD_STAMP) {
      faulty_stamp = current - rclcpp::Duration::from_seconds(2.0);
    } else if (fault == InputFault::FUTURE_STAMP) {
      faulty_stamp = current + rclcpp::Duration::from_seconds(2.0);
    } else if (fault == InputFault::ZERO_STAMP) {
      faulty_stamp = rclcpp::Time(0, 0, current.get_clock_type());
    }
    const auto stamp = [&](int index) {
      return inject_fault && index == faulted_input ? faulty_stamp : current;
    };
    const auto should_publish = [&](int index) {
      return !inject_fault || index != faulted_input || fault != InputFault::DROP;
    };
    if (should_publish(0)) {
      Trajectory msg;
      msg.header.stamp = stamp(0);
      msg.header.frame_id = "map";
      for (int i = -1; i <= 50; ++i) {
        auto point = make_traj_point(i, 0.0, i == 50 ? 0.0f : 1.0f);
        point.pose.orientation.w = 1.0;
        msg.points.push_back(point);
      }
      tester.traj_pub->publish(msg);
    }
    if (should_publish(1)) {
      VehicleOdometry msg;
      msg.header.stamp = stamp(1);
      msg.header.frame_id = "map";
      msg.pose.pose.orientation.w = 1.0;
      msg.twist.twist.linear.x = 1.0;
      tester.odom_pub->publish(msg);
    }
    if (should_publish(2)) {
      SteeringReport msg;
      msg.stamp = stamp(2);
      tester.steer_pub->publish(msg);
    }
    if (should_publish(3)) {
      AccelWithCovarianceStamped msg;
      msg.header.stamp = stamp(3);
      tester.accel_pub->publish(msg);
    }
  };
  const auto pump = [&](double seconds, bool inject_fault) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      publish_inputs(inject_fault);
      rclcpp::spin_some(tester.node);
      rclcpp::spin_some(fixture->get_fake_node());
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  };

  pump(0.45, false);
  ASSERT_TRUE(tester.received_control_command);
  ASSERT_GT(tester.cmd_msg->longitudinal.velocity, 0.0f);
  const auto previous_stamp = rclcpp::Time(tester.cmd_msg->stamp);
  tester.received_control_command = false;

  pump(0.65, true);
  ASSERT_TRUE(tester.received_control_command);
  EXPECT_GT(rclcpp::Time(tester.cmd_msg->stamp), previous_stamp);
  EXPECT_FLOAT_EQ(tester.cmd_msg->longitudinal.velocity, 0.0f);
  EXPECT_LT(tester.cmd_msg->longitudinal.acceleration, 0.0f);
  EXPECT_TRUE(std::isfinite(tester.cmd_msg->lateral.steering_tire_angle));

  // Only the dynamic inputs are refreshed; the retained mode message must stay usable.
  tester.received_control_command = false;
  pump(0.45, false);
  ASSERT_TRUE(tester.received_control_command);
  EXPECT_GT(tester.cmd_msg->longitudinal.velocity, 0.0f);
  EXPECT_LE(tester.cmd_msg->longitudinal.velocity, 2.0f);
}
}  // namespace

TEST_F(FakeNodeFixture, input_freshness_dropout_trajectory)
{
  verifyInputFreshness(this, "pure_pursuit", 0, InputFault::DROP);
}

TEST_F(FakeNodeFixture, input_freshness_dropout_odometry)
{
  verifyInputFreshness(this, "pure_pursuit", 1, InputFault::DROP);
}

TEST_F(FakeNodeFixture, input_freshness_dropout_steering)
{
  verifyInputFreshness(this, "pure_pursuit", 2, InputFault::DROP);
}

TEST_F(FakeNodeFixture, input_freshness_dropout_acceleration)
{
  verifyInputFreshness(this, "pure_pursuit", 3, InputFault::DROP);
}

TEST_F(FakeNodeFixture, input_freshness_replayed_old_stamp_trajectory)
{
  verifyInputFreshness(this, "pure_pursuit", 0, InputFault::OLD_STAMP);
}

TEST_F(FakeNodeFixture, input_freshness_replayed_old_stamp_odometry)
{
  verifyInputFreshness(this, "pure_pursuit", 1, InputFault::OLD_STAMP);
}

TEST_F(FakeNodeFixture, input_freshness_replayed_old_stamp_steering)
{
  verifyInputFreshness(this, "pure_pursuit", 2, InputFault::OLD_STAMP);
}

TEST_F(FakeNodeFixture, input_freshness_replayed_old_stamp_acceleration)
{
  verifyInputFreshness(this, "pure_pursuit", 3, InputFault::OLD_STAMP);
}

TEST_F(FakeNodeFixture, input_freshness_future_stamp_trajectory)
{
  verifyInputFreshness(this, "pure_pursuit", 0, InputFault::FUTURE_STAMP);
}

TEST_F(FakeNodeFixture, input_freshness_future_stamp_odometry)
{
  verifyInputFreshness(this, "pure_pursuit", 1, InputFault::FUTURE_STAMP);
}

TEST_F(FakeNodeFixture, input_freshness_future_stamp_steering)
{
  verifyInputFreshness(this, "pure_pursuit", 2, InputFault::FUTURE_STAMP);
}

TEST_F(FakeNodeFixture, input_freshness_future_stamp_acceleration)
{
  verifyInputFreshness(this, "pure_pursuit", 3, InputFault::FUTURE_STAMP);
}

TEST_F(FakeNodeFixture, input_freshness_zero_stamp_trajectory)
{
  verifyInputFreshness(this, "pure_pursuit", 0, InputFault::ZERO_STAMP);
}

TEST_F(FakeNodeFixture, input_freshness_zero_stamp_odometry)
{
  verifyInputFreshness(this, "pure_pursuit", 1, InputFault::ZERO_STAMP);
}

TEST_F(FakeNodeFixture, input_freshness_zero_stamp_steering)
{
  verifyInputFreshness(this, "pure_pursuit", 2, InputFault::ZERO_STAMP);
}

TEST_F(FakeNodeFixture, input_freshness_zero_stamp_acceleration)
{
  verifyInputFreshness(this, "pure_pursuit", 3, InputFault::ZERO_STAMP);
}

TEST_F(FakeNodeFixture, input_freshness_mpc_dropout)
{
  verifyInputFreshness(this, "mpc", 1, InputFault::DROP);
}

TEST_F(FakeNodeFixture, input_freshness_invalid_parameters)
{
  for (const double value : {0.0, -1.0, std::numeric_limits<double>::infinity()}) {
    auto options = makeInputFreshnessOptions("pure_pursuit");
    options.append_parameter_override("input_timeout_sec", value);
    EXPECT_THROW(std::make_shared<Controller>(options), std::invalid_argument);
  }
  for (const double value : {-1.0, std::numeric_limits<double>::infinity()}) {
    auto options = makeInputFreshnessOptions("pure_pursuit");
    options.append_parameter_override("input_future_tolerance_sec", value);
    EXPECT_THROW(std::make_shared<Controller>(options), std::invalid_argument);
  }
  for (const double value : {0.0, 1.0, -std::numeric_limits<double>::infinity()}) {
    auto options = makeInputFreshnessOptions("pure_pursuit");
    options.append_parameter_override("input_timeout_stop_acceleration", value);
    EXPECT_THROW(std::make_shared<Controller>(options), std::invalid_argument);
  }
}
