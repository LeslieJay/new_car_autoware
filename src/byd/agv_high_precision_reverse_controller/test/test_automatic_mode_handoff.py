#!/usr/bin/env python3

# Copyright 2026 BYD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import math
import os
from pathlib import Path
import subprocess
import threading
import time

from ament_index_python.packages import get_package_prefix
from autoware_adapi_v1_msgs.msg import OperationModeState
from autoware_adapi_v1_msgs.srv import ChangeOperationMode, ClearRoute
from autoware_control_msgs.msg import Control
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from agv_interfaces.srv import SetGoalPose
from std_msgs.msg import UInt8
from std_srvs.srv import Trigger
from tier4_control_msgs.srv import SetPause
from tier4_external_api_msgs.srv import Engage


PACKAGE = 'agv_high_precision_reverse_controller'
NODE_NAME = 'agv_high_precision_reverse_controller'
os.environ.setdefault('ROS_LOG_DIR', '/tmp/agv_high_precision_reverse_controller_test_logs')


class AutowareServiceHarness:

    def __init__(self):
        self.node = rclpy.create_node('automatic_mode_handoff_test_harness')
        self.events = []
        self.local_failures_remaining = 0
        self.local_delay_sec = 0.0
        self.local_hang_once = False
        self.autonomous_not_available = False
        self.control_cmds = []
        self.states = []
        self.diagnostics = []
        self.odom_pub = self.node.create_publisher(
            Odometry, f'/{NODE_NAME}/input/odometry', 10)
        self.rear_warning_pub = self.node.create_publisher(
            UInt8, f'/{NODE_NAME}/input/rear_warning_level', 10)
        op_mode_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.op_mode_pub = self.node.create_publisher(
            OperationModeState, f'/{NODE_NAME}/input/operation_mode_state', op_mode_qos)
        self.node.create_subscription(
            Control,
            f'/{NODE_NAME}/output/control_cmd',
            self._on_control_cmd,
            10)
        state_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(
            UInt8,
            f'/{NODE_NAME}/output/state',
            self._on_state,
            state_qos)
        self.node.create_subscription(
            DiagnosticArray,
            '/diagnostics',
            self._on_diagnostics,
            10)
        self.node.create_service(
            SetPause, '/control/vehicle_cmd_gate/set_pause', self._pause)
        self.node.create_service(
            ChangeOperationMode,
            '/api/operation_mode/change_to_local',
            self._local)
        self.node.create_service(ClearRoute, '/api/routing/clear_route', self._clear_route)
        self.node.create_service(
            ChangeOperationMode,
            '/api/operation_mode/enable_autoware_control',
            self._enable)
        self.node.create_service(
            ChangeOperationMode,
            '/api/operation_mode/change_to_autonomous',
            self._autonomous)
        self.node.create_service(
            ChangeOperationMode,
            '/api/operation_mode/change_to_stop',
            self._stop)
        self.node.create_service(Engage, '/api/autoware/set/engage', self._engage)

    def _on_control_cmd(self, msg):
        self.control_cmds.append(msg)

    def _on_state(self, msg):
        self.states.append(msg.data)

    def _on_diagnostics(self, msg):
        self.diagnostics.extend(msg.status)

    def _pause(self, request, response):
        self.events.append(f'pause:{str(request.pause).lower()}')
        response.status.success = True
        return response

    def _local(self, _request, response):
        if self.local_hang_once:
            self.local_hang_once = False
            self.events.append('local:hang')
            time.sleep(0.75)
            response.status.success = True
            return response
        if self.local_delay_sec > 0.0:
            time.sleep(self.local_delay_sec)
        if self.local_failures_remaining:
            self.local_failures_remaining -= 1
            self.events.append('local:transition')
            response.status.success = False
            response.status.code = response.ERROR_IN_TRANSITION
            response.status.message = 'The mode transition is in progress.'
            return response
        self.events.append('local')
        response.status.success = True
        return response

    def _clear_route(self, _request, response):
        self.events.append('clear_route')
        response.status.success = True
        return response

    def _enable(self, _request, response):
        self.events.append('enable')
        response.status.success = True
        return response

    def _autonomous(self, _request, response):
        if self.autonomous_not_available:
            self.events.append('autonomous:not_available')
            response.status.success = False
            response.status.code = response.ERROR_NOT_AVAILABLE
            response.status.message = 'The target mode is not available.'
            return response
        self.events.append('autonomous')
        response.status.success = True
        return response

    def _stop(self, _request, response):
        self.events.append('stop')
        response.status.success = True
        return response

    def _engage(self, _request, response):
        self.events.append('engage')
        response.status.code = response.status.SUCCESS
        return response

    def publish_odometry(self, x=0.0, y=0.0, yaw=0.0, speed=0.0, stamp_offset_sec=0.0):
        message = Odometry()
        stamp_ns = self.node.get_clock().now().nanoseconds + int(stamp_offset_sec * 1e9)
        stamp_ns = max(1, stamp_ns)
        message.header.stamp.sec = int(stamp_ns // 1_000_000_000)
        message.header.stamp.nanosec = int(stamp_ns % 1_000_000_000)
        message.header.frame_id = 'map'
        message.pose.pose.position.x = x
        message.pose.pose.position.y = y
        message.pose.pose.orientation.z = math.sin(yaw * 0.5)
        message.pose.pose.orientation.w = math.cos(yaw * 0.5)
        message.twist.twist.linear.x = speed
        self.odom_pub.publish(message)

    def publish_rear_warning(self, level=0):
        message = UInt8()
        message.data = level
        self.rear_warning_pub.publish(message)

    def publish_operation_mode(self, mode, enabled=True, in_transition=False):
        message = OperationModeState()
        message.mode = mode
        message.is_autoware_control_enabled = enabled
        message.is_in_transition = in_transition
        self.op_mode_pub.publish(message)


@pytest.fixture
def running_system():
    rclpy.init()
    harness = AutowareServiceHarness()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(harness.node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    executable = (
        Path(get_package_prefix(PACKAGE)) / 'lib' / PACKAGE /
        f'{PACKAGE}_node_exe')
    process = subprocess.Popen(
        [
            str(executable), '--ros-args',
            '-p', 'safety.odometry_timeout:=2.0',
            '-p', 'safety.max_stuck_time:=0.8',
            '-p', 'mode_handoff.request_timeout:=0.50',
            '-p', 'mode_handoff.retry_interval:=0.10',
        ],
        env=os.environ.copy())
    try:
        yield harness
    finally:
        process.terminate()
        process.wait(timeout=10)
        executor.shutdown()
        harness.node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2)


def wait_until(
    predicate,
    harness,
    timeout=5.0,
    odom_x=0.0,
    odom_y=0.0,
    odom_yaw=0.0,
    odom_speed=0.0,
    odom_stamp_offset_sec=0.0,
    rear_warning=0,
):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        harness.publish_odometry(
            x=odom_x,
            y=odom_y,
            yaw=odom_yaw,
            speed=odom_speed,
            stamp_offset_sec=odom_stamp_offset_sec,
        )
        if rear_warning is not None:
            harness.publish_rear_warning(rear_warning)
        if predicate():
            return True
        time.sleep(0.05)
    return False


def send_goal(harness, x=-1.0, y=0.0, yaw=0.0):
    client = harness.node.create_client(SetGoalPose, f'/{NODE_NAME}/set_goal_pose')
    assert client.wait_for_service(timeout_sec=5.0)
    assert wait_until(
        lambda: (
            harness.odom_pub.get_subscription_count() > 0 and
            harness.rear_warning_pub.get_subscription_count() > 0
        ),
        harness)
    harness.publish_odometry()
    harness.publish_rear_warning(0)
    time.sleep(0.1)
    request = SetGoalPose.Request()
    request.goal_pose.header.frame_id = 'map'
    request.goal_pose.pose.position.x = x
    request.goal_pose.pose.position.y = y
    request.goal_pose.pose.orientation.z = math.sin(yaw * 0.5)
    request.goal_pose.pose.orientation.w = math.cos(yaw * 0.5)
    future = client.call_async(request)
    assert wait_until(future.done, harness)
    return future.result()


def test_reverse_goal_automatically_takes_external_control(running_system):
    harness = running_system
    result = send_goal(harness, x=-1.0)
    assert result.success

    expected = [
        'pause:true', 'clear_route', 'local', 'enable', 'engage', 'pause:false']
    assert wait_until(lambda: harness.events[:6] == expected, harness)


def test_completed_reverse_automatically_releases_local_to_stop_and_unpauses(running_system):
    harness = running_system
    result = send_goal(harness, x=-1.0)
    assert result.success
    assert wait_until(lambda: 'pause:false' in harness.events, harness)

    expected = [
        'pause:true', 'clear_route', 'local', 'enable', 'engage', 'pause:false',
        'pause:true', 'clear_route', 'stop', 'pause:false']
    assert wait_until(
        lambda: harness.events[:10] == expected,
        harness,
        timeout=5.0,
        odom_x=-1.0,
        rear_warning=0)


def test_transient_mode_transition_is_retried(running_system):
    harness = running_system
    harness.local_failures_remaining = 1
    result = send_goal(harness, x=-1.0)
    assert result.success

    expected = [
        'pause:true', 'clear_route', 'local:transition', 'local',
        'enable', 'engage', 'pause:false']
    assert wait_until(lambda: harness.events[:7] == expected, harness)


def test_short_reverse_path_and_resolution_use_metric_length(running_system):
    harness = running_system
    # 0.15 m exceeds min_path_length (0.10 m) even though normalized RS length is 0.075.
    short_result = send_goal(harness, x=-0.15)
    assert short_result.success
    assert short_result.path_points_num == 9

    # 1.0 m at 0.02 m resolution must produce 51 points (not 26 from unscaled RS length).
    meter_result = send_goal(harness, x=-1.0)
    assert meter_result.success
    assert meter_result.path_points_num == 51


def test_recorded_25m_goal_plans_and_enters_reverse_handoff(running_system):
    harness = running_system
    result = send_goal(harness, x=-25.248063693147664, y=0.7605346196516329,
                       yaw=0.028092380694714703)
    assert result.success
    assert result.path_points_num > 1200

    expected = [
        'pause:true', 'clear_route', 'local', 'enable', 'engage', 'pause:false']
    assert wait_until(lambda: harness.events[:6] == expected, harness)
    assert wait_until(
        lambda: any(cmd.longitudinal.velocity < -0.01 for cmd in harness.control_cmds),
        harness,
        odom_x=0.0,
        rear_warning=0)
    assert all(abs(cmd.longitudinal.velocity) <= 2.0 for cmd in harness.control_cmds)


def test_reversing_publishes_negative_velocity_and_defined_acceleration(running_system):
    harness = running_system
    result = send_goal(harness, x=-1.0)
    assert result.success
    assert wait_until(lambda: 'pause:false' in harness.events, harness)

    assert wait_until(
        lambda: any(cmd.longitudinal.velocity < -0.01 for cmd in harness.control_cmds),
        harness,
        timeout=5.0,
        odom_x=-0.1,
        rear_warning=0)
    reversing_cmds = [cmd for cmd in harness.control_cmds if cmd.longitudinal.velocity < -0.01]
    assert reversing_cmds
    assert all(abs(cmd.longitudinal.velocity) <= 2.0 for cmd in reversing_cmds)
    assert all(cmd.longitudinal.is_defined_acceleration for cmd in reversing_cmds)


def test_cancel_during_handoff_returns_to_autonomous_and_ignores_stale_callback(running_system):
    harness = running_system
    harness.local_delay_sec = 0.4
    result = send_goal(harness, x=-1.0)
    assert result.success
    assert wait_until(lambda: 'clear_route' in harness.events, harness)
    # Wait briefly so the node is waiting inside WAIT_CHANGE_TO_LOCAL.
    time.sleep(0.1)

    cancel_client = harness.node.create_client(Trigger, f'/{NODE_NAME}/cancel')
    assert cancel_client.wait_for_service(timeout_sec=5.0)
    cancel_future = cancel_client.call_async(Trigger.Request())
    assert wait_until(cancel_future.done, harness)
    assert cancel_future.result().success

    assert wait_until(
        lambda: 'stop' in harness.events and harness.events[-1] == 'pause:false',
        harness,
        timeout=5.0)
    assert 'engage' not in harness.events
    assert 'enable' not in harness.events
    assert 'autonomous' not in harness.events


def test_replan_triggers_mode_handoff(running_system):
    harness = running_system
    # First goal fails (forward goal rejected -> ABORTED, handoff remains NONE).
    bad_result = send_goal(harness, x=1.0)
    assert not bad_result.success
    assert harness.events == []

    # Move vehicle so the stored goal (x=1.0) is now 1.0 m behind the vehicle (at x=2.0).
    replan_client = harness.node.create_client(Trigger, f'/{NODE_NAME}/trigger_planning')
    assert replan_client.wait_for_service(timeout_sec=5.0)
    assert wait_until(lambda: True, harness, odom_x=2.0)
    time.sleep(0.1)
    replan_future = replan_client.call_async(Trigger.Request())
    assert wait_until(replan_future.done, harness, odom_x=2.0)
    assert replan_future.result().success

    expected = [
        'pause:true', 'clear_route', 'local', 'enable', 'engage', 'pause:false']
    assert wait_until(lambda: harness.events[:6] == expected, harness, odom_x=2.0)


def test_rear_warning_stop_recovery_and_goal_yaw_abort(running_system):
    harness = running_system
    result = send_goal(harness, x=-1.0)
    assert result.success
    assert wait_until(lambda: 'pause:false' in harness.events, harness)

    # Rear warning STOP (3) enters SAFETY_HOLD (state 2).
    assert wait_until(
        lambda: bool(harness.states) and harness.states[-1] == 2,
        harness,
        odom_x=-0.3,
        rear_warning=3)
    # Recovering to SAFE (0) returns to TRACKING (state 1).
    assert wait_until(
        lambda: bool(harness.states) and harness.states[-1] == 1,
        harness,
        odom_x=-0.3,
        rear_warning=0)

    # Stopping inside stop_trigger_distance with yaw error > tolerance (0.15 > 0.02) aborts
    # cleanly instead of deadlocking and returns to AUTONOMOUS.
    assert wait_until(
        lambda: (
            bool(harness.states) and
            harness.states[-1] == 4 and
            'stop' in harness.events and
            harness.events[-1] == 'pause:false'
        ),
        harness,
        timeout=5.0,
        odom_x=-1.0,
        odom_yaw=0.15,
        rear_warning=0)


def test_external_stop_aborts_reversing_without_fighting_mode(running_system):
    harness = running_system
    result = send_goal(harness, x=-1.0)
    assert result.success
    assert wait_until(lambda: 'pause:false' in harness.events, harness)
    assert wait_until(lambda: harness.op_mode_pub.get_subscription_count() > 0, harness)

    events_before_stop = len(harness.events)
    harness.publish_operation_mode(OperationModeState.STOP, enabled=True, in_transition=False)
    assert wait_until(
        lambda: bool(harness.states) and harness.states[-1] == 4,
        harness,
        timeout=3.0,
        odom_x=-0.2)
    time.sleep(0.2)
    assert 'autonomous' not in harness.events[events_before_stop:]


def test_stuck_watchdog_aborts_stalled_reverse_and_publishes_diagnostics(running_system):
    harness = running_system
    result = send_goal(harness, x=-1.0)
    assert result.success
    assert wait_until(lambda: 'pause:false' in harness.events, harness)

    # Keep odometry stationary at x=0.0 beyond safety.max_stuck_time (0.8s).
    assert wait_until(
        lambda: (
            bool(harness.states) and
            harness.states[-1] == 4 and
            'stop' in harness.events and
            harness.events[-1] == 'pause:false'
        ),
        harness,
        timeout=5.0,
        odom_x=0.0,
        rear_warning=0)
    assert wait_until(
        lambda: any('reverse_controller_status' in st.name for st in harness.diagnostics),
        harness,
        timeout=3.0,
        odom_x=0.0)


def test_optional_auto_return_falls_back_to_stop_when_auto_unavailable():
    rclpy.init()
    harness = AutowareServiceHarness()
    harness.autonomous_not_available = True
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(harness.node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    executable = (
        Path(get_package_prefix(PACKAGE)) / 'lib' / PACKAGE /
        f'{PACKAGE}_node_exe')
    process = subprocess.Popen(
        [
            str(executable), '--ros-args',
            '-p', 'safety.odometry_timeout:=2.0',
            '-p', 'mode_handoff.return_to_autonomous_after_stop:=true',
        ],
        env=os.environ.copy())
    try:
        result = send_goal(harness, x=-1.0)
        assert result.success
        assert wait_until(lambda: 'pause:false' in harness.events, harness)
        expected = [
            'pause:true', 'clear_route', 'local', 'enable', 'engage', 'pause:false',
            'pause:true', 'clear_route', 'stop', 'autonomous:not_available', 'pause:false']
        assert wait_until(
            lambda: harness.events[:11] == expected,
            harness,
            timeout=5.0,
            odom_x=-1.0,
            rear_warning=0)
        assert harness.states[-1] == 3
    finally:
        process.terminate()
        process.wait(timeout=10)
        executor.shutdown()
        harness.node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2)


def test_hanging_service_request_times_out_and_retries(running_system):
    harness = running_system
    harness.local_hang_once = True
    result = send_goal(harness, x=-1.0)
    assert result.success

    expected = [
        'pause:true', 'clear_route', 'local:hang', 'local',
        'enable', 'engage', 'pause:false']
    assert wait_until(
        lambda: harness.events[:7] == expected,
        harness,
        timeout=5.0)


def test_stale_odometry_header_stamp_triggers_safety_hold(running_system):
    harness = running_system
    result = send_goal(harness, x=-1.0)
    assert result.success
    assert wait_until(lambda: 'pause:false' in harness.events, harness)

    # Receipt is fresh (20 Hz), but header.stamp is 5.0 s old (> odometry_timeout 2.0 s).
    assert wait_until(
        lambda: bool(harness.states) and harness.states[-1] == 2,
        harness,
        timeout=3.0,
        odom_x=-0.3,
        odom_stamp_offset_sec=-5.0,
        rear_warning=0)
    # Fresh header.stamp recovers to TRACKING (1).
    assert wait_until(
        lambda: bool(harness.states) and harness.states[-1] == 1,
        harness,
        timeout=3.0,
        odom_x=-0.3,
        odom_stamp_offset_sec=0.0,
        rear_warning=0)
