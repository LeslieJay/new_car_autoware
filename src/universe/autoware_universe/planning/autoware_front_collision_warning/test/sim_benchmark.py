#!/usr/bin/env python3
# Copyright 2026 BYD
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""L2 9-scenario simulation benchmark for autoware_front_collision_warning.

Compares legacy didrive_front_collision_warning baseline logic against the real
compiled autoware_front_collision_warning node under identical /clock, /tf,
TrackedObjects, VelocityReport, and ControlModeReport streams.
"""

import math
import os
import signal
import subprocess
import sys
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point32, TransformStamped
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray
from autoware_control_msgs.msg import SafetyState
from autoware_perception_msgs.msg import (
    ObjectClassification,
    Shape,
    TrackedObject,
    TrackedObjectKinematics,
    TrackedObjects,
)
from autoware_vehicle_msgs.msg import ControlModeReport, VelocityReport


EGO_FRONT_OFFSET = 1.554
EGO_HALF_WIDTH = 0.6525
LATERAL_MARGIN = 0.5
MAX_GAP = 8.0
CRITICAL_GAP = 1.5
MIN_CLOSING = 0.2
MAX_TTC = 3.0


def yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


def to_time_msg(sec_float: float) -> TimeMsg:
    sec = int(math.floor(sec_float))
    nanosec = int(round((sec_float - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return TimeMsg(sec=sec, nanosec=nanosec)


def base_to_map(
    x_b: float, y_b: float, yaw_b: float, ego_x: float, ego_y: float, ego_yaw: float
) -> Tuple[float, float, float]:
    c = math.cos(ego_yaw)
    s = math.sin(ego_yaw)
    x_m = ego_x + c * x_b - s * y_b
    y_m = ego_y + s * x_b + c * y_b
    yaw_m = yaw_b + ego_yaw
    return x_m, y_m, yaw_m


def legacy_baseline_eval(
    frame_id: str,
    label: int,
    shape_type: int,
    x_b: float,
    y_b: float,
    yaw_b: float,
    length: float,
    width: float,
    vx_local: float,
    vy_local: float,
    ego_v: float,
    autonomous: bool,
    base_frame_only: bool = True,
) -> bool:
    """Exact replica of original didrive_front_collision_warning logic."""
    if not autonomous or abs(ego_v) > 0.1:
        return False
    if base_frame_only and frame_id != "base_link":
        return False
    if label not in (
        ObjectClassification.CAR,
        ObjectClassification.TRUCK,
        ObjectClassification.BUS,
        ObjectClassification.TRAILER,
    ):
        return False
    if shape_type == Shape.POLYGON:
        # Original node read shape.dimensions.x/y which is 0 for pure polygon.
        return False
    if length <= 0.0 or width <= 0.0:
        return False
    half_x = 0.5 * (abs(math.cos(yaw_b)) * length + abs(math.sin(yaw_b)) * width)
    half_y = 0.5 * (abs(math.sin(yaw_b)) * length + abs(math.cos(yaw_b)) * width)
    gap = max(0.0, x_b - half_x - EGO_FRONT_OFFSET)
    vx_base = math.cos(yaw_b) * vx_local - math.sin(yaw_b) * vy_local
    closing = ego_v - vx_base
    if (
        x_b + half_x <= EGO_FRONT_OFFSET
        or abs(y_b) - half_y > EGO_HALF_WIDTH + LATERAL_MARGIN
        or gap > MAX_GAP
        or closing < MIN_CLOSING
    ):
        return False
    ttc = gap / closing
    if ttc > MAX_TTC and gap > CRITICAL_GAP:
        return False
    return True


@dataclass
class ScenarioResult:
    name: str
    expected_alert: bool
    legacy_alert_map: bool
    legacy_alert_if_base: bool
    new_alert: bool
    new_first_alert_t: Optional[float]
    new_transitions: int
    new_cleared_ok: bool
    marker_received: bool
    passed: bool


class BenchmarkDriver(Node):
    def __init__(self) -> None:
        super().__init__("fcw_benchmark_driver")
        qos = QoSProfile(depth=10)
        self.clock_pub = self.create_publisher(Clock, "/clock", qos)
        self.tf_pub = self.create_publisher(TFMessage, "/tf", qos)
        self.obj_pub = self.create_publisher(
            TrackedObjects, "/perception/object_recognition/tracking/objects", qos
        )
        self.vel_pub = self.create_publisher(
            VelocityReport, "/vehicle/status/velocity_status", qos
        )
        self.mode_pub = self.create_publisher(
            ControlModeReport, "/vehicle/status/control_mode", qos
        )

        self.latest_state: int = SafetyState.NORMAL
        self.state_history: List[Tuple[float, int, float]] = []
        self.marker_count: int = 0
        self.sim_t: float = 10.0

        self.create_subscription(
            SafetyState, "/perception/vehicel_distance_judge/state", self._on_state, qos
        )
        self.create_subscription(
            MarkerArray, "/front_collision_warning/debug/markers", self._on_markers, qos
        )

    def _on_state(self, msg: SafetyState) -> None:
        self.latest_state = msg.current_state
        self.state_history.append((self.sim_t, msg.current_state, msg.distance))

    def _on_markers(self, msg: MarkerArray) -> None:
        if msg.markers:
            self.marker_count += 1

    def step(
        self,
        dt: float,
        ego_x: float,
        ego_y: float,
        ego_yaw: float,
        ego_v: float,
        autonomous: bool,
        objects_msg: Optional[TrackedObjects],
    ) -> None:
        self.sim_t += dt
        stamp = to_time_msg(self.sim_t)

        clk = Clock()
        clk.clock = stamp
        self.clock_pub.publish(clk)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = "map"
        tf.child_frame_id = "base_link"
        tf.transform.translation.x = ego_x
        tf.transform.translation.y = ego_y
        qx, qy, qz, qw = yaw_to_quat(ego_yaw)
        tf.transform.rotation.x = qx
        tf.transform.rotation.y = qy
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_pub.publish(TFMessage(transforms=[tf]))

        vel = VelocityReport()
        vel.header.stamp = stamp
        vel.header.frame_id = "base_link"
        vel.longitudinal_velocity = float(ego_v)
        self.vel_pub.publish(vel)

        mode = ControlModeReport()
        mode.stamp = stamp
        mode.mode = ControlModeReport.AUTONOMOUS if autonomous else ControlModeReport.MANUAL
        self.mode_pub.publish(mode)

        if objects_msg is not None:
            objects_msg.header.stamp = stamp
            self.obj_pub.publish(objects_msg)

        # Allow node timer and callbacks to process this sim step.
        end_wall = time.monotonic() + 0.035
        while time.monotonic() < end_wall:
            rclpy.spin_once(self, timeout_sec=0.005)

    def make_object_msg(
        self,
        frame_id: str,
        x: float,
        y: float,
        yaw: float,
        length: float,
        width: float,
        vx_local: float,
        vy_local: float,
        label: int = ObjectClassification.CAR,
        shape_type: int = Shape.BOUNDING_BOX,
        is_stationary: bool = False,
    ) -> TrackedObjects:
        msg = TrackedObjects()
        msg.header.frame_id = frame_id
        obj = TrackedObject()
        obj.object_id.uuid = list(range(1, 17))
        cls = ObjectClassification()
        cls.label = label
        cls.probability = 0.9 if label != ObjectClassification.UNKNOWN else 0.0
        obj.classification.append(cls)

        obj.kinematics.pose_with_covariance.pose.position.x = x
        obj.kinematics.pose_with_covariance.pose.position.y = y
        qx, qy, qz, qw = yaw_to_quat(yaw)
        obj.kinematics.pose_with_covariance.pose.orientation.x = qx
        obj.kinematics.pose_with_covariance.pose.orientation.y = qy
        obj.kinematics.pose_with_covariance.pose.orientation.z = qz
        obj.kinematics.pose_with_covariance.pose.orientation.w = qw
        obj.kinematics.twist_with_covariance.twist.linear.x = vx_local
        obj.kinematics.twist_with_covariance.twist.linear.y = vy_local
        obj.kinematics.orientation_availability = TrackedObjectKinematics.AVAILABLE
        obj.kinematics.is_stationary = is_stationary

        obj.shape.type = shape_type
        if shape_type == Shape.POLYGON:
            hx, hy = 0.5 * length, 0.5 * width
            obj.shape.footprint.points = [
                Point32(x=-hx, y=-hy, z=0.0),
                Point32(x=hx, y=-hy, z=0.0),
                Point32(x=hx, y=hy, z=0.0),
                Point32(x=-hx, y=hy, z=0.0),
            ]
        else:
            obj.shape.dimensions.x = length
            obj.shape.dimensions.y = width
            obj.shape.dimensions.z = 1.5

        msg.objects.append(obj)
        return msg

    def reset_between_scenarios(self) -> None:
        empty = TrackedObjects()
        empty.header.frame_id = "map"
        for _ in range(8):
            self.step(0.1, 0.0, 0.0, 0.0, 0.0, False, empty)
        self.state_history.clear()
        self.marker_count = 0

    def run_scenario(
        self,
        name: str,
        expected_alert: bool,
        duration: float,
        frame_fn,
        expect_clear_at_end: bool = False,
    ) -> ScenarioResult:
        self.reset_between_scenarios()
        ego_x, ego_y, ego_yaw = 100.0, -50.0, math.pi / 2.0
        dt = 0.1
        # Warm up ego_stop_hold_time (0.6 s) with empty objects.
        empty = TrackedObjects()
        empty.header.frame_id = "map"
        for _ in range(7):
            self.step(dt, ego_x, ego_y, ego_yaw, 0.0, True, empty)

        t0 = self.sim_t
        self.state_history.clear()
        legacy_map_hit = False
        legacy_base_hit = False

        steps = int(round(duration / dt))
        for k in range(steps):
            t = k * dt
            spec = frame_fn(t)
            ego_v = spec.get("ego_v", 0.0)
            autonomous = spec.get("autonomous", True)
            if spec.get("drop", False):
                obj_msg = None
            elif spec.get("empty", False):
                obj_msg = TrackedObjects()
                obj_msg.header.frame_id = "map"
            else:
                x_b = spec["x_b"]
                y_b = spec["y_b"]
                yaw_b = spec["yaw_b"]
                length = spec["length"]
                width = spec["width"]
                vx_l = spec["vx_l"]
                vy_l = spec["vy_l"]
                label = spec.get("label", ObjectClassification.CAR)
                shape_type = spec.get("shape_type", Shape.BOUNDING_BOX)
                is_stat = spec.get("is_stationary", False)
                frame_id = spec.get("frame_id", "map")

                if legacy_baseline_eval(
                    frame_id, label, shape_type, x_b, y_b, yaw_b, length, width,
                    vx_l, vy_l, ego_v, autonomous, base_frame_only=True
                ):
                    legacy_map_hit = True
                if legacy_baseline_eval(
                    frame_id, label, shape_type, x_b, y_b, yaw_b, length, width,
                    vx_l, vy_l, ego_v, autonomous, base_frame_only=False
                ):
                    legacy_base_hit = True

                if frame_id == "map":
                    xm, ym, yawm = base_to_map(x_b, y_b, yaw_b, ego_x, ego_y, ego_yaw)
                    obj_msg = self.make_object_msg(
                        "map", xm, ym, yawm, length, width, vx_l, vy_l, label, shape_type, is_stat
                    )
                else:
                    obj_msg = self.make_object_msg(
                        frame_id, x_b, y_b, yaw_b, length, width, vx_l, vy_l, label, shape_type, is_stat
                    )

            self.step(dt, ego_x, ego_y, ego_yaw, ego_v, autonomous, obj_msg)

        alert_times = [ts - t0 for ts, st, _ in self.state_history if st != SafetyState.NORMAL]
        new_alert = len(alert_times) > 0
        first_t = alert_times[0] if alert_times else None
        transitions = 0
        prev = SafetyState.NORMAL
        for _, st, _ in self.state_history:
            if st != prev:
                transitions += 1
                prev = st

        cleared_ok = (self.latest_state == SafetyState.NORMAL) if expect_clear_at_end else True
        passed = (new_alert == expected_alert) and cleared_ok
        if name == "S6_perception_dropout":
            # Should turn ON once and stay ON without flickering off during 200 ms dropout.
            passed = passed and (transitions == 1)

        return ScenarioResult(
            name=name,
            expected_alert=expected_alert,
            legacy_alert_map=legacy_map_hit,
            legacy_alert_if_base=legacy_base_hit,
            new_alert=new_alert,
            new_first_alert_t=first_t,
            new_transitions=transitions,
            new_cleared_ok=cleared_ok,
            marker_received=self.marker_count > 0,
            passed=passed,
        )


def main() -> int:
    vehicle_info_yaml = (
        "/home/nvidia/autoware/src/launcher/autoware_launch/vehicle/"
        "byd_vehicle_launch/byd_vehicle_description/config/vehicle_info.param.yaml"
    )
    launch_cmd = [
        "ros2",
        "launch",
        "autoware_front_collision_warning",
        "front_collision_warning.launch.xml",
        f"vehicle_info_param_file:={vehicle_info_yaml}",
        "use_sim_time:=true",
    ]
    proc = subprocess.Popen(
        launch_cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        preexec_fn=os.setsid,
    )
    time.sleep(2.5)
    if proc.poll() is not None:
        out = proc.stdout.read().decode("utf-8", errors="ignore") if proc.stdout else ""
        print(f"ERROR: node exited prematurely:\n{out}", file=sys.stderr)
        return 1

    rclpy.init()
    driver = BenchmarkDriver()
    results: List[ScenarioResult] = []
    try:
        # S1: map frame head-on approaching at 2.0 m/s
        results.append(
            driver.run_scenario(
                "S1_map_frame_head_on",
                True,
                1.5,
                lambda t: {
                    "x_b": 7.5 - 2.0 * t,
                    "y_b": 0.0,
                    "yaw_b": math.pi,
                    "length": 4.0,
                    "width": 1.8,
                    "vx_l": 2.0,
                    "vy_l": 0.0,
                },
            )
        )
        # S2: critical gap slow approaching (0.25 m/s, gap < 1.5 m)
        results.append(
            driver.run_scenario(
                "S2_critical_gap_slow",
                True,
                1.5,
                lambda t: {
                    "x_b": 4.5 - 0.25 * t,
                    "y_b": 0.0,
                    "yaw_b": math.pi,
                    "length": 4.0,
                    "width": 1.8,
                    "vx_l": 0.25,
                    "vy_l": 0.0,
                },
            )
        )
        # S3: crossing vehicle leaving corridor fast (legacy 1D AABB false positive)
        results.append(
            driver.run_scenario(
                "S3_crossing_leaving",
                False,
                1.2,
                lambda t: {
                    "x_b": 6.5 - 0.35 * t,
                    "y_b": 0.5 + 2.5 * t,
                    "yaw_b": math.pi / 2.0,
                    "length": 4.0,
                    "width": 1.8,
                    "vx_l": 2.5,
                    "vy_l": 0.35,
                },
            )
        )
        # S4: adjacent lane 45 deg angled 6 m truck (legacy AABB bloat false positive)
        results.append(
            driver.run_scenario(
                "S4_adjacent_angled_truck",
                False,
                1.2,
                lambda t: {
                    "x_b": 6.0 - 0.5 * t,
                    "y_b": 3.2,
                    "yaw_b": math.pi / 4.0,
                    "length": 6.0,
                    "width": 2.2,
                    "vx_l": -0.5 * math.cos(math.pi / 4.0),
                    "vy_l": 0.5 * math.sin(math.pi / 4.0),
                },
            )
        )
        # S5: oblique cut-in from outside corridor toward ego front
        results.append(
            driver.run_scenario(
                "S5_oblique_cut_in",
                True,
                1.2,
                lambda t: {
                    "x_b": 5.5 + 2.2 * math.cos(-2.4) * t,
                    "y_b": 2.4 + 2.2 * math.sin(-2.4) * t,
                    "yaw_b": -2.4,
                    "length": 4.0,
                    "width": 1.8,
                    "vx_l": 2.2,
                    "vy_l": 0.0,
                },
            )
        )
        # S6: perception dropout for 200 ms mid-approach (must stay ON without flicker)
        results.append(
            driver.run_scenario(
                "S6_perception_dropout",
                True,
                1.8,
                lambda t: {"drop": True}
                if (0.75 <= t <= 0.95)
                else {
                    "x_b": 7.5 - 2.0 * t,
                    "y_b": 0.0,
                    "yaw_b": math.pi,
                    "length": 4.0,
                    "width": 1.8,
                    "vx_l": 2.0,
                    "vy_l": 0.0,
                },
            )
        )
        # S7: alert then ego exits AUTONOMOUS -> must clear immediately
        results.append(
            driver.run_scenario(
                "S7_exit_auto_or_moving",
                True,
                1.6,
                lambda t: {
                    "x_b": 7.0 - 2.0 * t,
                    "y_b": 0.0,
                    "yaw_b": math.pi,
                    "length": 4.0,
                    "width": 1.8,
                    "vx_l": 2.0,
                    "vy_l": 0.0,
                    "autonomous": t < 0.9,
                },
                expect_clear_at_end=True,
            )
        )
        # S8: UNKNOWN + POLYGON forklift approaching
        results.append(
            driver.run_scenario(
                "S8_unknown_polygon_forklift",
                True,
                1.4,
                lambda t: {
                    "x_b": 6.5 - 1.8 * t,
                    "y_b": 0.0,
                    "yaw_b": math.pi,
                    "length": 2.5,
                    "width": 1.2,
                    "vx_l": 1.8,
                    "vy_l": 0.0,
                    "label": ObjectClassification.UNKNOWN,
                    "shape_type": Shape.POLYGON,
                },
            )
        )
        # S9: close static vehicle (0.8 m gap) then retreating (+0.5 m/s) -> no alert
        results.append(
            driver.run_scenario(
                "S9_close_static_and_retreating",
                False,
                1.4,
                lambda t: {
                    "x_b": 4.35 + (0.5 * (t - 0.6) if t > 0.6 else 0.0),
                    "y_b": 0.0,
                    "yaw_b": 0.0,
                    "length": 4.0,
                    "width": 1.8,
                    "vx_l": 0.5 if t > 0.6 else 0.0,
                    "vy_l": 0.0,
                    "is_stationary": t <= 0.6,
                },
            )
        )
    finally:
        driver.destroy_node()
        rclpy.shutdown()
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=3.0)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass

    print("\n| Scenario | Expected | Legacy(map) | Legacy(if base) | New Node | FirstAlert(s) | Transitions | Markers | Pass |")
    print("| --- | --- | --- | --- | --- | --- | --- | --- | --- |")
    tp = fn = fp = tn = 0
    for r in results:
        if r.expected_alert:
            if r.new_alert:
                tp += 1
            else:
                fn += 1
        else:
            if r.new_alert:
                fp += 1
            else:
                tn += 1
        t_str = f"{r.new_first_alert_t:.2f}" if r.new_first_alert_t is not None else "-"
        print(
            f"| {r.name} | {r.expected_alert} | {r.legacy_alert_map} | "
            f"{r.legacy_alert_if_base} | {r.new_alert} | {t_str} | "
            f"{r.new_transitions} | {r.marker_received} | {'PASS' if r.passed else 'FAIL'} |"
        )

    tpr = tp / (tp + fn) * 100.0 if (tp + fn) else 100.0
    fpr = fp / (fp + tn) * 100.0 if (fp + tn) else 0.0
    all_pass = all(r.passed for r in results)
    print(f"\nSUMMARY: passed={sum(r.passed for r in results)}/{len(results)}, TPR={tpr:.1f}%, FPR={fpr:.1f}%")
    return 0 if all_pass else 1


if __name__ == "__main__":
    sys.exit(main())
