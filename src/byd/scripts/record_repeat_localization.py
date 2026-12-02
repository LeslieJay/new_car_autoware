#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
record_repeat_localization.py
================================================================================
重复定位精度测试数据记录脚本。

功能：
1. 订阅 /localization/kinematic_state (nav_msgs/msg/Odometry)。
2. 交互式输入点位编号（如 1, P1, A01），回车后立即记录当前最新一帧定位数据到 CSV。
3. 每条记录立即落盘（flush），防止现场测试意外中断丢失数据。
4. 同一编号多次记录时，实时计算并显示该点位的重复性统计（位置极差/标准差、航向极差/标准差）。
5. 支持常用交互命令：
   - 直接输入点位编号并回车：记录当前定位数据
   - stat：查看当前各点位重复定位统计汇总
   - undo：撤销刚刚误录的最后一条记录
   - q / quit / exit：退出并输出汇总报告

用法：
  source /opt/ros/humble/setup.bash
  python3 /home/nvidia/autoware/src/byd/scripts/record_repeat_localization.py
  # 指定输出文件（支持断点续录/追加）：
  python3 /home/nvidia/autoware/src/byd/scripts/record_repeat_localization.py -o /home/nvidia/autoware/log/repeat_localization/test1.csv
================================================================================
"""

import argparse
import csv
import math
import os
import sys
import threading
import time
from collections import defaultdict
from datetime import datetime, timedelta, timezone

try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
except ImportError as exc:
    print(f"[ERROR] 无法导入 ROS2 Python 依赖 ({exc})，请先执行: source /opt/ros/humble/setup.bash", file=sys.stderr)
    sys.exit(1)

TZ_SHANGHAI = timezone(timedelta(hours=8))

CSV_HEADERS = [
    "record_seq",
    "point_id",
    "point_repeat_idx",
    "local_time",
    "msg_stamp_sec",
    "frame_id",
    "child_frame_id",
    "x",
    "y",
    "z",
    "qx",
    "qy",
    "qz",
    "qw",
    "roll_deg",
    "pitch_deg",
    "yaw_rad",
    "yaw_deg",
    "std_x_m",
    "std_y_m",
    "std_xy_m",
    "std_yaw_deg",
    "vx_mps",
    "vy_mps",
    "vz_mps",
    "speed_mps",
    "wx_radps",
    "wy_radps",
    "wz_radps",
    "msg_age_sec",
]


def quat_to_euler_rad(q):
    """四元数转欧拉角 (roll, pitch, yaw)，单位：弧度。"""
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def wrap_deg_180(deg):
    """将角度归一化到 [-180, 180)。"""
    return (deg + 180.0) % 360.0 - 180.0


def circular_mean_and_diffs_deg(angles_deg):
    """计算角度列表的圆均值与各样本相对圆均值的有符号偏差 (deg)。"""
    rads = [math.radians(a) for a in angles_deg]
    mean_sin = sum(math.sin(r) for r in rads) / len(rads)
    mean_cos = sum(math.cos(r) for r in rads) / len(rads)
    mean_deg = math.degrees(math.atan2(mean_sin, mean_cos))
    diffs = [wrap_deg_180(a - mean_deg) for a in angles_deg]
    return mean_deg, diffs


def compute_point_stats(rows):
    """计算同一 point_id 多条样本的重复定位统计指标。"""
    n = len(rows)
    xs = [float(r["x"]) for r in rows]
    ys = [float(r["y"]) for r in rows]
    zs = [float(r["z"]) for r in rows]
    yaws = [float(r["yaw_deg"]) for r in rows]

    mean_x = sum(xs) / n
    mean_y = sum(ys) / n
    mean_z = sum(zs) / n
    mean_yaw, yaw_diffs = circular_mean_and_diffs_deg(yaws)

    dxs = [x - mean_x for x in xs]
    dys = [y - mean_y for y in ys]
    radial_errs = [math.hypot(dx, dy) for dx, dy in zip(dxs, dys)]

    denom = n - 1 if n > 1 else 1
    std_x = math.sqrt(sum(dx * dx for dx in dxs) / denom) if n > 1 else 0.0
    std_y = math.sqrt(sum(dy * dy for dy in dys) / denom) if n > 1 else 0.0
    std_xy = math.sqrt(sum(r * r for r in radial_errs) / denom) if n > 1 else 0.0
    std_yaw = math.sqrt(sum(d * d for d in yaw_diffs) / denom) if n > 1 else 0.0

    max_radial = max(radial_errs) if radial_errs else 0.0
    range_x = max(xs) - min(xs)
    range_y = max(ys) - min(ys)
    range_yaw = max(yaw_diffs) - min(yaw_diffs) if yaw_diffs else 0.0

    return {
        "count": n,
        "mean_x": mean_x,
        "mean_y": mean_y,
        "mean_z": mean_z,
        "mean_yaw_deg": mean_yaw,
        "std_x_m": std_x,
        "std_y_m": std_y,
        "std_xy_m": std_xy,
        "std_yaw_deg": std_yaw,
        "max_radial_m": max_radial,
        "range_x_m": range_x,
        "range_y_m": range_y,
        "range_yaw_deg": range_yaw,
    }


class KinematicStateListener(Node):
    """订阅 /localization/kinematic_state 并缓存最新一帧消息。"""

    def __init__(self, topic_name: str):
        super().__init__("repeat_localization_recorder")
        self._lock = threading.Lock()
        self._latest_msg = None
        self._latest_recv_mono = None
        self._msg_count = 0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(Odometry, topic_name, self._on_odom, qos)

    def _on_odom(self, msg: Odometry):
        now_mono = time.monotonic()
        with self._lock:
            self._latest_msg = msg
            self._latest_recv_mono = now_mono
            self._msg_count += 1

    def get_latest(self):
        with self._lock:
            if self._latest_msg is None:
                return None, None, self._msg_count
            age = time.monotonic() - self._latest_recv_mono
            return self._latest_msg, age, self._msg_count


def extract_row(msg: Odometry, age_sec: float, record_seq: int, point_id: str, point_repeat_idx: int):
    """从 Odometry 消息提取字典行。"""
    pos = msg.pose.pose.position
    ori = msg.pose.pose.orientation
    roll, pitch, yaw = quat_to_euler_rad(ori)

    cov = msg.pose.covariance
    var_x = max(float(cov[0]), 0.0) if len(cov) >= 36 else 0.0
    var_y = max(float(cov[7]), 0.0) if len(cov) >= 36 else 0.0
    var_yaw = max(float(cov[35]), 0.0) if len(cov) >= 36 else 0.0

    lin = msg.twist.twist.linear
    ang = msg.twist.twist.angular
    speed = math.hypot(lin.x, lin.y)
    stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    local_time = datetime.now(TZ_SHANGHAI).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]

    return {
        "record_seq": record_seq,
        "point_id": point_id,
        "point_repeat_idx": point_repeat_idx,
        "local_time": local_time,
        "msg_stamp_sec": f"{stamp_sec:.6f}",
        "frame_id": msg.header.frame_id,
        "child_frame_id": msg.child_frame_id,
        "x": f"{pos.x:.6f}",
        "y": f"{pos.y:.6f}",
        "z": f"{pos.z:.6f}",
        "qx": f"{ori.x:.6f}",
        "qy": f"{ori.y:.6f}",
        "qz": f"{ori.z:.6f}",
        "qw": f"{ori.w:.6f}",
        "roll_deg": f"{math.degrees(roll):.4f}",
        "pitch_deg": f"{math.degrees(pitch):.4f}",
        "yaw_rad": f"{yaw:.6f}",
        "yaw_deg": f"{math.degrees(yaw):.4f}",
        "std_x_m": f"{math.sqrt(var_x):.5f}",
        "std_y_m": f"{math.sqrt(var_y):.5f}",
        "std_xy_m": f"{math.sqrt(var_x + var_y):.5f}",
        "std_yaw_deg": f"{math.degrees(math.sqrt(var_yaw)):.4f}",
        "vx_mps": f"{lin.x:.4f}",
        "vy_mps": f"{lin.y:.4f}",
        "vz_mps": f"{lin.z:.4f}",
        "speed_mps": f"{speed:.4f}",
        "wx_radps": f"{ang.x:.5f}",
        "wy_radps": f"{ang.y:.5f}",
        "wz_radps": f"{ang.z:.5f}",
        "msg_age_sec": f"{age_sec:.3f}",
    }


def rewrite_csv(csv_path: str, rows: list):
    """完整重写 CSV（用于 undo 撤销最后一条记录）。"""
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_HEADERS)
        writer.writeheader()
        writer.writerows(rows)
        f.flush()


def print_summary(rows: list):
    """打印按点位编号分组的重复定位精度统计表。"""
    if not rows:
        print("\n[汇总] 暂无已记录数据。")
        return

    grouped = defaultdict(list)
    for r in rows:
        grouped[r["point_id"]].append(r)

    print("\n" + "=" * 96)
    print(f"{'点位':<12} {'次数':>4} {'均值X(m)':>12} {'均值Y(m)':>12} {'均值Yaw(deg)':>13} "
          f"{'XY标准差(cm)':>12} {'最大径向偏差(cm)':>16} {'Yaw极差(deg)':>13}")
    print("-" * 96)
    for pid, pid_rows in grouped.items():
        st = compute_point_stats(pid_rows)
        print(
            f"{pid:<12} {st['count']:>4d} "
            f"{st['mean_x']:>12.4f} {st['mean_y']:>12.4f} {st['mean_yaw_deg']:>13.3f} "
            f"{st['std_xy_m'] * 100:>12.2f} {st['max_radial_m'] * 100:>16.2f} {st['range_yaw_deg']:>13.3f}"
        )
    print("=" * 96)


def parse_args():
    parser = argparse.ArgumentParser(description="重复定位精度测试数据记录脚本")
    parser.add_argument(
        "--topic",
        default="/localization/kinematic_state",
        help="订阅的里程计话题 (默认: /localization/kinematic_state)",
    )
    parser.add_argument(
        "-o",
        "--output",
        default=None,
        help="输出 CSV 文件路径；若不指定则自动保存到 /home/nvidia/autoware/log/repeat_localization/",
    )
    parser.add_argument(
        "--max-age",
        type=float,
        default=1.0,
        help="允许的最大消息延迟秒数，超过则提示告警 (默认: 1.0 s)",
    )
    return parser.parse_args()


def main():
    args = parse_args()

    if args.output:
        csv_path = os.path.abspath(args.output)
        os.makedirs(os.path.dirname(csv_path), exist_ok=True)
    else:
        log_dir = "/home/nvidia/autoware/log/repeat_localization"
        os.makedirs(log_dir, exist_ok=True)
        ts = datetime.now(TZ_SHANGHAI).strftime("%Y%m%d_%H%M%S")
        csv_path = os.path.join(log_dir, f"repeat_localization_{ts}.csv")

    existing_rows = []
    if os.path.exists(csv_path) and os.path.getsize(csv_path) > 0:
        with open(csv_path, "r", newline="", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            existing_rows = list(reader)
        print(f"[INFO] 检测到已有文件，将追加记录 (已有 {len(existing_rows)} 条): {csv_path}")
    else:
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_HEADERS)
            writer.writeheader()
        print(f"[INFO] 新建记录文件: {csv_path}")

    point_counts = defaultdict(int)
    for r in existing_rows:
        point_counts[r["point_id"]] += 1

    rclpy.init()
    node = KinematicStateListener(args.topic)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _spin_worker():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    spin_thread = threading.Thread(target=_spin_worker, daemon=True)
    spin_thread.start()

    print(f"[INFO] 已订阅话题: {args.topic}")
    print("[INFO] 正在等待第一帧定位消息...")
    wait_start = time.monotonic()
    while time.monotonic() - wait_start < 3.0:
        msg, _, _ = node.get_latest()
        if msg is not None:
            print("[INFO] 已收到定位数据，可以开始测试。")
            break
        time.sleep(0.1)
    else:
        print(f"[WARN] 3 秒内未收到 {args.topic} 消息，仍可等待话题上线后再输入编号记录。")

    print("\n操作说明：输入点位编号（如 1、P1）并回车即刻记录；输入 stat 查看汇总，undo 撤销上一条，q 退出。\n")

    try:
        while rclpy.ok():
            try:
                raw = input("请输入点位编号 (stat/undo/q): ").strip()
            except EOFError:
                break

            if not raw:
                continue

            cmd = raw.lower()
            if cmd in ("q", "quit", "exit"):
                break
            if cmd == "stat":
                print_summary(existing_rows)
                continue
            if cmd == "undo":
                if not existing_rows:
                    print("[WARN] 当前没有可撤销的记录。")
                    continue
                removed = existing_rows.pop()
                point_counts[removed["point_id"]] = max(0, point_counts[removed["point_id"]] - 1)
                rewrite_csv(csv_path, existing_rows)
                print(
                    f"[UNDO] 已撤销第 {removed['record_seq']} 条: "
                    f"point_id={removed['point_id']} (第 {removed['point_repeat_idx']} 次)"
                )
                continue

            msg, age_sec, msg_count = node.get_latest()
            if msg is None:
                print(f"[ERROR] 尚未收到 {args.topic} 的任何消息，未记录！请检查定位节点是否运行。")
                continue

            if age_sec > args.max_age:
                print(
                    f"[WARN] 当前最新定位消息已滞后 {age_sec:.2f} s (阈值 {args.max_age:.2f} s)！"
                )
                confirm = input("数据可能已过期，是否仍要记录？(y/N): ").strip().lower()
                if confirm not in ("y", "yes"):
                    print("[INFO] 已取消本次记录。")
                    continue

            point_id = raw
            record_seq = len(existing_rows) + 1
            point_counts[point_id] += 1
            repeat_idx = point_counts[point_id]

            row = extract_row(msg, age_sec, record_seq, point_id, repeat_idx)
            with open(csv_path, "a", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=CSV_HEADERS)
                writer.writerow(row)
                f.flush()
            existing_rows.append(row)

            speed = float(row["speed_mps"])
            speed_warn = " [注意: 车辆仍在移动!]" if speed > 0.03 else ""
            print(
                f"[OK #{record_seq}] 点位={point_id} (第{repeat_idx}次) | "
                f"x={row['x']}, y={row['y']}, z={row['z']}, yaw={row['yaw_deg']}° | "
                f"车速={speed:.3f} m/s, 延迟={age_sec*1000:.0f} ms{speed_warn}"
            )

            pid_rows = [r for r in existing_rows if r["point_id"] == point_id]
            if len(pid_rows) >= 2:
                st = compute_point_stats(pid_rows)
                print(
                    f"     └─ [{point_id} 重复性 n={st['count']}] "
                    f"XY标准差={st['std_xy_m']*100:.2f} cm, "
                    f"最大径向偏差={st['max_radial_m']*100:.2f} cm, "
                    f"X极差={st['range_x_m']*100:.2f} cm, Y极差={st['range_y_m']*100:.2f} cm, "
                    f"Yaw极差={st['range_yaw_deg']:.3f}°"
                )
    except KeyboardInterrupt:
        print("\n[INFO] 收到 Ctrl+C，正在退出...")
    finally:
        print_summary(existing_rows)
        print(f"\n[INFO] 数据已保存至: {csv_path}")
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)
        executor.shutdown()
        node.destroy_node()


if __name__ == "__main__":
    main()
