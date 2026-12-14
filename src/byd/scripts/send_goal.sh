#!/usr/bin/env bash
# 在已加载 ROS 2 / Autoware 环境的终端执行；map 坐标，航向 91.45°。
set -euo pipefail

ros2 topic pub --once /planning/mission_planning/goal geometry_msgs/msg/PoseStamped \
  '{header: {stamp: now, frame_id: map}, pose: {position: {x: -508.25, y: 9.44, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.7159974067220948, w: 0.6981029390908158}}}'
