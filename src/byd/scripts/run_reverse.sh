#!/bin/bash

# 通过 parallel_bringup.launch.py 统一启动
cd /home/nvidia/autoware
source install/setup.bash
ros2 launch byd_launch parallel_bringup.launch.py

# 切自动模式:
# ros2 service call /api/operation_mode/change_to_autonomous autoware_adapi_v1_msgs/srv/ChangeOperationMode
