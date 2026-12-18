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

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('byd_vehicle_state')
    default_config = os.path.join(pkg_share, 'config', 'vehicle_state.param.yaml')
    mission_planner_config = os.path.join(
        get_package_share_directory('autoware_launch'),
        'config',
        'planning',
        'mission_planning',
        'mission_planner',
        'mission_planner.param.yaml',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'byd_vehicle_state_config_file',
            default_value=default_config,
        ),
        DeclareLaunchArgument(
            'mission_planner_config_file',
            default_value=mission_planner_config,
            description='Shared mission planner arrival parameters',
        ),
        DeclareLaunchArgument(
            'input_forward_goal',
            default_value='/planning/mission_planning/goal',
            description='Forward navigation goal (PoseStamped)',
        ),
        DeclareLaunchArgument(
            'input_reverse_goal',
            default_value='/planning/parking/goal',
            description='Reverse parking goal published by agv_high_precision_reverse_controller',
        ),
        DeclareLaunchArgument(
            'input_odometry',
            default_value='/localization/kinematic_state',
        ),
        DeclareLaunchArgument(
            'input_route_state',
            default_value='/api/routing/state',
        ),
        DeclareLaunchArgument(
            'input_operation_mode',
            default_value='/api/operation_mode/state',
        ),
        DeclareLaunchArgument(
            'input_lanelet_route',
            default_value='/planning/mission_planning/route',
        ),
        DeclareLaunchArgument(
            'output_state',
            default_value='/byd/autoware/state',
            description='AutowareState topic (same msg type as /autoware/state)',
        ),
        DeclareLaunchArgument(
            'output_state_name',
            default_value='/byd/autoware/state_name',
        ),
        Node(
            package='byd_vehicle_state',
            executable='vehicle_state_node_exe',
            name='byd_vehicle_state',
            output='screen',
            parameters=[
                LaunchConfiguration('mission_planner_config_file'),
                LaunchConfiguration('byd_vehicle_state_config_file'),
            ],
            remappings=[
                ('~/input/forward_goal', LaunchConfiguration('input_forward_goal')),
                ('~/input/reverse_goal', LaunchConfiguration('input_reverse_goal')),
                ('~/input/odometry', LaunchConfiguration('input_odometry')),
                ('~/input/route_state', LaunchConfiguration('input_route_state')),
                ('~/input/operation_mode', LaunchConfiguration('input_operation_mode')),
                ('~/input/lanelet_route', LaunchConfiguration('input_lanelet_route')),
                ('~/output/state', LaunchConfiguration('output_state')),
                ('~/output/state_name', LaunchConfiguration('output_state_name')),
            ],
        ),
    ])
