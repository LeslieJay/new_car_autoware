#!/usr/bin/env python3
"""Launch the active processes from scripts/DESKTOP_RUN.sh in one terminal."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('rosbridge_address', default_value='0.0.0.0'),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        DeclareLaunchArgument('enable_mqtt_monitor', default_value='true'),
        DeclareLaunchArgument('mqtt_host', default_value='202.103.149.205'),
        DeclareLaunchArgument('mqtt_port', default_value='1883'),
        DeclareLaunchArgument('mqtt_username', default_value='root'),
        DeclareLaunchArgument('mqtt_password', default_value='Root1234#$'),
        DeclareLaunchArgument('mqtt_topic_prefix', default_value='uagv/v1/BYD/qaa0002'),
    ]
    nodes = [
        Node(package='agv_to_rcs', executable=executable, output='screen')
        for executable in ('autoware_pose_to_rcs_pose', 'autoware_auto_server', 'main')
    ]
    rosbridge = IncludeLaunchDescription(
        FrontendLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('rosbridge_server'), 'launch',
            'rosbridge_websocket_launch.xml',
        ])),
        launch_arguments={
            'address': LaunchConfiguration('rosbridge_address'),
            'port': LaunchConfiguration('rosbridge_port'),
        }.items(),
    )
    monitors = [
        ExecuteProcess(
            cmd=[
                'mosquitto_sub', '-h', LaunchConfiguration('mqtt_host'),
                '-p', LaunchConfiguration('mqtt_port'),
                '-u', LaunchConfiguration('mqtt_username'),
                '-P', LaunchConfiguration('mqtt_password'),
                '-t', [LaunchConfiguration('mqtt_topic_prefix'), '/', topic],
                '-q', '1', '-v',
            ],
            name='mqtt_' + topic,
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_mqtt_monitor')),
        )
        for topic in ('order', 'instantActions', 'state')
    ]
    return LaunchDescription(arguments + nodes + [rosbridge] + monitors)
