#!/usr/bin/env python3
"""Start the parallel Autoware stack and desktop RCS processes together."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _include_launch(filename):
    path = PathJoinSubstitution([
        FindPackageShare('byd_launch'), 'launch', filename,
    ])
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path))


def generate_launch_description():
    return LaunchDescription([
        _include_launch('parallel_bringup.launch.py'),
        _include_launch('desktop_run.launch.py'),
    ])
