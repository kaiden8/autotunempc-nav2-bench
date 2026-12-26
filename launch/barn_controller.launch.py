#!/usr/bin/env python3
"""Wire a bench Nav2 YAML into upstream BARN_runner without touching scoring/physics.

BARN_runner.launch.py already accepts setup_path. This wrapper only forwards
that path so each controller can load configs/barn/<controller>/nav2.yaml.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    barn_launch = PathJoinSubstitution(
        [get_package_share_directory("jackal_helper"), "launch", "BARN_runner.launch.py"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("world_idx", default_value="0"),
            DeclareLaunchArgument("setup_path"),
            DeclareLaunchArgument("gui", default_value="false"),
            DeclareLaunchArgument("timeout", default_value="100"),
            DeclareLaunchArgument("out_file", default_value="out.txt"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([barn_launch]),
                launch_arguments=[
                    ("world_idx", LaunchConfiguration("world_idx")),
                    ("setup_path", LaunchConfiguration("setup_path")),
                    ("gui", LaunchConfiguration("gui")),
                    ("timeout", LaunchConfiguration("timeout")),
                    ("out_file", LaunchConfiguration("out_file")),
                    ("rviz", "false"),
                ],
            ),
        ]
    )
