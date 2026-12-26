#!/usr/bin/env python3
"""Headless TurtleBot 4 Ignition bringup for the dynamic-obstacle SIMULATION suite."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


BENCH_ROOT = Path(__file__).resolve().parents[1]


def generate_launch_description():
    pkg_tb4 = get_package_share_directory("turtlebot4_ignition_bringup")
    pkg_create_desc = get_package_share_directory("irobot_create_description")
    pkg_tb4_desc = get_package_share_directory("turtlebot4_description")
    pkg_create_ign = get_package_share_directory("irobot_create_ignition_bringup")
    pkg_ros_ign = get_package_share_directory("ros_ign_gazebo")

    world = LaunchConfiguration("world")
    ns = LaunchConfiguration("namespace")
    world_dir = str(BENCH_ROOT / "worlds" / "dynamic")

    ign_resource_path = SetEnvironmentVariable(
        name="IGN_GAZEBO_RESOURCE_PATH",
        value=[
            world_dir,
            ":" + os.path.join(pkg_tb4, "worlds"),
            ":" + os.path.join(pkg_create_ign, "worlds"),
            ":" + str(Path(pkg_tb4_desc).parent.resolve()),
            ":" + str(Path(pkg_create_desc).parent.resolve()),
        ],
    )

    ignition = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([pkg_ros_ign, "launch", "ign_gazebo.launch.py"])]
        ),
        launch_arguments=[
            (
                "ign_args",
                [world, ".sdf", " -r -s -v 1"],
            )
        ],
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock"],
    )

    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([pkg_tb4, "launch", "turtlebot4_spawn.launch.py"])]
        ),
        launch_arguments=[
            ("namespace", ns),
            ("rviz", "false"),
            ("model", "lite"),
            ("x", LaunchConfiguration("x")),
            ("y", LaunchConfiguration("y")),
            ("z", LaunchConfiguration("z")),
            ("yaw", LaunchConfiguration("yaw")),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="crossing_corridor"),
            DeclareLaunchArgument("namespace", default_value=""),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("z", default_value="0.0"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            SetEnvironmentVariable("IGN_GAZEBO_HEADLESS", "1"),
            ign_resource_path,
            ignition,
            clock_bridge,
            spawn,
        ]
    )
