#!/usr/bin/env python3
"""Headless ROS 2 Jazzy + Gazebo Harmonic + Clearpath Jackal dynamic-obstacle launch.

SIMULATION ONLY. Spawns stock Clearpath Jackal at (0, 0, 0.15, 0) in a generated
velocity-controlled Harmonic world, bridges /clock, /robot/touched, and
/model/dyn_obs_i/cmd_vel, and optionally launches Nav2 (with staggered
lifecycle_manager to avoid FastDDS discovery races) + the standalone 2D LiDAR
obstacle tracker.
"""

from __future__ import annotations

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter


def _launch_setup(context, *args, **kwargs):
    world_sdf = LaunchConfiguration("world_sdf").perform(context)
    world_name = LaunchConfiguration("world_name").perform(context)
    setup_path = LaunchConfiguration("setup_path").perform(context)
    nav2_yaml = LaunchConfiguration("nav2_yaml").perform(context)
    n_obs = int(LaunchConfiguration("n_obs").perform(context))
    launch_nav2 = LaunchConfiguration("launch_nav2").perform(context).lower() == "true"
    launch_tracker = LaunchConfiguration("launch_tracker").perform(context).lower() == "true"
    log_level = LaunchConfiguration("log_level").perform(context)

    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    pkg_clearpath_gz = get_package_share_directory("clearpath_gz")

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_ros_gz_sim, "launch", "gz_sim.launch.py"])
        ),
        launch_arguments=[("gz_args", f"{world_sdf} -s -r -v 0")],
    )

    bridge_args = [
        "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        "/robot/touched@std_msgs/msg/Bool[gz.msgs.Boolean",
    ]
    for i in range(n_obs):
        bridge_args.append(f"/model/dyn_obs_{i}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist")
    bridge_args.extend(["--ros-args", "--log-level", "WARN"])

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="dynamic_gz_bridge",
        arguments=bridge_args,
        output="screen",
    )

    robot_spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_clearpath_gz, "launch", "robot_spawn.launch.py"])
        ),
        launch_arguments=[
            ("use_sim_time", "true"),
            ("setup_path", setup_path),
            ("world", world_name),
            ("rviz", "false"),
            ("generate", "true"),
            ("x", "0.0"),
            ("y", "0.0"),
            ("z", "0.15"),
            ("yaw", "0.0"),
        ],
    )

    actions = [
        SetEnvironmentVariable(
            name="RCUTILS_CONSOLE_OUTPUT_FORMAT",
            value="[{severity}] [{name}]: {message}",
        ),
        SetEnvironmentVariable(name="RCUTILS_LOGGING_BUFFERED_STREAM", value="1"),
        gz_sim,
        gz_bridge,
        robot_spawn,
    ]

    if launch_nav2:
        params_file = os.path.join(setup_path, os.path.basename(nav2_yaml))
        remappings = [("/tf", "tf"), ("/tf_static", "tf_static"), ("/odom", "/platform/odom")]
        lifecycle_nodes = [
            "controller_server",
            "smoother_server",
            "planner_server",
            "behavior_server",
            "velocity_smoother",
            "bt_navigator",
        ]
        nav2_servers = GroupAction(
            actions=[
                SetParameter("use_sim_time", True),
                Node(
                    package="nav2_controller",
                    executable="controller_server",
                    output="screen",
                    parameters=[params_file],
                    arguments=["--ros-args", "--log-level", log_level],
                    remappings=remappings + [("cmd_vel", "cmd_vel_nav")],
                ),
                Node(
                    package="nav2_smoother",
                    executable="smoother_server",
                    name="smoother_server",
                    output="screen",
                    parameters=[params_file],
                    arguments=["--ros-args", "--log-level", log_level],
                    remappings=remappings,
                ),
                Node(
                    package="nav2_planner",
                    executable="planner_server",
                    name="planner_server",
                    output="screen",
                    parameters=[params_file],
                    arguments=["--ros-args", "--log-level", log_level],
                    remappings=remappings,
                ),
                Node(
                    package="nav2_behaviors",
                    executable="behavior_server",
                    name="behavior_server",
                    output="screen",
                    parameters=[params_file],
                    arguments=["--ros-args", "--log-level", log_level],
                    remappings=remappings + [("cmd_vel", "cmd_vel_nav")],
                ),
                Node(
                    package="nav2_bt_navigator",
                    executable="bt_navigator",
                    name="bt_navigator",
                    output="screen",
                    parameters=[params_file],
                    arguments=["--ros-args", "--log-level", log_level],
                    remappings=remappings,
                ),
                Node(
                    package="nav2_velocity_smoother",
                    executable="velocity_smoother",
                    name="velocity_smoother",
                    output="screen",
                    parameters=[params_file],
                    arguments=["--ros-args", "--log-level", log_level],
                    remappings=remappings + [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")],
                ),
            ]
        )
        lifecycle_mgr = GroupAction(
            actions=[
                SetParameter("use_sim_time", True),
                Node(
                    package="nav2_lifecycle_manager",
                    executable="lifecycle_manager",
                    name="lifecycle_manager_navigation",
                    output="screen",
                    arguments=["--ros-args", "--log-level", log_level],
                    parameters=[
                        {"autostart": True},
                        {"bond_timeout": 10.0},
                        {"node_names": lifecycle_nodes},
                    ],
                ),
            ]
        )
        actions.append(TimerAction(period=11.0, actions=[nav2_servers]))
        # Start lifecycle_manager 2.5 s after servers so DDS discovery finishes before change_state calls.
        actions.append(TimerAction(period=13.5, actions=[lifecycle_mgr]))

    if launch_tracker:
        tracker_node = Node(
            package="lidar_obstacle_tracker_cpp",
            executable="lidar_obstacle_tracker_node",
            name="lidar_obstacle_tracker",
            output="screen",
            parameters=[
                {
                    "use_sim_time": False,
                    "scan_topic": "/sensors/lidar2d_0/scan",
                    "odom_frame": "odom",
                    "base_frame": "base_link",
                    "output_topic": "/mpc/dynamic_obstacles",
                }
            ],
        )
        actions.append(TimerAction(period=10.0, actions=[tracker_node]))

    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("world_sdf"),
            DeclareLaunchArgument("world_name"),
            DeclareLaunchArgument("setup_path"),
            DeclareLaunchArgument("nav2_yaml", default_value="nav2.yaml"),
            DeclareLaunchArgument("n_obs", default_value="1"),
            DeclareLaunchArgument("launch_nav2", default_value="true"),
            DeclareLaunchArgument("launch_tracker", default_value="false"),
            DeclareLaunchArgument("log_level", default_value="WARN"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
