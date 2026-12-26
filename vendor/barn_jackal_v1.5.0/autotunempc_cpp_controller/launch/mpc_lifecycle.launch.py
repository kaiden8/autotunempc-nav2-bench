"""Launch autotunempc_cpp_node (rclcpp_lifecycle::LifecycleNode) with config/mpc_params.yaml."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.events.lifecycle import ChangeState
from launch_ros.event_handlers import OnStateTransition
import lifecycle_msgs.msg


def generate_launch_description():
    pkg_share = get_package_share_directory("autotunempc_cpp_controller")
    default_params = os.path.join(pkg_share, "config", "mpc_params.yaml")
    auto_activate = LaunchConfiguration("auto_activate")

    node = LifecycleNode(
        package="autotunempc_cpp_controller",
        executable="autotunempc_cpp_node",
        name="mpc_controller",
        namespace="",
        output="screen",
        parameters=[default_params],
    )

    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=lambda n: n == node,
            transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
        )
    )

    activate_on_configure = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=node,
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=lambda n: n == node,
                        transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        ),
        condition=IfCondition(auto_activate),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("auto_activate", default_value="true"),
            node,
            activate_on_configure,
            configure_event,
        ]
    )
