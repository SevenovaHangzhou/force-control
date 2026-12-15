"""Start only the read-only observation node, without any hardware lifecycle calls."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    node = LifecycleNode(
        package="integ_wrench_compensation",
        executable="wrench_compensation_node",
        name="wrench_compensation",
        namespace=LaunchConfiguration("namespace"),
        parameters=[LaunchConfiguration("params_file"), {
            "observation_only": True,
            "input_timeout_ms": ParameterValue(
                LaunchConfiguration("input_timeout_ms"), value_type=float),
        }],
        output="screen",
    )
    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(node),
        transition_id=Transition.TRANSITION_CONFIGURE,
    ))
    activate = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(node),
        transition_id=Transition.TRANSITION_ACTIVATE,
    ))
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=PathJoinSubstitution([
            FindPackageShare("integ_wrench_compensation"), "config", "wrists_observe.yaml"])),
        DeclareLaunchArgument("input_timeout_ms", description="Explicit maximum accepted input age in ms"),
        DeclareLaunchArgument("namespace", default_value=""),
        RegisterEventHandler(OnProcessStart(target_action=node, on_start=[configure])),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=node, start_state="configuring", goal_state="inactive",
            entities=[activate],
        )),
        node,
    ])
