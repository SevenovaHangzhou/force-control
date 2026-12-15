"""Start the left-wrist compensation node and activate it. No hardware lifecycle calls.

Activation only opens a session. Nothing is published on external_wrench until the operator
calls ~/channels/left/confirm_startup_bias and the capture succeeds.
"""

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
    def text(name):
        return ParameterValue(LaunchConfiguration(name), value_type=str)

    node = LifecycleNode(
        package="integ_wrench_compensation",
        executable="wrench_compensation_node",
        name="wrench_compensation",
        namespace=LaunchConfiguration("namespace"),
        parameters=[LaunchConfiguration("params_file"), {
            "observation_only": False,
            "joint_state_topic": text("joint_state_topic"),
            "channels.left.model_resource": text("model_resource"),
            "channels.left.calibration_resource": text("calibration_resource"),
            "channels.left.payload_resource": text("payload_resource"),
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
            FindPackageShare("integ_wrench_compensation"), "config", "left_wrist_compensation.yaml"])),
        DeclareLaunchArgument("joint_state_topic", description="Actual joint feedback, sensor_msgs/JointState"),
        DeclareLaunchArgument("model_resource", description="Absolute path of the hash-checked URDF"),
        DeclareLaunchArgument("calibration_resource", description="Absolute path of the tool calibration JSON"),
        DeclareLaunchArgument("payload_resource", description="Absolute path of the payload JSON"),
        DeclareLaunchArgument("namespace", default_value=""),
        RegisterEventHandler(OnProcessStart(target_action=node, on_start=[configure])),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=node, start_state="configuring", goal_state="inactive",
            entities=[activate],
        )),
        node,
    ])
