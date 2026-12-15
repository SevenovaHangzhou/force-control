"""Launch selected wrist compensators and one synchronized recorder bridge."""

from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler, OpaqueFunction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def setup(context):
    profile = LaunchConfiguration("profiles")
    root = LaunchConfiguration("handoff_root")
    arm = LaunchConfiguration("arms").perform(context)
    readiness = LaunchConfiguration("readiness_name").perform(context)
    if arm not in ("both", "left", "right") or not readiness:
        raise ValueError("Select both/left/right and an explicit readiness scope")
    launch = LaunchDescription()
    for side in (("left", "right") if arm == "both" else (arm,)):
        node = LifecycleNode(
            package="integ_wrench_compensation",
            executable="wrench_compensation_node",
            name=side,
            namespace=LaunchConfiguration("output_namespace"),
            parameters=[{
                "la77_recorder.enabled": True,
                "la77_recorder.online_bias_policy": ParameterValue(
                    LaunchConfiguration("online_bias_policy"), value_type=bool),
                "la77_recorder.startup_no_contact_confirmed": ParameterValue(
                    LaunchConfiguration("startup_no_contact_confirmed"), value_type=bool),
                "la77_recorder.side": side,
                "la77_recorder.dynamic_resource": ParameterValue(LaunchConfiguration(side + "_dynamics"), value_type=str),
                "la77_recorder.readiness_name": readiness,
                "la77_recorder.require_independent_validation": ParameterValue(LaunchConfiguration("require_independent_validation"), value_type=bool),
                "la77_recorder.retain_bias_on_stream_reset": ParameterValue(LaunchConfiguration("retain_bias_on_stream_reset"), value_type=bool),
                "la77_recorder.startup_bias_resource": ParameterValue(LaunchConfiguration(side + "_bias_record"), value_type=str),
                "la77_recorder.startup_bias_sha256": ParameterValue(LaunchConfiguration(side + "_bias_sha256"), value_type=str),
                "la77_recorder.input_topic": "/la77_dual/retest/rt_feedback_1khz",
                "la77_recorder.calibration_resource": ParameterValue(
                    PathJoinSubstitution([profile, side, "calibration.json"]), value_type=str),
            }],
            output="screen",
        )
        launch.add_action(RegisterEventHandler(OnProcessStart(
            target_action=node,
            on_start=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(node),
                transition_id=Transition.TRANSITION_CONFIGURE))],
        )))
        launch.add_action(RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=node, start_state="configuring", goal_state="inactive",
            entities=[EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(node),
                transition_id=Transition.TRANSITION_ACTIVATE))],
        )))
        launch.add_action(node)
    launch.add_action(ExecuteProcess(
        condition=IfCondition(LaunchConfiguration("start_feedback_bridge")),
        cmd=["python3", "-u", str(Path(get_package_share_directory("integ_wrench_compensation")) / "tools/bridge_la77_feedback.py"),
             "--runtime-log", PathJoinSubstitution([root, "python"]), "--dual",
             "--include-velocity", LaunchConfiguration("online_bias_policy"),
             "--left-dynamics", LaunchConfiguration("left_dynamics"),
             "--right-dynamics", LaunchConfiguration("right_dynamics")],
        output="screen",
    ))
    return list(launch.entities)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profiles"),
        DeclareLaunchArgument("handoff_root"),
        DeclareLaunchArgument("arms", default_value="both"),
        DeclareLaunchArgument("output_namespace", default_value="/la77_dual/retest"),
        DeclareLaunchArgument("startup_no_contact_confirmed", default_value="false"),
        DeclareLaunchArgument("start_feedback_bridge", default_value="true"),
        DeclareLaunchArgument("readiness_name", default_value="advantech_dual_arm_lift"),
        DeclareLaunchArgument("left_dynamics", default_value=""),
        DeclareLaunchArgument("right_dynamics", default_value=""),
        DeclareLaunchArgument("require_independent_validation", default_value="true"),
        DeclareLaunchArgument("online_bias_policy", default_value="true"),
        DeclareLaunchArgument("retain_bias_on_stream_reset", default_value="false"),
        DeclareLaunchArgument("left_bias_record", default_value=""),
        DeclareLaunchArgument("right_bias_record", default_value=""),
        DeclareLaunchArgument("left_bias_sha256", default_value=""),
        DeclareLaunchArgument("right_bias_sha256", default_value=""),
        OpaqueFunction(function=setup),
    ])
