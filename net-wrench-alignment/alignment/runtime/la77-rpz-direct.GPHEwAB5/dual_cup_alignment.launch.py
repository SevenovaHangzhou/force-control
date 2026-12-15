"""Start the side-specific measured cup pose and RPZ lifecycle node."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def nodes(context):
    side = LaunchConfiguration("side").perform(context)
    if side not in ("left", "right"):
        raise ValueError("Invalid arm")
    path = LaunchConfiguration("params_file").perform(context)
    p = yaml.safe_load(Path(path).read_text())["/**"]["ros__parameters"]
    r, q = p["r_sc_m"], p["q_c_s_xyzw"]
    values = [*r, -q[0], -q[1], -q[2], q[3]]
    arguments = []
    flags = ("--x", "--y", "--z", "--qx", "--qy", "--qz", "--qw")
    for name, value in zip(flags, values):
        arguments.extend((name, str(value)))
    arguments.extend(("--frame-id", p["input_frame"], "--child-frame-id", p["cup_frame"]))
    namespace = f"rpz_direct/{side}"
    return [
        Node(package="tf2_ros", executable="static_transform_publisher", name="cup_geometry",
             namespace=namespace, arguments=arguments, output="screen"),
        Node(package="integ_surface_alignment", executable="actual_cup_pose", namespace=namespace,
             parameters=[path], output="screen"),
        LifecycleNode(package="integ_surface_alignment", executable="surface_alignment_node",
                      name="alignment", namespace=namespace, parameters=[path, {
                          "forward.hold_on_search_limit": ParameterValue(LaunchConfiguration("dual"), value_type=bool),
                          "forward.expect_no_box": ParameterValue(
                              LaunchConfiguration("expect_no_box"), value_type=bool)}], output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("side"), DeclareLaunchArgument("params_file"),
                              DeclareLaunchArgument("dual", default_value="true"),
                              DeclareLaunchArgument("expect_no_box", default_value="false"),
                              OpaqueFunction(function=nodes)])
