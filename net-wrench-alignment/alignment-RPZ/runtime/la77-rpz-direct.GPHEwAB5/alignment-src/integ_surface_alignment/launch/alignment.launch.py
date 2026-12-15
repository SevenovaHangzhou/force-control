"""Start one isolated lifecycle node; configure/activate require explicit transitions."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("params_file", description="Explicit reviewed parameter file"),
        DeclareLaunchArgument("namespace", default_value="alignment_probe"),
        LifecycleNode(
            package="integ_surface_alignment",
            executable="surface_alignment_node",
            name="surface_alignment",
            namespace=LaunchConfiguration("namespace"),
            parameters=[LaunchConfiguration("params_file")],
            output="screen",
        ),
    ])
