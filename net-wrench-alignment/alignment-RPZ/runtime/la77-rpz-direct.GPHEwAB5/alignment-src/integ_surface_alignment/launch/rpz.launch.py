"""Standalone RPZ computation plus optional actual-pose TF adapter."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('params_file', description='Explicit RPZ configuration'),
        DeclareLaunchArgument('namespace', default_value='rpz'),
        DeclareLaunchArgument('pose_from_tf', default_value='true'),
        Node(package='integ_surface_alignment', executable='actual_cup_pose',
             namespace=LaunchConfiguration('namespace'),
             parameters=[LaunchConfiguration('params_file')],
             condition=IfCondition(LaunchConfiguration('pose_from_tf')), output='screen'),
        LifecycleNode(package='integ_surface_alignment', executable='surface_alignment_node',
                      name='alignment', namespace=LaunchConfiguration('namespace'),
                      parameters=[LaunchConfiguration('params_file'), {'forward.enabled': True}],
                      output='screen'),
    ])
