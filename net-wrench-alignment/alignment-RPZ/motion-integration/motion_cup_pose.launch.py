"""Publish measured cup frames for the Motion RPZ candidate."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def publishers(context):
    actions = []
    for side in ('left', 'right'):
        config = Path(LaunchConfiguration(side + '_params').perform(context))
        params = yaml.safe_load(config.read_text(encoding='utf-8'))['/**']['ros__parameters']
        r, q = params['r_sc_m'], params['q_c_s_xyzw']
        arguments = []
        for flag, value in zip(('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'), (*r, -q[0], -q[1], -q[2], q[3])):
            arguments.extend((f'--{flag}', str(value)))
        arguments += ['--frame-id', params['input_frame'], '--child-frame-id', params['cup_frame']]
        actions.extend([
            Node(package='tf2_ros', executable='static_transform_publisher',
                 name=f'motion_{side}_cup_geometry', arguments=arguments),
            Node(package='integ_surface_alignment', executable='actual_cup_pose',
                 name=f'motion_{side}_actual_cup_pose', parameters=[dict(
                     reference_frame='base_link', cup_frame=params['cup_frame'],
                     pose_topic=f'/motion/force/{side}/cup_pose', pose_publish_hz=100.0, input_timeout_ms=100.0)]),
        ])
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('left_params'), DeclareLaunchArgument('right_params'),
                              OpaqueFunction(function=publishers)])
