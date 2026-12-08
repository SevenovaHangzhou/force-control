"""Left-arm RPZ with an explicit private cup frame from the same geometry config."""
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def nodes(context):
    path=LaunchConfiguration('params_file').perform(context)
    pose_namespace=LaunchConfiguration('pose_namespace').perform(context)
    p=yaml.safe_load(Path(path).read_text())['/**']['ros__parameters']
    r=p['r_sc_m']; q=p['q_c_s_xyzw']
    # r_SC and inverse(q_CS) express the cup pose in the sensor frame.
    values=[r[0],r[1],r[2],-q[0],-q[1],-q[2],q[3]]
    arguments=[]
    for name,value in zip(['--x','--y','--z','--qx','--qy','--qz','--qw'],values):
        arguments.extend([name,str(value)])
    arguments.extend(['--frame-id',p['input_frame'],'--child-frame-id',p['cup_frame']])
    return [
        Node(package='tf2_ros',executable='static_transform_publisher',
             name='cup_geometry',namespace='rpz_direct/left',arguments=arguments,output='screen'),
        Node(package='integ_surface_alignment',executable='actual_cup_pose',
             namespace=pose_namespace,parameters=[path],output='screen'),
        LifecycleNode(package='integ_surface_alignment',executable='surface_alignment_node',
                      name='alignment',namespace='rpz_direct/left',parameters=[path],output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('params_file'),DeclareLaunchArgument('pose_namespace', default_value='rpz_direct/left'),OpaqueFunction(function=nodes)])
