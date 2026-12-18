from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('la77_net_wrench'))
    return LaunchDescription([
        DeclareLaunchArgument('runtime_urdf', description='Current composed runtime URDF file, required'),
        DeclareLaunchArgument("stream_config", default_value=""),
        DeclareLaunchArgument('params_file', default_value=str(share/'config/node.yaml')),
        DeclareLaunchArgument('bundle', default_value=str(share/'config/compensation.json')),
        DeclareLaunchArgument('model', default_value=str(share/'config/model.urdf')),
        DeclareLaunchArgument('coverage', default_value=str(share/'config/coverage.json')),
        DeclareLaunchArgument('compute_backend', default_value='native',
                             choices=['native', 'numpy'], description='native (rclcpp) or numpy (reference)'),
        Node(package='la77_net_wrench', executable=PythonExpression([
             "'net_wrench' if '", LaunchConfiguration('compute_backend'),
             "' == 'native' else 'net_wrench_python'"]), name='la77_net_wrench', output='screen',
             parameters=[LaunchConfiguration('params_file'),
                         {'stream_config': ParameterValue(LaunchConfiguration('stream_config'), value_type=str),
                          'runtime_urdf_path': LaunchConfiguration('runtime_urdf'),
                          'bundle_path': LaunchConfiguration('bundle'), 'model_path': LaunchConfiguration('model'),
                          'coverage_path': LaunchConfiguration('coverage'),
                          'compute_backend': LaunchConfiguration('compute_backend')}])])
