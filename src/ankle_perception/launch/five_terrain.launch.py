from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os

def setup(context):
    terrain_id = LaunchConfiguration('terrain_id').perform(context)
    models = {'1': 'flat', '2': 'uphill', '3': 'downhill', '4': 'stairs_up', '5': 'stairs_down'}
    if terrain_id not in models:
        raise RuntimeError('terrain_id must be 1, 2, 3, 4 or 5')
    terrain = models[terrain_id]
    model = os.path.join(get_package_share_directory('ankle_perception'), 'config', 'five', terrain + '.model')
    return [
        Node(package='stm32_driver', executable='stm_bridge_cpp', name='stm32_bridge_node',
             condition=IfCondition(LaunchConfiguration('start_bridge')),
             parameters=[{'port': LaunchConfiguration('port')}], output='screen'),
        Node(package='ankle_perception', executable='perception_node', name='ankle_perception',
             parameters=[{'model_path': model, 'model_id': terrain + '_HS0',
                          'update_rate_hz': ParameterValue(LaunchConfiguration('update_rate_hz'), value_type=float),
                          'sensor_timeout_ms': 60.0, 'parse_timeout_ms': 60.0}], output='screen')]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('update_rate_hz', default_value='200.0', choices=['100.0', '200.0']),
        DeclareLaunchArgument('terrain_id', default_value='1', choices=['1', '2', '3', '4', '5']),
        DeclareLaunchArgument('start_bridge', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        OpaqueFunction(function=setup)])
