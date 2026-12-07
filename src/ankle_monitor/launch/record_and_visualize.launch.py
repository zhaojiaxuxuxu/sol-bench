from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('csv', default_value=''),
        DeclareLaunchArgument('plot', default_value='true'),
        DeclareLaunchArgument('record_raw', default_value='true'),
        DeclareLaunchArgument('start_bridge', default_value='true'),
        DeclareLaunchArgument('start_motor', default_value='false'),
        DeclareLaunchArgument('update_rate_hz', default_value='200.0', choices=['100.0', '200.0']),
        DeclareLaunchArgument('terrain_id', default_value='1'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('can_interface', default_value='can0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ankle_perception'), 'launch', 'five_terrain.launch.py')),
            launch_arguments={
                'terrain_id': LaunchConfiguration('terrain_id'),
                'update_rate_hz': LaunchConfiguration('update_rate_hz'),
                'start_bridge': LaunchConfiguration('start_bridge'),
                'port': LaunchConfiguration('port'),
            }.items()),
        Node(
            condition=IfCondition(LaunchConfiguration('start_motor')),
            package='robstride_driver', executable='robstride_driver_node',
            name='robstride_driver_node', output='screen', parameters=[{
                'can_interface': LaunchConfiguration('can_interface'),
                'master_id': 253,
                'motor_1_id': 1, 'motor_2_id': 2, 'motor_3_id': 3,
                'motor_1_actuator_type': 2, 'motor_2_actuator_type': 2,
                'motor_3_actuator_type': 2,
                'control_rate_hz': 1000.0,
                'max_velocity': 5.0, 'max_current': 5.0,
                'command_timeout_ms': 60.0,
                'enable_on_start': False,
            }]),
        Node(
            package='ankle_monitor', executable='logger', name='ankle_data_logger',
            output='screen', parameters=[{
                'output_csv': ParameterValue(LaunchConfiguration('csv'), value_type=str),
                'rate_hz': 200.0,
                'record_raw': ParameterValue(LaunchConfiguration('record_raw'), value_type=bool),
            }]),
        Node(
            condition=IfCondition(LaunchConfiguration('plot')),
            package='ankle_monitor', executable='viewer', output='screen'),
    ])
