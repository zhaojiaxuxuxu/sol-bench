from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    share = get_package_share_directory('ankle_perception')
    terrain = LaunchConfiguration('terrain')
    return LaunchDescription([
        DeclareLaunchArgument('terrain', default_value='flat', choices=['flat', 'uphill']),
        DeclareLaunchArgument('start_bridge', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        Node(package='stm32_driver', executable='stm_bridge_cpp',
             name='stm32_bridge_node', condition=IfCondition(LaunchConfiguration('start_bridge')),
             parameters=[{'port': LaunchConfiguration('port')}], output='screen'),
        Node(package='ankle_perception', executable='perception_node', name='ankle_perception',
             parameters=[{'model_path': PathJoinSubstitution([share, 'config', [terrain, '.model']]),
                          'model_id': [terrain, '_E23'], 'sensor_timeout_ms': 60.0,
                          'parse_timeout_ms': 60.0}], output='screen'),
    ])
