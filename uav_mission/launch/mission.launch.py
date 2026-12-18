import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('uav_mission'),
                       'config', 'mission.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('max_speed', default_value='0.8'),
        DeclareLaunchArgument('run_id', default_value='base'),
        DeclareLaunchArgument('log_dir', default_value='~/uav_logs'),
        Node(
            package='uav_mission',
            executable='mission_node',
            name='mission_node',
            output='screen',
            parameters=[cfg, {
                'max_speed': LaunchConfiguration('max_speed'),
                'run_id': LaunchConfiguration('run_id'),
                'log_dir': LaunchConfiguration('log_dir'),
            }],
        ),
    ])
