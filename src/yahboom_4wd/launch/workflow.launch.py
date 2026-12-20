from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware'),
        DeclareLaunchArgument('start_mapping', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('enable_motion', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        Node(package='yahboom_4wd', executable='gamepad', arguments=['--publish', '--linear', '0.14',
                                                                    '--angular', '0.4'],
             output='screen'),
        Node(package='yahboom_4wd', executable='workflow', output='screen',
             parameters=[{'hardware': LaunchConfiguration('hardware'),
                          'start_mapping': LaunchConfiguration('start_mapping'),
                          'enable_motion': LaunchConfiguration('enable_motion'),
                          'show_rviz': LaunchConfiguration('rviz')}]),
    ])
