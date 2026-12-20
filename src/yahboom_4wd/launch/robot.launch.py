"""Start a hardware check, SLAM Toolbox, or Nav2 on the Yahboom 4WD."""

from yahboom_4wd.robot_model import robot_urdf
import json
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml
import yaml


def finite_vector(value, size):
    return (isinstance(value, list) and len(value) == size
            and all(isinstance(v, (int, float)) and math.isfinite(v) for v in value))


def make_nodes(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('yahboom_4wd'))
    mode = argument('mode')
    enable_motion = mode != 'check' and argument('enable_motion') == 'true'
    hardware_path = Path(argument('hardware')).expanduser()
    hw = yaml.safe_load(hardware_path.read_text())
    lidar_pose = hw['lidar_pose']
    footprint = hw['footprint']

    if mode in ('mapping', 'navigation'):
        if not finite_vector(lidar_pose, 6):
            raise ValueError('Set lidar_pose in hardware.yaml first')
        for key, size in (('left_channels', 2), ('right_channels', 2), ('meters_per_count', 4)):
            if not finite_vector(hw[key], size):
                raise ValueError(f'Set {key} in hardware.yaml first')
        if not finite_vector([hw['track_width']], 1) or hw['track_width'] <= 0:
            raise ValueError('Set track_width in hardware.yaml first')
        if (sorted(map(abs, hw['left_channels'] + hw['right_channels'])) != [1, 2, 3, 4]
                or not all(hw['meters_per_count'])):
            raise ValueError('Use each motor channel once and calibrate all four encoders')
    if mode == 'navigation':
        if len(footprint) < 3 or not all(finite_vector(point, 2) for point in footprint):
            raise ValueError('Set the measured footprint in hardware.yaml first')
        map_path = Path(argument('map')).expanduser().resolve()
        if not map_path.is_file():
            raise ValueError('Set map:=/absolute/path/to/map.yaml')

    bridge_parameters = {
        'port': hw['motor_port'],
        'cmd_topic': {'mapping': argument('mapping_cmd_topic'),
                      'calibration': '/calibration/cmd_vel'}.get(mode, '/cmd_vel'),
        'calibration_drive': mode == 'calibration',
        'closed_loop': mode == 'navigation',
        'enable_motion': enable_motion,
        'left_channels': [int(v) for v in (hw['left_channels'] or [0, 0])],
        'right_channels': [int(v) for v in (hw['right_channels'] or [0, 0])],
        'meters_per_count': [float(v) for v in (hw['meters_per_count'] or [0] * 4)],
        'track_width': float(hw['track_width'] or 0),
        'max_pwm': int(hw['max_pwm']), 'min_pwm': int(hw['min_pwm']),
        'start_pwm': float(hw.get('start_pwm', 35.0)),
        'turn_start_pwm': float(hw.get('turn_start_pwm', 60.0)),
        'max_linear': float(hw['max_linear']), 'max_angular': float(hw['max_angular']),
    }
    bridge = Node(package='yahboom_4wd', executable='motion_bridge', output='screen',
                  parameters=[bridge_parameters])
    if mode == 'calibration':
        return [
            bridge,
            Node(package='yahboom_4wd', executable='gamepad', output='screen',
                 arguments=['--publish', '--linear', str(hw['max_linear']),
                            '--angular', str(hw['max_angular'])]),
        ]
    c1_launch = Path(get_package_share_directory('sllidar_ros2')) / 'launch/sllidar_c1_launch.py'
    nodes = [
        bridge,
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(c1_launch)),
                                 launch_arguments={'serial_port': hw['lidar_port'],
                                                   'frame_id': 'laser'}.items()),
    ]
    if finite_vector(lidar_pose, 6):
        flags = ['--x', '--y', '--z', '--roll', '--pitch', '--yaw']
        pose_args = [part for pair in zip(flags, map(str, lidar_pose)) for part in pair]
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                          arguments=pose_args + ['--frame-id', 'base_link', '--child-frame-id', 'laser']))
    if mode == 'check':
        return nodes

    nodes.append(Node(package='yahboom_4wd', executable='map_display', output='screen'))
    nodes.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                      parameters=[{'robot_description': robot_urdf(hw)}]))
    if mode == 'mapping':
        slam_launch = Path(get_package_share_directory('slam_toolbox')) / 'launch/online_async_launch.py'
        nodes.extend([
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(slam_launch)),
                                     launch_arguments={'slam_params_file': str(share / 'config/slam.yaml'),
                                                       'use_sim_time': 'false'}.items()),
        ])
        if argument('gamepad') == 'true':
            nodes.append(Node(package='yahboom_4wd', executable='gamepad', output='screen',
                              arguments=['--publish', '--linear', str(hw['max_linear']),
                                         '--angular', str(hw['max_angular'])]))
    else:
        params = RewrittenYaml(source_file=str(share / 'config/nav2.yaml'),
                               param_rewrites={'footprint': json.dumps(footprint)},
                               convert_types=False)
        for package, name in (
            ('nav2_map_server', 'map_server'), ('nav2_amcl', 'amcl'),
            ('nav2_controller', 'controller_server'), ('nav2_planner', 'planner_server'),
            ('nav2_behaviors', 'behavior_server'), ('nav2_bt_navigator', 'bt_navigator'),
            ('nav2_collision_monitor', 'collision_monitor'),
        ):
            overrides = []
            if name == 'map_server':
                overrides = [{'yaml_filename': str(map_path)}]
            if name == 'bt_navigator':
                tree = share / 'config/home.xml'
                overrides.append({'default_nav_to_pose_bt_xml': str(tree)})
            remaps = [('cmd_vel', '/cmd_vel_nav')] if name in ('controller_server', 'behavior_server') else []
            nodes.append(Node(package=package, executable=name, name=name, output='screen',
                              parameters=[params, *overrides], remappings=remaps))
        for manager, managed in (
            ('localization', ['map_server', 'amcl']),
            ('navigation', ['collision_monitor', 'controller_server', 'planner_server', 'behavior_server', 'bt_navigator']),
        ):
            nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                              name=f'lifecycle_manager_{manager}', output='screen',
                              parameters=[{'autostart': manager == 'localization', 'node_names': managed}]))
    if argument('rviz') == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', output='screen',
                          arguments=['-d', str(share / f'config/{mode}.rviz')]))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('yahboom_4wd'))
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='check', choices=['check', 'calibration', 'mapping', 'navigation']),
        DeclareLaunchArgument('hardware', default_value=str(share / 'config/hardware.yaml')),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('gamepad', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('mapping_cmd_topic', default_value='/cmd_vel_joy'),
        DeclareLaunchArgument('enable_motion', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=make_nodes),
    ])
