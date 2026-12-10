from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = Path(__file__).resolve().parents[1]
    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=str(package_dir / 'map' / 'two_routes_1.yaml')),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(
            package='nav2_map_server', executable='map_server', name='topology_map_server',
            parameters=[{'yaml_filename': LaunchConfiguration('map')}], output='screen'),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='topology_map_lifecycle_manager',
            parameters=[{'autostart': True, 'node_names': ['topology_map_server']}],
            output='screen'),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', str(package_dir / 'rviz' / 'topology_annotation.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
