from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    package_dir = Path(__file__).resolve().parents[1]
    nav2_smac_dir = Path(get_package_share_directory('nav2_smac_planner'))
    graph = LaunchConfiguration('graph')
    nav2_params = ParameterFile(RewrittenYaml(
        source_file=LaunchConfiguration('params'),
        param_rewrites={
            'planner_server.ros__parameters.GridBased.graph_file': graph,
            'planner_server.ros__parameters.GridBased.Smac.lattice_filepath': LaunchConfiguration('lattice'),
            'global_costmap.global_costmap.ros__parameters.obstacle_layer.enabled': 'false',
            'global_costmap.global_costmap.ros__parameters.resolution': LaunchConfiguration('resolution'),
        },
        convert_types=True,
    ), allow_substs=True)

    return LaunchDescription([
        DeclareLaunchArgument('graph', description='Absolute path to the annotated route graph'),
        DeclareLaunchArgument(
            'map', default_value=str(package_dir / 'map' / 'two_routes_1.yaml')),
        DeclareLaunchArgument(
            'params', default_value=str(package_dir / 'config' / 'nav2_params_wheelchair.yaml')),
        DeclareLaunchArgument(
            'lattice', default_value=str(
                nav2_smac_dir / 'sample_primitives' / '5cm_resolution' /
                '0.5m_turning_radius' / 'diff' / 'output.json')),
        DeclareLaunchArgument('resolution', default_value='0.05'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--frame-id', 'map', '--child-frame-id', 'base_link'],
            output='screen'),
        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            parameters=[{'yaml_filename': LaunchConfiguration('map')}], output='screen'),
        Node(
            package='nav2_planner', executable='planner_server', name='planner_server',
            parameters=[nav2_params], output='screen'),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='topology_planning_lifecycle_manager',
            parameters=[{'autostart': True, 'node_names': ['map_server', 'planner_server']}],
            output='screen'),
        Node(
            package='jt_chair', executable='topology_planning_preview',
            parameters=[{'graph_file': graph}], output='screen'),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', str(package_dir / 'rviz' / 'topology_planning.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')), output='screen',
            on_exit=Shutdown()),
    ])
