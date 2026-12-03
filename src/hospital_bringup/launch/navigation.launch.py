from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('hospital_bringup'))
    nav2 = Path(get_package_share_directory('nav2_bringup'))
    mission = Path(get_package_share_directory('hospital_mission'))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(share / 'worlds/hospital.world')),
        DeclareLaunchArgument('dynamic_passage', default_value='false'),
        DeclareLaunchArgument('detour_enabled', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_composition', default_value='True'),
        DeclareLaunchArgument('camera_width', default_value='0'),
        DeclareLaunchArgument('tray', default_value='false'),
        DeclareLaunchArgument('facility_door', default_value='false'),
        DeclareLaunchArgument('route_selection', default_value='false'),
        DeclareLaunchArgument('traffic_memory', default_value='true'),
        DeclareLaunchArgument('camera_rate', default_value='0'),
        DeclareLaunchArgument('nav_params', default_value=str(share / 'config/nav2.yaml')),
        DeclareLaunchArgument('mission_config', default_value=str(mission / 'config/locations.yaml')),
        DeclareLaunchArgument('person_guard', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('map', default_value=str(share / 'maps/hospital.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/simulation.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui'), 'camera_rate': LaunchConfiguration('camera_rate'), 'tray': LaunchConfiguration('tray'), 'camera_width': LaunchConfiguration('camera_width'), 'world': LaunchConfiguration('world')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2 / 'launch/bringup_launch.py')),
            launch_arguments={
                'slam': 'False', 'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('nav_params'),
                'use_sim_time': 'true', 'autostart': 'true', 'use_composition': LaunchConfiguration('use_composition'),
            }.items()),
        Node(package='hospital_mission', executable='mission_manager',
             parameters=[LaunchConfiguration('mission_config'), {
                 key: ParameterValue(LaunchConfiguration(key), value_type=bool)
                 for key in ('person_guard', 'dynamic_passage', 'detour_enabled',
                             'facility_door', 'route_selection', 'traffic_memory')
             }], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'config/hospital.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
