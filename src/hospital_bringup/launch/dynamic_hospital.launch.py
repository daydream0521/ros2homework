from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('hospital_bringup'))
    mission = Path(get_package_share_directory('hospital_mission'))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(share / 'worlds/hospital_dynamic.world')),
        DeclareLaunchArgument('mission_config', default_value=str(mission / 'config/locations_dynamic.yaml')),
        DeclareLaunchArgument('mode', default_value='v2', choices=['baseline', 'v2']),
        DeclareLaunchArgument('detour', default_value='true'),
        DeclareLaunchArgument('tray', default_value='false'),
        DeclareLaunchArgument('facility_door', default_value='false'),
        DeclareLaunchArgument('route_selection', default_value='false'),
        DeclareLaunchArgument('traffic_memory', default_value='true'),
        DeclareLaunchArgument('camera_rate', default_value='4'),
        DeclareLaunchArgument('camera_width', default_value='480'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('anomaly_capture', default_value=''),
        DeclareLaunchArgument('vision', default_value='true'),
        DeclareLaunchArgument('pedestrian', default_value='true'),
        DeclareLaunchArgument('pedestrian_config', default_value=str(share / 'config/pedestrian.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/full_system.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                              'vision': LaunchConfiguration('vision'), 'person': 'false',
                              'anomaly_capture': LaunchConfiguration('anomaly_capture'),
                              'camera_rate': LaunchConfiguration('camera_rate'),
                              'camera_width': LaunchConfiguration('camera_width'),
                              'tray': LaunchConfiguration('tray'),
                              'mission_config': LaunchConfiguration('mission_config'),
                              'dynamic_passage': PythonExpression(["'", LaunchConfiguration('mode'), "' == 'v2'"]),
                              'detour_enabled': LaunchConfiguration('detour'),
                              'facility_door': LaunchConfiguration('facility_door'),
                              'route_selection': LaunchConfiguration('route_selection'),
                              'traffic_memory': LaunchConfiguration('traffic_memory'),
                              'map': str(share / 'maps/hospital_dynamic.yaml'),
                              'world': LaunchConfiguration('world')}.items()),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-entity', 'hospital_pedestrian', '-file', str(share / 'worlds/pedestrian.sdf')],
             condition=IfCondition(LaunchConfiguration('pedestrian')), output='screen'),
        Node(package='hospital_bringup', executable='pedestrian', name='hospital_pedestrian',
             parameters=[LaunchConfiguration('pedestrian_config')],
             condition=IfCondition(LaunchConfiguration('pedestrian')), output='screen'),
    ])
