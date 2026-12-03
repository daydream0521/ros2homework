from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('hospital_bringup'))
    mission = Path(get_package_share_directory('hospital_mission'))
    door = LaunchConfiguration('door')
    options = {'gui': 'true', 'rviz': 'true', 'pedestrian': 'true', 'vision': 'true',
               'route_selection': 'true', 'traffic_memory': 'true', 'camera_width': '480'}
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in options.items()],
        DeclareLaunchArgument('anomaly_capture', default_value=str(Path.home() / '.ros/hospital_anomalies')),
        DeclareLaunchArgument('pedestrian_config', default_value=str(share / 'config/pedestrian_v3.yaml')),
        DeclareLaunchArgument('console', default_value='true'),
        DeclareLaunchArgument('door', default_value='false'),
        DeclareLaunchArgument('door_mode', default_value='normal', choices=['normal','delayed','failed']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/dynamic_hospital.launch.py')),
            launch_arguments=({'world': str(share / 'worlds/hospital_v3.world'),
                               'tray': door,
                               'facility_door': door,
                               'pedestrian_config': LaunchConfiguration('pedestrian_config'),
                               'anomaly_capture': LaunchConfiguration('anomaly_capture'),
                               'mission_config': str(mission / 'config/locations_v3.yaml')} |
                              {name: LaunchConfiguration(name) for name in options}).items()),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-entity', 'hospital_wheelchair', '-file', str(share / 'worlds/wheelchair.sdf')],
             condition=IfCondition(LaunchConfiguration('pedestrian')), output='screen'),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-entity', 'hospital_sliding_door', '-file', str(share / 'worlds/sliding_door.sdf')],
             condition=IfCondition(door), output='screen'),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-entity', 'hospital_medicine', '-file', str(share / 'worlds/medicine.sdf')],
             condition=IfCondition(door), output='screen'),
        Node(package='hospital_bringup', executable='nurse_console',
             condition=IfCondition(LaunchConfiguration('console')), output='screen'),
        Node(package='hospital_bringup', executable='door', parameters=[{'use_sim_time': True,
                  'fault_mode': LaunchConfiguration('door_mode')}],
             condition=IfCondition(door), output='screen'),
    ])
