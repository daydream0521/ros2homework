from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('hospital_bringup'))
    mission = Path(get_package_share_directory('hospital_mission'))
    door = LaunchConfiguration('door')
    options = {'gui': 'true', 'rviz': 'true', 'pedestrian': 'true', 'vision': 'true'}
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in options.items()],
        DeclareLaunchArgument('door', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/dynamic_hospital.launch.py')),
            launch_arguments=({'world': str(share / 'worlds/hospital_v3.world'),
                               'tray': door,
                               'mission_config': PythonExpression([
                                   "'", str(mission / 'config/locations_v3.yaml'), "' if '",
                                   door, "' == 'true' else '",
                                   str(mission / 'config/locations_dynamic.yaml'), "'"])} |
                              {name: LaunchConfiguration(name) for name in options}).items()),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-entity', 'hospital_sliding_door', '-file', str(share / 'worlds/sliding_door.sdf')],
             condition=IfCondition(door), output='screen'),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-entity', 'hospital_medicine', '-file', str(share / 'worlds/medicine.sdf')],
             condition=IfCondition(door), output='screen'),
        Node(package='hospital_bringup', executable='door', parameters=[{'use_sim_time': True}],
             condition=IfCondition(door), output='screen'),
    ])
