import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    bringup = Path(get_package_share_directory('hospital_bringup'))
    vision = Path(get_package_share_directory('hospital_vision'))
    mission = Path(get_package_share_directory('hospital_mission'))
    actions = [
        DeclareLaunchArgument('world', default_value=str(bringup / 'worlds/hospital.world')),
        DeclareLaunchArgument('map', default_value=str(bringup / 'maps/hospital.yaml')),
        DeclareLaunchArgument('dynamic_passage', default_value='false'),
        DeclareLaunchArgument('detour_enabled', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('anomaly_capture', default_value=''),
        DeclareLaunchArgument('vision', default_value='true'),
        DeclareLaunchArgument('camera_width', default_value='0'),
        DeclareLaunchArgument('tray', default_value='false'),
        DeclareLaunchArgument('facility_door', default_value='false'),
        DeclareLaunchArgument('route_selection', default_value='false'),
        DeclareLaunchArgument('traffic_memory', default_value='true'),
        DeclareLaunchArgument('camera_rate', default_value='6'),
        DeclareLaunchArgument('person', default_value='true'),
        DeclareLaunchArgument('mission_config', default_value=str(mission / 'config/locations.yaml')),
        DeclareLaunchArgument('model', default_value=os.environ.get(
            'HOSPITAL_YOLO_MODEL', str(Path.home() / 'hospital_robot_ws/runtime/yolox-nano.onnx'))),
        DeclareLaunchArgument('vision_config', default_value=str(vision / 'config/vision.yaml')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / 'launch/navigation.launch.py')),
            launch_arguments=({key: LaunchConfiguration(value) for key, value in {
                'gui': 'gui', 'rviz': 'rviz', 'world': 'world', 'map': 'map', 'person_guard': 'vision', 'mission_config': 'mission_config', 'dynamic_passage': 'dynamic_passage', 'detour_enabled': 'detour_enabled', 'facility_door': 'facility_door', 'route_selection': 'route_selection', 'traffic_memory': 'traffic_memory'}.items()} | {'camera_rate': LaunchConfiguration('camera_rate'), 'tray': LaunchConfiguration('tray'), 'camera_width': LaunchConfiguration('camera_width'), 'use_composition': 'False',
                                  'nav_params': RewrittenYaml(
                                      source_file=str(bringup / 'config/nav2.yaml'), root_key=None,
                                      param_rewrites={'default_server_timeout': '250'}, convert_types=True)}).items()),
        Node(package='hospital_vision', executable='vision', name='hospital_vision',
             parameters=[LaunchConfiguration('vision_config'), {'model_path': LaunchConfiguration('model'),
                                                                  'anomaly_capture': ParameterValue(LaunchConfiguration('anomaly_capture'), value_type=str),
                                                                  'dynamic_passage': ParameterValue(LaunchConfiguration('dynamic_passage'), value_type=bool)}],
             condition=IfCondition(LaunchConfiguration('vision')), output='screen'),
    ]
    for asset in ('person', 'chair'):
        actions.append(Node(
            package='gazebo_ros', executable='spawn_entity.py',
            arguments=['-entity', f'hospital_{asset}', '-file', str(bringup / f'worlds/{asset}.sdf')],
            condition=IfCondition(LaunchConfiguration('person' if asset == 'person' else 'vision')),
            output='screen'))
    return LaunchDescription(actions)
