from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory('hospital_bringup'))
    options = {'gui': 'true', 'rviz': 'true', 'pedestrian': 'true', 'vision': 'true'}
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in options.items()],
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/dynamic_hospital.launch.py')),
            launch_arguments=({'world': str(share / 'worlds/hospital_v3.world')} |
                              {name: LaunchConfiguration(name) for name in options}).items()),
    ])
