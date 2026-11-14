from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('hospital_bringup'))
    tb3 = Path(get_package_share_directory('turtlebot3_gazebo'))
    gazebo = Path(get_package_share_directory('gazebo_ros')) / 'launch'
    urdf = (tb3 / 'urdf/turtlebot3_waffle_pi.urdf').read_text()
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('world', default_value=str(share / 'worlds/hospital.world')),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle_pi'),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', [
            str(tb3 / 'models'), ':', EnvironmentVariable('GAZEBO_MODEL_PATH', default_value='')]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'gzserver.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'gzclient.launch.py')),
            condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': urdf}], output='screen'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(tb3 / 'launch/spawn_turtlebot3.launch.py')),
            launch_arguments={'x_pose': '-4.5', 'y_pose': '0.0'}.items()),
    ])
