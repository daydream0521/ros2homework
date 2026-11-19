from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnShutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def spawn_robot(context, tb3):
    rate = float(LaunchConfiguration('camera_rate').perform(context))
    if rate == 0:
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(tb3 / 'launch/spawn_turtlebot3.launch.py')),
            launch_arguments={'x_pose': '-4.5', 'y_pose': '0.0'}.items())]
    model = ET.parse(tb3 / 'models/turtlebot3_waffle_pi/model.sdf')
    camera = model.find(".//sensor[@type='camera']")
    camera.find('update_rate').text = str(rate)
    width = int(LaunchConfiguration('camera_width').perform(context))
    if width:
        camera.find('camera/image/width').text = str(width)
        camera.find('camera/image/height').text = str(width * 3 // 4)
        model.find(".//sensor[@type='imu']/update_rate").text = '50'
    with tempfile.NamedTemporaryFile(prefix='hospital-waffle-', suffix='.sdf', delete=False) as stream:
        model.write(stream)
        path = Path(stream.name)
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda context: path.unlink(missing_ok=True))])),
        Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
             arguments=['-entity', 'waffle_pi', '-file', str(path), '-x', '-4.5', '-z', '0.01']),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('hospital_bringup'))
    tb3 = Path(get_package_share_directory('turtlebot3_gazebo'))
    gazebo = Path(get_package_share_directory('gazebo_ros')) / 'launch'
    urdf = (tb3 / 'urdf/turtlebot3_waffle_pi.urdf').read_text()
    return LaunchDescription([
        DeclareLaunchArgument('camera_width', default_value='0'),
        DeclareLaunchArgument('camera_rate', default_value='0'),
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
        OpaqueFunction(function=spawn_robot, args=[tb3]),
    ])
