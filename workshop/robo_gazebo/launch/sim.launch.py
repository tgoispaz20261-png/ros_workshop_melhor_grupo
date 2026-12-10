import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gazebo_pkg = get_package_share_directory('robo_gazebo')
    description_pkg = get_package_share_directory('robo_description')

    world = os.path.join(gazebo_pkg, 'worlds', 'sala.sdf')
    xacro_file = os.path.join(description_pkg, 'urdf', 'robo.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world}'}.items())
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    # TODO 1: cria o robô no Gazebo lendo o tópico robot_description
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'robo', '-z', '0.45'],
        output='screen',
    )

    # TODO 2: liga a ponte Gazebo <-> ROS 2 usando o bridge.yaml
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': os.path.join(gazebo_pkg, 'config', 'bridge.yaml'),
            'use_sim_time': True,
        }],
        output='screen',
    )

    return LaunchDescription([gz, rsp, spawn, bridge])