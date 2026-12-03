import os

from ament_index_python.packages import get_package_share_directory as pkg
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    world = PathJoinSubstitution(
        [pkg('maze_world'), 'worlds', LaunchConfiguration('world')])
    urdf = os.path.join(pkg('maze_robot_description'), 'urdf', 'maze_robot.urdf')
    bridge = os.path.join(pkg('maze_bringup'), 'config', 'bridge.yaml')
    with open(urdf) as f:
        robot_desc = f.read()

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items())

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_desc, 'use_sim_time': True}])

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'maze_robot',
                            '-x', '0', '-y', '-4.3', '-z', '0.15', '-Y', '1.5708'])

    br = Node(package='ros_gz_bridge', executable='parameter_bridge',
              parameters=[{'config_file': bridge}])

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='world2.sdf'),
        gz, rsp, spawn, br])
