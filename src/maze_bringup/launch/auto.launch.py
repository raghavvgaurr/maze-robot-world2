import os

from ament_index_python.packages import get_package_share_directory as pkg
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(pkg('maze_bringup'), 'launch', 'sim.launch.py')),
        launch_arguments={'world': LaunchConfiguration('world')}.items())

    planner_params = {
        'goal_x': ParameterValue(LaunchConfiguration('goal_x'), value_type=float),
        'goal_y': ParameterValue(LaunchConfiguration('goal_y'), value_type=float),
        'algorithm': ParameterValue(LaunchConfiguration('algorithm'), value_type=str),
    }

    return LaunchDescription([
        # goal is in the odom frame: x forward from spawn, y to the left
        DeclareLaunchArgument('goal_x', default_value='8.9'),
        DeclareLaunchArgument('goal_y', default_value='0.0'),
        DeclareLaunchArgument('algorithm', default_value='astar'),
        DeclareLaunchArgument('world', default_value='world2.sdf'),
        sim,
        Node(package='obstacle_detector', executable='obstacle_detector_node',
             output='screen'),
        Node(package='maze_mapping', executable='mapper_node', output='screen'),
        Node(package='maze_planner', executable='planner_node',
             parameters=[planner_params], output='screen'),
        Node(package='maze_controller', executable='controller_node',
             output='screen'),
    ])
