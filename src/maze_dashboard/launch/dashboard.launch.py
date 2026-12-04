"""Maze web dashboard.

  ros2 launch maze_dashboard dashboard.launch.py            # http://localhost:8080
  ros2 launch maze_dashboard dashboard.launch.py port:=9000 use_sim_time:=false   # real robot
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('port', default_value='8080'),
        DeclareLaunchArgument('host', default_value='0.0.0.0'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map_dir', default_value='',
                              description='Where "save map" writes (default: <workspace>/maps)'),
    ]
    node = Node(
        package='maze_dashboard', executable='dashboard', name='maze_dashboard', output='screen',
        parameters=[{
            'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
            'host': LaunchConfiguration('host'),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            'map_dir': LaunchConfiguration('map_dir'),
        }],
    )
    return LaunchDescription(args + [node])
