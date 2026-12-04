"""Everything for the autonomous maze run: MuJoCo sim (viewer) + SLAM + flood-fill solver + Qt window.

  ros2 launch maze_solver maze_auto.launch.py
  ros2 launch maze_solver maze_auto.launch.py autostart:=false     # press "시작" in the window
  ros2 launch maze_solver maze_auto.launch.py world:=/abs/maze.yaml rows:=4 cols:=4 goal_row:=3 goal_col:=3

The robot spawns at the map origin facing +x, which is the centre of the start cell (0, 0).
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# install/maze_solver/share/maze_solver -> workspace root
WS = Path(get_package_share_directory('maze_solver')).parents[3]


def generate_launch_description():
    cfg = LaunchConfiguration
    args = [
        DeclareLaunchArgument('world', default_value=str(WS / 'worlds' / 'maze4.world')),
        DeclareLaunchArgument('slam_params', default_value=str(WS / 'params' / 'maze_mapper_params.yaml')),
        DeclareLaunchArgument('viewer', default_value='true', description='MuJoCo 3D window'),
        DeclareLaunchArgument('gui', default_value='true', description='Qt maze window'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('rows', default_value='4'),
        DeclareLaunchArgument('cols', default_value='4'),
        DeclareLaunchArgument('cell', default_value='0.5'),
        DeclareLaunchArgument('goal_row', default_value='3'),
        DeclareLaunchArgument('goal_col', default_value='3'),
    ]
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory('pinky_mujoco')) / 'launch' / 'launch_sim.launch.py')),
        launch_arguments={'world': cfg('world'), 'viewer': cfg('viewer')}.items())
    slam = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(str(Path(get_package_share_directory('pinky_navigation')) / 'launch' / 'gz_map_building.launch.xml')),
        launch_arguments={'slam_params_file': cfg('slam_params'), 'use_sim_time': 'True'}.items())
    solver = Node(
        package='maze_solver', executable='solver', name='maze_solver', output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': ParameterValue(cfg('autostart'), value_type=bool),
            'rows': ParameterValue(cfg('rows'), value_type=int),
            'cols': ParameterValue(cfg('cols'), value_type=int),
            'cell': ParameterValue(cfg('cell'), value_type=float),
            'goal_row': ParameterValue(cfg('goal_row'), value_type=int),
            'goal_col': ParameterValue(cfg('goal_col'), value_type=int),
        }])
    gui = Node(package='maze_solver', executable='gui', name='maze_gui', output='screen',
               parameters=[{'use_sim_time': True}], condition=IfCondition(cfg('gui')))
    # SLAM and the solver wait for the simulator to come up (/clock, /scan)
    return LaunchDescription(args + [sim, gui, TimerAction(period=4.0, actions=[slam, solver])])
