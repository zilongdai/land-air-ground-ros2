from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def actions(context):
    scenario = LaunchConfiguration('scenario').perform(context)
    share = Path(get_package_share_directory('land_air_ground'))
    config = share / 'rviz' / (scenario + '.rviz')
    planner = Node(
        package='land_air_ground', executable='planner', output='screen',
        parameters=[{
            'scenario': scenario,
            'speed': ParameterValue(LaunchConfiguration('speed'), value_type=float),
            'loop': ParameterValue(LaunchConfiguration('loop'), value_type=bool),
            'output_dir': ParameterValue(LaunchConfiguration('output_dir'), value_type=str),
        }],
    )
    view = Node(
        package='rviz2', executable='rviz2', arguments=['-d', str(config)],
        condition=IfCondition(LaunchConfiguration('rviz')), output='screen',
    )
    return [planner, view]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario', default_value='g1', choices=['g1', 'g2']),
        DeclareLaunchArgument('speed', default_value='1.0'),
        DeclareLaunchArgument('loop', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('output_dir', default_value=str(Path.home() / 'land_air_results')),
        OpaqueFunction(function=actions),
    ])
