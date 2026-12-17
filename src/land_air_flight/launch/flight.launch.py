from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    scenario = LaunchConfiguration("scenario")
    output = LaunchConfiguration("output_dir")
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="g3"),
        DeclareLaunchArgument("output_dir", default_value="air_results"),
        DeclareLaunchArgument("repeat", default_value="3"),
        DeclareLaunchArgument("playback_rate", default_value="1.0"),
        DeclareLaunchArgument("show_inflated", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        Node(package="land_air_flight", executable="flight_demo", output="screen",
             parameters=[{"scenario": scenario, "output_dir": output,
                          "repeat": ParameterValue(LaunchConfiguration("repeat"), value_type=int),
                          "playback_rate": ParameterValue(LaunchConfiguration("playback_rate"), value_type=float),
                          "show_inflated": ParameterValue(LaunchConfiguration("show_inflated"), value_type=bool)}]),
        Node(package="rviz2", executable="rviz2", output="screen",
             condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", PathJoinSubstitution([FindPackageShare("land_air_flight"), "rviz", "flight.rviz"])])
    ])
