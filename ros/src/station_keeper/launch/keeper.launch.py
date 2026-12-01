"""The station keeper, next to MAVROS with the control plugins (rov_bringup bringup.launch.py control:=true).

    ros2 launch station_keeper keeper.launch.py [vehicle:=rov1] [mode:=off] [params:=<yaml>]
    ros2 param set /rov1/station_keeper mode hold          # off | neutral | hold
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    vehicle = LaunchConfiguration("vehicle")
    return LaunchDescription([
        DeclareLaunchArgument("vehicle", default_value="rov1", description="namespace: /<vehicle>/station_keeper"),
        DeclareLaunchArgument("mode", default_value="off", description="off | neutral | hold at start"),
        DeclareLaunchArgument("params", default_value=PathJoinSubstitution(
            [FindPackageShare("station_keeper"), "config", "keeper.yaml"])),
        Node(package="station_keeper", executable="keeper", namespace=vehicle, name="station_keeper",
             output="screen", parameters=[LaunchConfiguration("params"),
                                          {"vehicle": vehicle,
                                           # a string: YAML would read a bare off as false
                                           "mode": ParameterValue(LaunchConfiguration("mode"), value_type=str)}]),
    ])
