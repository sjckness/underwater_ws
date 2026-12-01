"""The cost monitor, and (by default) a Foxglove bridge in the same place.

    ros2 launch cost_monitor cost_monitor.launch.py [probe_url:=http://127.0.0.1:9022/json] [foxglove:=true]
                                                    [foxglove_port:=8766]

The bridge listens on 8766, not on Foxglove's default 8765: on linus the host's loopback 8765 is taken by another
program, and the extension runs in the host's network. In Foxglove: "Open connection" -> ws://<machine>:8766, then the
layouts in sim/config/foxglove/.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("vehicle", default_value="rov1", description="unused; deploy passes it to every launch"),
        DeclareLaunchArgument("probe_url", default_value="http://127.0.0.1:9022/json",
                              description="sim/tools/costprobe.py on the sim host"),
        DeclareLaunchArgument("foxglove", default_value="true"),
        DeclareLaunchArgument("foxglove_port", default_value="8766"),
        Node(package="cost_monitor", executable="monitor", name="cost_monitor", output="screen",
             parameters=[{"probe_url": ParameterValue(LaunchConfiguration("probe_url"), value_type=str)}]),
        Node(package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge", output="screen",
             condition=IfCondition(LaunchConfiguration("foxglove")),
             parameters=[{"port": ParameterValue(LaunchConfiguration("foxglove_port"), value_type=int),
                          "address": "0.0.0.0", "send_buffer_limit": 50000000}]),
    ])
