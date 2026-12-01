"""The ROV's ROS side in one launch: MAVROS (telemetry only, unless control:=true), with record:=true the recording
profile, with foxglove:=true foxglove_bridge (the one in the extension image) on foxglove_port, all interfaces.

    ros2 launch rov_bringup bringup.launch.py [vehicle:=rov1] [fcu_url:=...] [control:=false] [system_id:=]
                                              [record:=true] [profile:=light] [foxglove:=true] [foxglove_port:=8765]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _include(name, args, **kw):
    path = PathJoinSubstitution([FindPackageShare("rov_bringup"), "launch", name])
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments={a: LaunchConfiguration(a) for a in args}.items(), **kw)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("vehicle", default_value="rov1"),
        DeclareLaunchArgument("fcu_url", default_value="tcp://127.0.0.1:5777"),
        DeclareLaunchArgument("control", default_value="false"),
        DeclareLaunchArgument("system_id", default_value=""),
        DeclareLaunchArgument("record", default_value="false"),
        DeclareLaunchArgument("profile", default_value="light"),
        DeclareLaunchArgument("out", default_value="/root/persistent_ws/bags"),
        DeclareLaunchArgument("foxglove", default_value="false"),
        DeclareLaunchArgument("foxglove_port", default_value="8765"),
        _include("mavros.launch.py", ["vehicle", "fcu_url", "control", "system_id"]),
        _include("record.launch.py", ["profile", "vehicle", "out"], condition=IfCondition(LaunchConfiguration("record"))),
        Node(package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge", output="log",
             parameters=[{"port": ParameterValue(LaunchConfiguration("foxglove_port"), value_type=int),
                          "address": "0.0.0.0"}],
             condition=IfCondition(LaunchConfiguration("foxglove"))),
    ])
