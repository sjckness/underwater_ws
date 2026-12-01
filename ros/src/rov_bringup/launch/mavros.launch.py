"""MAVROS to ArduSub from inside the BlueOS ROS 2 extension: telemetry only, unless control:=true.

    ros2 launch rov_bringup mavros.launch.py [vehicle:=rov1] [fcu_url:=tcp://127.0.0.1:5777] [control:=false]
                                             [system_id:=] [component_id:=191]

BlueOS's router serves its "Internal Link" as a TCP server on 127.0.0.1:5777 and the extension runs in the Pi's host
network, hence the default fcu_url. In the pool (M12) MAVROS gets its own udpout endpoint of BlueOS's router instead
(sim/tools/pool_blueos_setup.py --mavros-endpoint), so fcu_url:=udp://:14555@.

The plugin set is config/mavros_pluginlists.yaml: no plugin that can arm, change mode or write a parameter is loaded.
control:=true (opt-in, for ros/src/station_keeper) loads config/mavros_pluginlists_control.yaml instead: the same plus
manual_control, param and setpoint_raw. The rest of the configuration is MAVROS's own apm_config.yaml.

system_id: empty means MAVROS's default 1 for telemetry and **254** with control:=true. MAVROS 2.10's default identity
1/191 is also the one of BlueOS >= 1.5's router (mavlink-server), and a controller must not share the vehicle's
system: ArduSub refreshes its GCS failsafe on the heartbeat of any component of the SYSID_MYGCS system.
Topics: /<vehicle>/mavros/... as docs/topic_map.md §4.3 names them for the HIL vehicle.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

#: the controlling MAVROS's MAVLink system id when none is given (SYSID_MYGCS while the keeper has the seat)
CONTROL_SYSID = 254


def identity(control: bool, system_id: str, component_id: str) -> tuple[int, int]:
    """(system_id, component_id) for MAVROS: an explicit value wins; otherwise 1 for telemetry, CONTROL_SYSID with
    control. A controlling MAVROS on sysid 1 is refused."""
    sysid = int(system_id) if str(system_id).strip() else (CONTROL_SYSID if control else 1)
    if control and sysid == 1:
        raise ValueError("control:=true needs a system_id other than 1 (the vehicle's own system)")
    if not 1 <= sysid <= 255:
        raise ValueError(f"system_id {sysid} is not a MAVLink system id")
    return sysid, int(component_id)


def _truthy(v: str) -> bool:
    return str(v).strip().lower() in ("1", "true", "yes", "on")


def settings(args: dict) -> tuple[dict, str]:
    """MAVROS's own parameters and the plugin-list file, from the launch arguments (strings)."""
    control = _truthy(args["control"])
    sysid, compid = identity(control, args["system_id"], args["component_id"])
    params = {"fcu_url": args["fcu_url"], "gcs_url": "", "tgt_system": int(args["tgt_system"]), "tgt_component": 1,
              "fcu_protocol": "v2.0", "system_id": sysid, "component_id": compid}
    return params, "mavros_pluginlists_control.yaml" if control else "mavros_pluginlists.yaml"


def _mavros(context):
    args = {k: LaunchConfiguration(k).perform(context)
            for k in ("vehicle", "fcu_url", "tgt_system", "control", "system_id", "component_id")}
    params, plugins = settings(args)
    return [Node(package="mavros", executable="mavros_node", namespace=[args["vehicle"], "/mavros"], output="screen",
                 parameters=[
                     params,
                     PathJoinSubstitution([FindPackageShare("rov_bringup"), "config", plugins]),
                     PathJoinSubstitution([FindPackageShare("mavros"), "launch", "apm_config.yaml"]),
                 ])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("vehicle", default_value="rov1", description="namespace: /<vehicle>/mavros"),
        DeclareLaunchArgument("fcu_url", default_value="tcp://127.0.0.1:5777",
                              description="BlueOS internal link; udp://:14555@ for the pool's BlueOS endpoint"),
        DeclareLaunchArgument("tgt_system", default_value="1"),
        DeclareLaunchArgument("control", default_value="false",
                              description="true: also manual_control, param, setpoint_raw (the station keeper)"),
        DeclareLaunchArgument("system_id", default_value="",
                              description=f"MAVROS's own sysid; empty: 1, or {CONTROL_SYSID} with control:=true"),
        DeclareLaunchArgument("component_id", default_value="191"),
        OpaqueFunction(function=_mavros),
    ])
