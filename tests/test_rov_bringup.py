"""ros/src/rov_bringup: the real ROV's MAVROS plugin set, the recording profile, and a test bag written and replayed
with that profile's MCAP options.

Pure-Python parts run anywhere; the launch files and the bag need host ROS 2 Jazzy (`uw test` runs this file with
/opt/ros/jazzy sourced, after colcon-building ros/src).
"""
import importlib.util
import sys
from pathlib import Path

import pytest
import yaml

WS = Path(__file__).resolve().parents[1]
PKG = WS / "ros" / "src" / "rov_bringup"
sys.path.insert(0, str(PKG))
from rov_bringup import record  # noqa: E402

#: MAVROS plugins with a path that can arm, change mode, write parameters or command motion
FORBIDDEN = {"command", "param", "setpoint_position", "setpoint_velocity", "setpoint_accel", "setpoint_attitude",
             "setpoint_raw", "setpoint_trajectory", "manual_control", "waypoint", "rallypoint", "geofence", "ftp",
             "actuator_control", "mount_control", "hil", "safety_area", "home_position"}


def test_mavros_loads_only_reading_plugins():
    p = yaml.safe_load((PKG / "config" / "mavros_pluginlists.yaml").read_text())["/**"]["ros__parameters"]
    assert p["plugin_denylist"] == ["*"], "deny everything, then allow back"
    allowed = set(p["plugin_allowlist"])
    assert not allowed & FORBIDDEN, f"write-capable plugins allowed: {sorted(allowed & FORBIDDEN)}"
    assert {"sys_status", "imu", "rc_io"} <= allowed, "state, IMU and motor outputs are what the profile records"
    assert not any("*" in a for a in allowed), "no wildcard in the allowlist: each plugin is a decision"


#: what control:=true adds to the telemetry set, and nothing else (M12, ros/src/station_keeper)
CONTROL_EXTRA = {"manual_control", "param", "setpoint_raw"}


def _allowlist(name):
    p = yaml.safe_load((PKG / "config" / name).read_text())["/**"]["ros__parameters"]
    assert p["plugin_denylist"] == ["*"], f"{name}: deny everything, then allow back"
    return p["plugin_allowlist"]


def test_the_control_set_is_opt_in_and_adds_exactly_three_plugins():
    telemetry = set(_allowlist("mavros_pluginlists.yaml"))
    control = _allowlist("mavros_pluginlists_control.yaml")
    assert len(control) == len(set(control)), "no plugin listed twice"
    assert set(control) - telemetry == CONTROL_EXTRA
    assert telemetry <= set(control), "the control set repeats the telemetry set (a later file replaces the list)"
    still_forbidden = FORBIDDEN - CONTROL_EXTRA
    assert {"command", "setpoint_position", "setpoint_velocity", "waypoint", "ftp"} <= still_forbidden
    assert not set(control) & still_forbidden, sorted(set(control) & still_forbidden)
    launch = (PKG / "launch" / "mavros.launch.py").read_text()
    assert 'DeclareLaunchArgument("control", default_value="false"' in launch, "control is off by default"


def _mavros_launch():
    pytest.importorskip("launch_ros", reason="host ROS 2 Jazzy")
    spec = importlib.util.spec_from_file_location("mavros_launch", PKG / "launch" / "mavros.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_a_controlling_mavros_is_not_sysid_1():
    """BlueOS >= 1.5's router is 1/191, MAVROS's default identity; ArduSub's GCS failsafe takes any heartbeat of the
    SYSID_MYGCS system. Telemetry keeps MAVROS's default 1/191."""
    m = _mavros_launch()
    assert m.identity(False, "", "191") == (1, 191)
    assert m.identity(True, "", "191") == (m.CONTROL_SYSID, 191) and m.CONTROL_SYSID not in (1, 255)
    assert m.identity(True, "200", "191") == (200, 191)
    with pytest.raises(ValueError, match="other than 1"):
        m.identity(True, "1", "191")
    with pytest.raises(ValueError):
        m.identity(False, "300", "191")


@pytest.mark.parametrize("control,plugins,sysid", [("false", "mavros_pluginlists.yaml", 1),
                                                   ("true", "mavros_pluginlists_control.yaml", 254)])
def test_the_launch_picks_the_plugin_set_and_the_identity(control, plugins, sysid):
    m = _mavros_launch()
    args = {"vehicle": "rov1", "fcu_url": "udp://:14555@", "tgt_system": "1", "control": control,
            "system_id": "", "component_id": "191"}
    params, got = m.settings(args)
    assert got == plugins and (PKG / "config" / got).is_file()
    assert params["system_id"] == sysid and params["component_id"] == 191 and params["fcu_url"] == "udp://:14555@"
    from launch import LaunchContext
    ctx = LaunchContext()
    ctx.launch_configurations.update(args)
    assert len(m._mavros(ctx)) == 1, "one MAVROS node"


def test_the_light_profile_records_mcap_without_compression():
    prof = record.load_profile("light", PKG)
    assert prof["storage"] == "mcap"
    opts = yaml.safe_load((PKG / "config" / prof["storage_config"]).read_text())
    assert opts["compression"] == "None", "zstd costs the Pi's CPU"
    t = record.topics(prof, "rov1")
    assert all(n.startswith("/rov1/mavros/") for n in t), "docs/topic_map.md §4.3 namespace"
    for needed in ("imu/data", "imu/static_pressure", "state", "rc/out"):
        assert f"/rov1/mavros/{needed}" in t
    assert all(ty.count("/msg/") == 1 for ty in t.values())


def test_the_record_command():
    cmd = record.command("light", "rov2", "/data/bags", stamp="2026-01-02_03-04-05", share=PKG)
    assert cmd[:5] == ["ros2", "bag", "record", "-s", "mcap"]
    assert cmd[cmd.index("--storage-config-file") + 1] == str(PKG / "config" / "mcap_light.yaml")
    assert cmd[cmd.index("-o") + 1] == "/data/bags/2026-01-02_03-04-05_light"
    assert cmd[cmd.index("--max-bag-duration") + 1] == "600"
    topics = cmd[cmd.index("--topics") + 1:]
    assert "/rov2/mavros/rc/out" in topics and len(topics) == len(record.load_profile("light", PKG)["topics"])


def _leaves(node):
    return [node] if isinstance(node, str) else _leaves(node["first"]) + _leaves(node["second"])


def test_the_foxglove_layout_shows_what_the_bringup_publishes():
    """foxglove/rov1_telemetry.json: every panel is placed, and every topic it reads is recorded by the light
    profile (so the layout also opens the bags), is ArduSub's status text, or comes from one of its user scripts."""
    import json
    import re
    lay = json.loads((PKG / "foxglove" / "rov1_telemetry.json").read_text())
    assert sorted(_leaves(lay["layout"])) == sorted(lay["configById"])
    known = set(record.topics(record.load_profile("light", PKG), "rov1")) | {"/rov1/mavros/statustext/recv"}
    scripts = {}
    for node in lay["userNodes"].values():
        src = node["sourceCode"]
        out = re.search(r'export const output = "([^"]+)"', src).group(1)
        ins = json.loads(re.search(r"export const inputs = (\[[^\]]*\])", src).group(1))
        assert out.startswith("/studio_script/") and set(ins) <= known, node["name"]
        scripts[out] = src
    read = []
    for cfg in lay["configById"].values():
        read += [p["value"] for p in cfg.get("paths", [])]
        read += [cfg[k] for k in ("path", "topicPath") if k in cfg]
        read += list(cfg.get("topics", {}))
    for p in read:
        topic = re.match(r"(/[^.\[]+)", p).group(1)
        assert topic in known or topic in scripts, f"{p}: nobody publishes {topic}"
        if topic in scripts:
            field = p[len(topic) + 1:]
            assert re.search(rf"\b{field}: number", scripts[topic]), f"{p}: not an output field of its script"


@pytest.mark.parametrize("name", ["mavros", "record", "bringup"])
def test_launch_files_describe(name):
    pytest.importorskip("launch_ros", reason="host ROS 2 Jazzy")
    spec = importlib.util.spec_from_file_location(name, PKG / "launch" / f"{name}.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ld = mod.generate_launch_description()
    args = {a.name for a in ld.entities if a.__class__.__name__ == "DeclareLaunchArgument"}
    assert "vehicle" in args


def test_a_bag_written_with_the_profile_replays(tmp_path):
    """Write a short bag of the profile's standard-message topics with its MCAP options, read it back."""
    rosbag2_py = pytest.importorskip("rosbag2_py", reason="host ROS 2 Jazzy")
    from rclpy.serialization import deserialize_message, serialize_message
    from rosidl_runtime_py.utilities import get_message

    prof = record.load_profile("light", PKG)
    topics = record.topics(prof, "rov1")
    usable = {}
    for name, ty in topics.items():
        try:
            usable[name] = (ty, get_message(ty))
        except (ModuleNotFoundError, AttributeError, ValueError):
            pass                                    # mavros_msgs is not on the host: the vehicle has it
    assert "/rov1/mavros/imu/data" in usable
    uri = str(tmp_path / "bag")
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap",
                                     storage_config_uri=str(PKG / "config" / prof["storage_config"])),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    for i, (name, (ty, cls)) in enumerate(usable.items()):
        w.create_topic(rosbag2_py.TopicMetadata(id=i, name=name, type=ty, serialization_format="cdr"))
    n = 20
    for k in range(n):
        for name, (ty, cls) in usable.items():
            msg = cls()
            if hasattr(msg, "header"):
                msg.header.stamp.sec, msg.header.frame_id = k, "rov1/base_link"
            w.write(name, serialize_message(msg), k * 50_000_000)
    del w
    files = list((tmp_path / "bag").glob("*.mcap"))
    assert len(files) == 1
    raw = files[0].read_bytes()
    assert b"zstd" not in raw and b"lz4" not in raw, "chunks must be stored uncompressed"
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    got = {}
    while r.has_next():
        name, data, _t = r.read_next()
        msg = deserialize_message(data, usable[name][1])
        got[name] = got.get(name, 0) + 1
        if hasattr(msg, "header"):
            assert msg.header.frame_id == "rov1/base_link"
    assert got == {name: n for name in usable}
