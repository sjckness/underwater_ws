"""M12 P7, the cost monitor: uw/metrics.py (the simulator's datagrams), sim/tools/costprobe.py (the host probe and its
page) and ros/src/cost_monitor's ROS-free core. Host only, stdlib and a loopback socket; no docker, no GPU, no ROS."""
import json
import socket
import sys
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "sim" / "tools"))
sys.path.insert(0, str(ROOT / "ros" / "src" / "cost_monitor"))

import costprobe  # noqa: E402
from cost_monitor import core as cm  # noqa: E402
from uw import metrics  # noqa: E402


@pytest.fixture
def udp():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    s.settimeout(3.0)
    yield s
    s.close()


def test_the_emitter_sends_one_small_datagram_a_period(udp):
    port = udp.getsockname()[1]
    em = metrics.Emitter("physics", collect=lambda: {"packets_hz": 400.0, "stalls": 2}, addr=f"127.0.0.1:{port}",
                         period_s=0.2).start()
    try:
        got = [json.loads(udp.recv(65536)) for _ in range(3)]
    finally:
        em.close()
    assert [g["seq"] for g in got] == [1, 2, 3]
    g = got[-1]
    assert g["proto"] == "uwmetrics/1" and g["component"] == "physics" and g["metrics"]["packets_hz"] == 400.0
    assert g["cpu_pct"] is not None and g["cpu_pct"] >= 0.0
    assert g["rss_mb"] is None or g["rss_mb"] > 1.0
    assert len(json.dumps(g)) < metrics.MAX_BYTES


def test_a_failing_collect_still_reports_and_off_sends_nothing(udp, monkeypatch):
    port = udp.getsockname()[1]

    def boom():
        raise ZeroDivisionError("x")
    em = metrics.Emitter("pool", collect=boom, addr=f"127.0.0.1:{port}")
    em.send_once()
    g = json.loads(udp.recv(65536))
    assert g["metrics"] == {} and "ZeroDivisionError" in g["error"]
    monkeypatch.setenv("UW_METRICS", "off")
    assert metrics.address() is None and metrics.Emitter("x").start()._thread is None
    big = metrics.Emitter("pool", collect=lambda: {f"k{i}": "x" * 50 for i in range(100)}, addr=f"127.0.0.1:{port}")
    big.send_once()
    assert json.loads(udp.recv(65536))["metrics"] == {"truncated": pytest.approx(6000, rel=0.3)}


def test_the_physics_metrics_read_only_counters():
    from vehicles.common.physics_proc import metrics_collect

    class Srv:
        packets, stalls = 1000, 0
        step_ms = [0.3, 0.4, 0.5, 2.0]
        state = type("S", (), {"t": 12.0})()

        def sitl_alive(self):
            return True

    class Dev:
        count = {"velocity": 10, "locked": 9}
        clients = 1
    c = metrics_collect(Srv(), {"a50": Dev()})
    first = c()
    assert first["packets_hz"] is None and first["step_p95_ms"] == 2.0 and first["a50_locked"] == 9
    Srv.packets = 1400
    time.sleep(0.05)
    assert c()["packets_hz"] > 0


def test_the_probe_takes_datagrams_and_serves_a_page():
    p = costprobe.Probe(prefixes=("no-such-container-",), nvml=False)
    em = metrics.Emitter("physics", collect=lambda: {"packets_hz": 399.5, "step_p95_ms": 0.42})
    p.on_datagram(em.packet(), ("127.0.0.1", 1))
    p.on_datagram(b"not json", ("127.0.0.1", 1))
    p.on_datagram(json.dumps({"proto": "other"}).encode(), ("127.0.0.1", 1))
    p.sample()
    time.sleep(0.05)
    p.sample()                                          # the second sample has the deltas: host CPU, probe CPU
    snap = p.snapshot()
    assert set(snap["components"]) >= {"physics", "host", "costprobe"}
    assert snap["components"]["physics"]["metrics"]["packets_hz"] == 399.5
    assert snap["components"]["host"]["cpu_pct"] >= 0.0
    html = costprobe.page(snap)
    assert "<script" not in html and "http" not in html.split("<body>")[1], "no JavaScript, nothing external"
    assert "physics" in html and "<svg" in html and 'http-equiv="refresh"' in html
    vals = p.cockpit_values(snap)
    assert vals["phys_hz"] == 399.5 and all(len(k) <= 10 for k in costprobe.COCKPIT)


def test_named_value_float_for_mavlink2rest():
    m = costprobe.named_value_float("cpu_host", 123.4, 5000)
    assert m["message"]["type"] == "NAMED_VALUE_FLOAT" and len(m["message"]["name"]) == 10
    assert "".join(m["message"]["name"]).rstrip("\x00") == "cpu_host"
    assert m["header"]["system_id"] == 1 and m["message"]["value"] == 123.4
    long = costprobe.named_value_float("a_very_long_name", 1.0, 0)
    assert len(long["message"]["name"]) == 10


def test_sparkline_and_cgroup_paths(tmp_path):
    assert costprobe.sparkline([None, 1.0]).count("<polyline") == 0
    svg = costprobe.sparkline([0.0, 50.0, 100.0, float("nan"), 25.0])
    assert svg.count(",") == 4                          # four finite points
    (tmp_path / "system.slice" / "docker-abc.scope").mkdir(parents=True)
    (tmp_path / "system.slice" / "docker-abc.scope" / "cpu.stat").write_text("usage_usec 1500\nuser_usec 1000\n")
    scope = costprobe.container_scope("abc", tmp_path)
    assert scope is not None and costprobe.cpu_usage_usec(scope) == 1500
    assert costprobe.container_scope("nope", tmp_path) is None


# ----------------------------------------------------------------------------------------- the ROS side, no ROS
SNAP = {"host": "linus", "components": {
    "uw-pool-sitl": {"kind": "container", "cpu_pct": 8.5, "mem_mb": 40.0, "age_s": 0.4, "metrics": {}},
    "physics": {"kind": "process", "cpu_pct": 12.0, "mem_mb": 90.0, "age_s": 0.8,
                "metrics": {"packets_hz": 400.0, "sitl": True, "name": "x"}},
    "gpu": {"kind": "gpu", "util_pct": 31.0, "mem_mb": 3100.0, "age_s": 0.2, "metrics": {"mem_total_mb": 10240.0}},
    "pool": {"kind": "process", "cpu_pct": 140.0, "age_s": 30.0, "metrics": {"fps": 30.0}},
    "busy": {"kind": "container", "cpu_pct": 250.0, "age_s": 0.1, "metrics": {}}}}


def test_scalars_skip_stale_bools_and_strings():
    s = cm.scalars(SNAP)
    assert s[("physics", "packets_hz")] == 400.0 and s[("uw-pool-sitl", "cpu_pct")] == 8.5
    assert ("physics", "sitl") not in s and ("physics", "name") not in s
    assert not [k for k in s if k[0] == "pool"], "30 s old: stale"


def test_rows_levels():
    r = {name: (level, msg) for name, level, msg, _ in cm.rows(SNAP, cpu_warn_pct=200.0)}
    assert r["pool"][0] == 3 and r["busy"][0] == 1 and r["physics"][0] == 0 and r["gpu"][0] == 0


def test_topic_names_are_ros_legal():
    assert cm.topic_name("uw-pool-sitl", "cpu_pct") == "uw_pool_sitl/cpu_pct"
    assert cm.topic_name("extension-itskalvikblueosros2010", "mem.mb") == "extension_itskalvikblueosros2010/mem_mb"
    assert cm.topic_name("9lives", "x") == "_9lives/x"


def test_the_ros_side_speaks_the_simulators_datagram():
    h = cm.HostCost()
    h.sample()
    s = h.sample()
    assert s["cores"] >= 1 and "mem_mb" in s
    p = costprobe.Probe(prefixes=("none-",), nvml=False)
    p.on_datagram(cm.uwmetrics("ros_host", s, 1), ("10.0.0.5", 1))
    assert p.snapshot()["components"]["ros_host"]["from"] == "10.0.0.5"
