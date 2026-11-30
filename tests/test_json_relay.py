"""deploy/hil/pi/json_relay.py: the UDP relay between BlueOS's SITL (127.0.0.1:9002) and the physics on linus.

A fake SITL on an ephemeral port, the relay, and the real physics server (the HIL preset), all on loopback (host,
numpy only). The relay itself is standard library only: it runs in the extension on the Pi.
"""
import json
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "deploy" / "hil" / "pi"))

import json_relay  # noqa: E402
from uw import config  # noqa: E402
from vehicles.common.physics_proc import make_pool_server  # noqa: E402
from vehicles.common.physics_udp import MAGIC_16  # noqa: E402

RELAY = ROOT / "deploy" / "hil" / "pi" / "json_relay.py"


def servo(frame, pwm=1500):
    return struct.pack("<HHI16H", MAGIC_16, 400, frame, *([pwm] * 16))


@pytest.fixture
def physics():
    c = config.load(config.POOL_CONFIG, presets=["hil_pi"])
    c["physics"].update(bind="127.0.0.1", port=0, rtf=0.0)
    c["physics"]["control"]["enabled"] = False
    srv = make_pool_server(c).start()
    yield srv
    srv.close()


@pytest.fixture
def relay(physics):
    r = json_relay.Relay(("127.0.0.1", 0), ("127.0.0.1", physics.port))
    th = threading.Thread(target=r.serve, daemon=True)
    th.start()
    yield r
    r.stop_flag.set()
    th.join(2.0)
    r.close()


class Sitl:
    """ArduSub's side: an unbound-then-ephemeral UDP socket that sends and waits for the reply."""

    def __init__(self, to):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.settimeout(2.0)
        self.to = to

    def step(self, frame, pwm=1500) -> dict:
        self.s.sendto(servo(frame, pwm), self.to)
        return json.loads(self.s.recvfrom(4096)[0].decode().strip())

    def close(self):
        self.s.close()


def test_replies_come_back_to_sitls_port_and_the_round_trip_is_measured(physics, relay):
    sitl = Sitl(relay.listen_addr)
    try:
        for i in range(200):
            r = sitl.step(i)
        assert r["timestamp"] == pytest.approx(200 / 400)
        st = relay.stats()
        assert st["to_physics"] == st["to_sitl"] == 200 and st["resends"] == 0 and physics.packets == 200
        assert st["sitl"] == "127.0.0.1:%d" % sitl.s.getsockname()[1] and st["frame"] == 199
        assert st["rtt_ms"]["n"] == 200 and 0.0 < st["rtt_ms"]["p50"] <= st["rtt_ms"]["p99"] <= st["rtt_ms"]["max"]
        assert st["rate_hz"] > 0 and st["waiting_reply"] is False
    finally:
        sitl.close()


def test_a_resend_is_counted_and_answered_from_the_physics_cache(physics, relay):
    sitl = Sitl(relay.listen_addr)
    try:
        for i in range(10):
            last = sitl.step(i)
        assert sitl.step(9) == last                      # SITL's resend after a lost reply
        assert relay.stats()["resends"] == 1 and physics.dup == 1 and physics.packets == 10
    finally:
        sitl.close()


def test_packets_from_elsewhere_do_not_reach_sitl(physics, relay):
    sitl = Sitl(relay.listen_addr)
    stranger = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sitl.step(0)
        stranger.sendto(b"\n{\"timestamp\":99}\n", ("127.0.0.1", relay.outside.getsockname()[1]))
        time.sleep(0.2)
        assert relay.stats()["foreign"] == 1
        assert sitl.step(1)["timestamp"] == pytest.approx(2 / 400)      # the stranger's reply never arrived
    finally:
        stranger.close()
        sitl.close()


def test_the_command_line_writes_its_status_and_stops_on_sigterm(physics, tmp_path):
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()
    status = tmp_path / "relay.json"
    proc = subprocess.Popen([sys.executable, "-I", str(RELAY), "--to", f"127.0.0.1:{physics.port}",
                             "--listen", f"127.0.0.1:{port}", "--status", str(status), "--interval", "0.2"],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    sitl = Sitl(("127.0.0.1", port))
    try:
        for _ in range(50):                               # until it listens
            try:
                sitl.s.settimeout(0.1)
                sitl.step(0)
                break
            except OSError:
                time.sleep(0.05)
        sitl.s.settimeout(2.0)
        for i in range(1, 100):
            sitl.step(i)
        time.sleep(0.5)
        st = json.loads(status.read_text())
        assert st["to_physics"] >= 100 and st["rtt_ms"]["n"] >= 100 and st["to"] == f"127.0.0.1:{physics.port}"
    finally:
        sitl.close()
        proc.terminate()
        out, _ = proc.communicate(timeout=5)
    assert proc.returncode == 0, out
    assert json.loads(status.read_text())["stopped"] is True
    assert "json_relay: listening on 127.0.0.1:%d" % port in out
