"""vehicles/common/physics_proc.py: the physics server in its own process, read through shared memory (host, numpy only).

A fake SITL client speaks the JSON protocol to the child, as in tests/test_physics_udp.py.
"""
import itertools
import socket
import struct
import sys
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from uw import config  # noqa: E402
from vehicles.common.physics_udp import MAGIC_16  # noqa: E402
from vehicles.common.physics_proc import PhysicsProcess, make_pool_server  # noqa: E402


@pytest.fixture
def cfg():
    c = config.load(config.POOL_CONFIG)
    c["physics"]["port"] = 0           # ephemeral: never collides with a real SITL on 9002
    c["physics"]["rtf"] = 0.0          # unpaced
    c["dvl"]["device"].update(bind="127.0.0.1", tcp_port=0, http_port=0)    # the emulated A50, likewise
    c["physics"]["control"].update(port=0, bind=["127.0.0.1"])              # and the control channel (a running
    return c                                                                 #   pool holds 9020)


def servo(pwm, frame=0):
    pwm = list(pwm) + [1500] * (16 - len(pwm))
    return struct.pack("<HHI16H", MAGIC_16, 400, frame, *pwm)


FRAMES = itertools.count(1)        # SITL's frame count never goes back while it runs (a drop means it restarted)


def fly(port, pwm, n):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(2.0)
    try:
        for _ in range(n):
            s.sendto(servo(pwm, next(FRAMES)), ("127.0.0.1", port))
            s.recvfrom(4096)
    finally:
        s.close()


def test_pool_server_starts_floating_at_the_configured_pose(cfg):
    srv = make_pool_server(cfg)
    p, r = srv.body_pose()
    x, y, z, yaw = cfg["vehicle"]["start"]
    assert np.allclose(p, [x, y, z], atol=1e-9)
    assert np.isclose(np.degrees(np.arctan2(r[1, 0], r[0, 0])), yaw, atol=1e-6)
    assert srv.vehicle.surface_model and srv.vehicle.params.n_thrusters == 8


def test_the_child_flies_and_the_parent_reads_it(cfg):
    proc = PhysicsProcess(cfg).start()
    try:
        assert proc.port and proc.error is None
        p0, _ = proc.body_pose()
        # a climb demand from the surface would leave the water: dive instead, verticals above 1500 (ArduSub's
        # climb factor is -1), with the tilt servo (SERVO9) and the lights (SERVO10) somewhere recognisable
        aux = [1500] * 8 + [1700, 1300]
        fly(proc.port, [1500, 1500, 1500, 1500, 1800, 1800, 1800, 1800] + aux[8:], 800)
        p1, r1 = proc.body_pose()
        assert p1[2] < p0[2] - 0.3, f"it must dive: z {p0[2]:.3f} -> {p1[2]:.3f}"
        assert np.allclose(r1 @ r1.T, np.eye(3), atol=1e-9)
        assert proc.aux_pwm(9) == 1700 and proc.aux_pwm(10) == 1300
        st = proc.stats()
        assert st["packets"] == 800 and st["t"] == pytest.approx(2.0)
        v, w, t = proc.body_twist()
        assert t == pytest.approx(2.0) and v[2] > 0.05          # FRD: diving is +z
    finally:
        proc.close()
    assert proc.proc.returncode == 0, "the child must exit cleanly when the parent closes its stdin"


def test_a_busy_port_fails_the_start_with_a_clear_error(cfg):
    blocker = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    blocker.bind(("127.0.0.1", 0))
    cfg["physics"]["port"] = blocker.getsockname()[1]
    try:
        t0 = time.monotonic()
        with pytest.raises(RuntimeError, match="physics process"):
            PhysicsProcess(cfg).start()
        assert time.monotonic() - t0 < 15.0
    finally:
        blocker.close()


def test_the_child_runs_the_a50_and_reports_it(cfg):
    """The emulated DVL lives in the child (vehicles/common/a50.py): reachable on its ports, counted in the shared record."""
    import json
    import urllib.request
    proc = PhysicsProcess(cfg).start()
    try:
        tcp, http = proc.dvl_ports
        about = json.load(urllib.request.urlopen(f"http://127.0.0.1:{http}/api/v1/about", timeout=3))
        assert "DVL" in about["product_name"]
        client = socket.create_connection(("127.0.0.1", tcp), timeout=3)
        time.sleep(0.3)
        fly(proc.port, [1500] * 8, 800)                     # 2 s of simulated time: a few reports at 2-15 Hz
        time.sleep(0.3)
        data = client.recv(1 << 16).decode()
        client.close()
        kinds = {json.loads(line)["type"] for line in data.splitlines() if line.strip()}
        assert {"velocity", "position_local"} <= kinds
        dvl = proc.stats()["dvl"]
        assert dvl["reports"] >= 2 and dvl["locked"] == dvl["reports"]
    finally:
        proc.close()
    assert proc.proc.returncode == 0


def test_without_a_dvl_the_child_has_no_ports(cfg):
    cfg["dvl"]["enabled"] = False
    proc = PhysicsProcess(cfg).start()
    try:
        assert proc.dvl_ports is None and proc.stats()["dvl"]["reports"] == 0
    finally:
        proc.close()


def test_the_current_reaches_the_child_and_carries_the_vehicle(cfg):
    """config current: -> stdin JSON -> make_pool_server -> the Fossen model: a disarmed vehicle at the surface
    drifts with the water (0.3 m/s towards +y), and the DVL's velocity source (the body twist) sees it."""
    cfg["dvl"]["enabled"] = False
    cfg["current"].update(speed_mps=0.3, direction_deg=90.0)
    proc = PhysicsProcess(cfg).start()
    try:
        p0, _ = proc.body_pose()
        fly(proc.port, [1500] * 8, 8000)                    # 20 s, neutral PWM: thrusters off
        p1, r1 = proc.body_pose()
        v, _, t = proc.body_twist()
        v_tank = r1 @ (v * np.array([1.0, -1.0, -1.0]))     # FRD -> FLU, then into the tank
        assert t == pytest.approx(20.0)
        assert v_tank[1] > 0.25 and abs(v_tank[0]) < 0.02, v_tank
        assert p1[1] - p0[1] > 3.0 and abs(p1[0] - p0[0]) < 0.3
    finally:
        proc.close()
    assert proc.proc.returncode == 0


# ------------------------------------------------------- vehicle.geo: the home point placed on the Earth
# SIM_JSON of 4.7.2 (libraries/SITL/SIM_JSON.{h,cpp}, read 2026-12-21) uses latitude/longitude/altitude INSTEAD
# of "position" when all three are there, and takes the FIRST frame's as its home. That is how the BlueBoat ends
# up at the bench although BlueOS starts every SITL with --home -27.563,-48.459 (docs/BLUEBOAT.md).

TORINO = (45.0703, 7.6869, 239.0)


def test_the_pool_sends_no_geo(cfg):
    """Underwater worlds keep the reply they have always had, and SITL keeps the home it was started with."""
    from vehicles.common.physics_proc import geo_from_config
    assert all(v is None for v in cfg["vehicle"]["geo"].values())   # all three null: the key is a mapping, so a
    assert geo_from_config(cfg) is None                             #   preset can fill it in (--preset blueboat)
    srv = make_pool_server(cfg)
    assert srv.geo is None and srv.geo_of(np.zeros(3)) is None


def test_geo_of_inverts_ardupilots_distance_ned(cfg):
    """geo_of is the inverse of Location::get_distance_NED_double, so a metre north reads back as a metre north."""
    from vehicles.common.physics_udp import AP_LATLON_TO_M
    cfg["vehicle"]["geo"] = {"latitude_deg": TORINO[0], "longitude_deg": TORINO[1], "altitude_m": TORINO[2]}
    srv = make_pool_server(cfg)
    assert srv.geo == TORINO
    home = srv.home_ned
    assert srv.geo_of(home) == pytest.approx(TORINO)
    north = srv.geo_of(home + np.array([1.0, 0.0, 0.0]))
    east = srv.geo_of(home + np.array([0.0, 1.0, 0.0]))
    down = srv.geo_of(home + np.array([0.0, 0.0, 1.0]))
    assert (north[0] - TORINO[0]) * 1e7 * AP_LATLON_TO_M == pytest.approx(1.0)
    assert (east[1] - TORINO[1]) * 1e7 * AP_LATLON_TO_M * np.cos(np.radians(TORINO[0])) == pytest.approx(1.0)
    assert north[1:] == pytest.approx(TORINO[1:]) and east[0] == pytest.approx(TORINO[0])
    assert down[2] == pytest.approx(TORINO[2] - 1.0)       # NED down: deeper is lower above the sea


def test_a_partial_geo_is_refused(cfg):
    """Fewer than three keys and SIM_JSON silently falls back to "position": better to stop here."""
    from uw.config import ConfigError
    from vehicles.common.physics_proc import geo_from_config
    cfg["vehicle"]["geo"] = {"latitude_deg": 45.0, "longitude_deg": 7.0, "altitude_m": None}
    with pytest.raises(ConfigError, match="altitude_m"):
        geo_from_config(cfg)


def test_the_first_frame_already_carries_the_geo(cfg):
    """SITL sets its home from the first frame only, so the very first reply has to have the three keys."""
    cfg["vehicle"]["geo"] = {"latitude_deg": TORINO[0], "longitude_deg": TORINO[1], "altitude_m": TORINO[2]}
    srv = make_pool_server(cfg).start()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(2.0)
    try:
        s.sendto(servo([1500] * 16, next(FRAMES)), ("127.0.0.1", srv.port))
        first = s.recvfrom(4096)[0].decode()
    finally:
        s.close()
        srv.close()
    assert '"latitude":' in first and '"longitude":' in first and '"altitude":' in first
    import json
    body = json.loads(first.strip())
    assert body["latitude"] == pytest.approx(TORINO[0], abs=1e-6)
    assert body["longitude"] == pytest.approx(TORINO[1], abs=1e-6)
    # altitude is above mean sea level: the surface is TORINO[2], and the pool's start pose sits
    # water_level - start_z under it (0.12 m for the BlueROV2 Heavy floating at the top of the pool)
    depth = float(cfg["pool"]["water_level"]) - float(cfg["vehicle"]["start"][2])
    assert body["altitude"] == pytest.approx(TORINO[2] - depth, abs=0.01)
