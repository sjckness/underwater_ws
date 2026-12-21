"""vehicles/common/physics_udp.py with a fake SITL client speaking sim/tools/stub_physics.py's protocol (host, pure Python + numpy)."""
import json
import re
import socket
import struct
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim" / "tools"))

from uw import config  # noqa: E402
from uw.config import ConfigError  # noqa: E402
from vehicles.common.physics_udp import MAGIC_16, MAGIC_32, ArduSubPose, make_server, parse_servo, reply  # noqa: E402

import stub_physics  # noqa: E402

G = 9.80665


@pytest.fixture
def cfg():
    # room9: the body at the configured sonar pose is inside the room (in the tank it pokes through the -x wall)
    c = config.load(profile="linus", presets=["room9"])
    c["sim"]["physics_port"] = 0            # an ephemeral port: never collides with a real SITL or stub on 9002
    c["sim"]["physics_rtf"] = 0.0           # unpaced: the test runs as fast as the integrator
    return c


def servo(pwm, rate=400, frame=0, nch=16):
    pwm = list(pwm) + [1500] * (nch - len(pwm))
    return struct.pack("<HHI%dH" % nch, MAGIC_16 if nch == 16 else MAGIC_32, rate, frame, *pwm)


def as_json(frame: bytes) -> dict:
    s = frame.decode()
    assert s.startswith("\n") and s.endswith("\n")
    return json.loads(s.strip())


class Client:
    def __init__(self, port):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.settimeout(2.0)
        self.addr = ("127.0.0.1", port)

    def send(self, pkt) -> dict:
        self.s.sendto(pkt, self.addr)
        return as_json(self.s.recvfrom(4096)[0])

    def close(self):
        self.s.close()


def test_reply_has_the_stubs_layout():
    """Same keys, order and separators as the stub (SIM_JSON's parser is strstr + sscanf, not a JSON parser)."""
    keys = lambda b: re.findall(r'"(\w+)":', b.decode())            # noqa: E731
    seps = lambda b: sorted(set(re.findall(r"\d(, |,)[-\d]", b.decode())))  # noqa: E731
    ours = reply(1.0, [0, 0, 0], [0, 0, -G], [0, 0, 1.0], [0, 0, 0], [0, 0, 0])
    stub = stub_physics.reply(1.0, 1.0)
    assert keys(ours) == keys(stub)
    assert seps(ours) == seps(stub) == [", "]
    a, b = as_json(ours), as_json(stub)
    for k in ("position", "attitude", "velocity"):
        assert a[k] == pytest.approx(b[k])
    assert a["imu"]["accel_body"] == pytest.approx(b["imu"]["accel_body"])


def test_parse_servo_16_and_32_channels():
    assert parse_servo(servo([1100, 1900], nch=16))[2][:3] == (1100, 1900, 1500)
    r = parse_servo(servo([1600], rate=1200, frame=7, nch=32))
    assert r[0] == 1200 and r[1] == 7 and len(r[2]) == 32
    assert parse_servo(b"\x00" * 40) is None and parse_servo(b"\x1aH") is None


def test_neutral_pwm_hovers_and_reports_rest(cfg):
    srv = make_server(cfg).start()
    c = Client(srv.port)
    try:
        d0 = srv.state.position_ned[2] - srv.home_ned[2]
        first = c.send(servo([1500] * 16))
        assert first["timestamp"] == pytest.approx(1 / 400)
        assert first["imu"]["accel_body"] == pytest.approx([0.0, 0.0, -G], abs=0.1)   # +2 N net buoyancy: ~0.07 m/s^2 up
        assert first["position"][:2] == pytest.approx([0.0, 0.0], abs=1e-6)      # home = start point
        assert first["position"][2] == pytest.approx(d0, abs=1e-4)
        for i in range(399):
            last = c.send(servo([1500] * 16, frame=i + 1, nch=32 if i % 2 else 16))
        assert last["timestamp"] == pytest.approx(1.0)
        assert srv.packets == 400 and srv.error is None
        # +2.0 N net buoyancy: a zero-thrust BlueROV2 rises a little in 1 s, nothing else moves
        assert -0.2 < last["position"][2] - d0 < 0.0
        assert last["attitude"] == pytest.approx([0.0, 0.0, first["attitude"][2]], abs=1e-3)
    finally:
        c.close()
        srv.close()
    assert not srv.thread.is_alive()


@pytest.mark.parametrize("pwm,sign", [(1100, -1), (1900, 1)])
def test_vertical_thrusters_follow_ardusub(cfg, pwm, sign):
    """ArduSub's convention (tests/rov/test_motor_map.py): the verticals have climb factor -1, so a climb demand
    drives MOT_5, MOT_6 (channels 4, 5) BELOW 1500 us and the vehicle rises; above 1500 it dives."""
    srv = make_server(cfg).start()
    c = Client(srv.port)
    try:
        d0 = c.send(servo([1500] * 16))["position"][2]
        for i in range(400):
            r = c.send(servo([1500, 1500, 1500, 1500, pwm, pwm], frame=i + 1))
        assert sign * (r["position"][2] - d0) > 0.2          # NED: down is +z
        if sign < 0:                                          # diving, the soft bound over the sand stops it
            assert r["velocity"][2] < -0.1
    finally:
        c.close()
        srv.close()


def test_busy_port_is_a_clear_error(cfg):
    blocker = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    blocker.bind(("127.0.0.1", 0))
    cfg["sim"]["physics_port"] = blocker.getsockname()[1]
    try:
        with pytest.raises(ConfigError, match="busy"):
            make_server(cfg).start()
    finally:
        blocker.close()


def test_off_by_default():
    with pytest.raises(ConfigError, match="physics_port"):
        make_server(config.load(profile="linus"))


def test_tank_start_is_clamped_inside_the_bound():
    c = config.load(profile="linus")
    c["sim"]["physics_port"], c["sim"]["physics_rtf"] = 0, 0.0
    srv = make_server(c)
    p, _ = srv.body_pose()
    assert np.all(p >= srv.vehicle.bounds.lo - 1e-9) and np.all(p <= srv.vehicle.bounds.hi + 1e-9)
    srv.start()
    cl = Client(srv.port)
    try:
        r = cl.send(servo([1500] * 16))
        assert r["imu"]["accel_body"] == pytest.approx([0.0, 0.0, -G], abs=0.1)   # +2 N net buoyancy: ~0.07 m/s^2 up     # no bound kick at t = 0
    finally:
        cl.close()
        srv.close()


def test_ardusub_pose_starts_at_the_configured_sonar_pose(cfg):
    pose = ArduSubPose(cfg)
    try:
        here = pose.at(0.0)
        assert here.position == pytest.approx(cfg["sonar"]["position"], abs=1e-6)
        assert here.rpy_deg == pytest.approx([cfg["sonar"][k] for k in ("roll_deg", "pitch_deg", "yaw_deg")],
                                             abs=1e-6)
    finally:
        pose.close()


# ----------------------------------------------------------------- the frame counter (HIL over a cable, docs/HIL_PI.md)

def test_a_resend_is_answered_from_the_cache_without_integrating(cfg):
    """SITL resends the same packet after 1 s without a reply: the reply goes back again, nothing is integrated twice."""
    srv = make_server(cfg).start()
    c = Client(srv.port)
    try:
        for i in range(10):
            last = c.send(servo([1500] * 16, frame=i))
        again = c.send(servo([1500] * 16, frame=9))
        assert again == last and srv.dup == 1 and srv.packets == 10 and srv.steps == 10
        nxt = c.send(servo([1500] * 16, frame=10))
        assert nxt["timestamp"] == pytest.approx(last["timestamp"] + 1 / 400)
    finally:
        c.close()
        srv.close()


@pytest.mark.parametrize("mode", ["reset", "keep"])
def test_a_restarted_sitl_finds_the_vehicle_at_its_start_or_where_it_was(cfg, mode):
    """The frame count going down is a SITL restart. reset: back to the start pose at rest; keep: nothing moves.
    Either way the timestamps keep growing (SITL's clock must not go backwards)."""
    cfg["sim"]["physics_on_sitl_restart"] = mode
    srv = make_server(cfg).start()
    c = Client(srv.port)
    try:
        start = c.send(servo([1500] * 16, frame=0))
        for i in range(400):                                 # 1 s diving on the four verticals
            moved = c.send(servo([1500] * 4 + [1800] * 4, frame=i + 1))
        assert moved["position"][2] - start["position"][2] > 0.1
        after = c.send(servo([1500] * 16, frame=0))          # a fresh SITL starts counting at 0
        assert srv.resets == 1 and after["timestamp"] > moved["timestamp"]
        if mode == "reset":
            assert after["position"] == pytest.approx(start["position"], abs=1e-3)
            assert after["velocity"] == pytest.approx([0.0, 0.0, 0.0], abs=1e-2)
        else:
            assert after["position"][2] == pytest.approx(moved["position"][2], abs=0.01)
    finally:
        c.close()
        srv.close()


def test_skipped_frames_are_counted(cfg):
    srv = make_server(cfg).start()
    c = Client(srv.port)
    try:
        for f in (0, 1, 5, 6):
            c.send(servo([1500] * 16, frame=f))
        assert srv.missed == 3 and srv.dup == 0 and srv.resets == 0 and srv.packets == 4
    finally:
        c.close()
        srv.close()


def test_a_bad_restart_mode_is_a_config_error(cfg):
    cfg["sim"]["physics_on_sitl_restart"] = "teleport"
    with pytest.raises(ConfigError, match="on_sitl_restart"):
        make_server(cfg)


def test_stats_report_the_rate_and_the_real_time_factor(cfg):
    """Paced at rtf 1, 300 frames of 2.5 ms take 0.75 s of wall clock: rate ~400 Hz, rtf ~1."""
    cfg["sim"]["physics_rtf"] = 1.0
    srv = make_server(cfg).start()
    c = Client(srv.port)
    try:
        for i in range(300):
            c.send(servo([1500] * 16, frame=i))
        st = srv.stats()
        assert st["packets"] == 300 and st["steps"] == 300 and st["sitl"] is True
        assert st["rtf"] == pytest.approx(1.0, rel=0.1) and st["rate_hz"] == pytest.approx(400, rel=0.1)
        assert st["dup"] == st["missed"] == st["resets"] == 0
        assert 0.0 < st["step_ms"]["p50"] <= st["step_ms"]["p99"] <= st["step_ms"]["max"] and st["step_ms"]["n"] == 300
    finally:
        c.close()
        srv.close()


@pytest.fixture
def hil_cfg():
    """The HIL physics (sim/config/pool/presets/hil/hil_pi.yaml, the BlueROV2 Heavy) on loopback, unpaced."""
    c = config.load(config.POOL_CONFIG, presets=["hil_pi"])
    c["physics"].update(bind="127.0.0.1", port=0, rtf=0.0)
    c["physics"]["control"]["enabled"] = False
    return c


@pytest.mark.parametrize("ch", range(8))
def test_one_motor_at_a_time_through_the_link(hil_cfg, ch):
    """The Heavy through the JSON link: PWM 1700 on motor ch + 1 alone, from rest mid-water. After 0.1 s the body
    velocity and rates the reply reports have the signs of that thruster's column of the allocation matrix (force,
    then moment), so the server's channel mapping is ArduSub's (tests/rov/test_motor_map.py pins the columns
    against AP_Motors6DOF VECTORED_6DOF)."""
    from vehicles.common import frames as F
    from vehicles.common.physics_proc import make_pool_server
    hil_cfg["vehicle"]["start"][2] = 2.5                     # mid-water: no surface in the way
    srv = make_pool_server(hil_cfg).start()
    c = Client(srv.port)
    try:
        pwm = [1500] * 16
        pwm[ch] = 1700
        for i in range(40):
            r = c.send(servo(pwm, frame=i))
        params = srv.vehicle.params
        col = params.allocation[:, [t.channel for t in params.thrusters].index(ch)]
        rot = F.rot_from_rpy_deg(np.degrees(r["attitude"]))          # body FRD -> NED, from the reported attitude
        got = np.concatenate([rot.T @ np.array(r["velocity"]), r["imu"]["gyro"]])
        for k in np.flatnonzero(np.abs(col) > 1e-6):
            assert np.sign(got[k]) == np.sign(col[k]), f"motor {ch + 1}: dof {k} {got[k]:+.4f} vs column {col[k]:+.3f}"
    finally:
        c.close()
        srv.close()


def test_with_the_motors_off_the_heavy_floats_at_the_surface(hil_cfg):
    """What the Pi's SITL sees after `uw hil pi up`: 20 s at neutral PWM from the start pose, the +2 N net buoyancy
    keeps the vehicle at the surface, upright and still."""
    from vehicles.common.physics_proc import make_pool_server
    srv = make_pool_server(hil_cfg).start()
    c = Client(srv.port)
    try:
        first = c.send(servo([1500] * 16, frame=0))
        for i in range(8000):
            last = c.send(servo([1500] * 16, frame=i + 1))
        assert last["timestamp"] == pytest.approx(20.0 + 1 / 400)
        assert abs(last["position"][2] - first["position"][2]) < 0.05
        assert np.abs(last["attitude"][:2]).max() < np.radians(1.0)
        assert np.abs(last["velocity"]).max() < 0.02 and srv.error is None
    finally:
        c.close()
        srv.close()


# ------------------------------------------------------- vehicle.geo: the home point placed on the Earth
# SIM_JSON of 4.7.2 (libraries/SITL/SIM_JSON.{h,cpp}, read 2026-12-21) uses latitude/longitude/altitude INSTEAD
# of "position" when all three are there, and takes the first frame's as its home. That is how the BlueBoat sits
# at the bench although BlueOS starts every SITL with --home -27.563,-48.459 (docs/BLUEBOAT.md).

TORINO = (45.0703, 7.6869, 239.0)


def test_without_geo_the_reply_is_byte_for_byte_the_old_one():
    args = (1.25, [0.1, 0.2, 0.3], [0, 0, -G], [1.0, 2.0, 3.0], [0, 0, 0.5], [0.4, 0, 0])
    assert reply(*args) == reply(*args, geo=None)
    assert b"latitude" not in reply(*args)
    assert as_json(reply(*args)).keys() == {"timestamp", "imu", "position", "attitude", "velocity"}


def test_with_geo_the_three_keys_are_there_and_the_parser_can_read_them():
    """The keys SIM_JSON looks for, with no space after the colon: its parser does `p += strlen(key)+2`."""
    frame = reply(1.0, [0, 0, 0], [0, 0, -G], [0, 0, 0], [0, 0, 0], [0, 0, 0], geo=TORINO)
    for key, want in zip(("latitude", "longitude", "altitude"), TORINO):
        assert f'"{key}":' in frame.decode()
        assert float(re.search(rf'"{key}":(-?[\d.]+)', frame.decode()).group(1)) == pytest.approx(want)
    body = as_json(frame)
    assert list(body)[:4] == ["timestamp", "latitude", "longitude", "altitude"]
    assert "position" in body                     # still sent, and then ignored by SIM_JSON


def test_geo_resolves_well_below_ardupilots_own_quantisation():
    """ArduPilot keeps a Location in 1e-7 deg (~1.1 cm). The frame must not be the coarser of the two: at 1 cm
    of movement the printed latitude has to change by about ten counts of 1e-7, not zero."""
    a = reply(1.0, [0] * 3, [0] * 3, [0] * 3, [0] * 3, [0] * 3, geo=(45.0703, 7.6869, 239.0))
    b = reply(1.0, [0] * 3, [0] * 3, [0] * 3, [0] * 3, [0] * 3, geo=(45.0703 + 1e-7, 7.6869, 239.0))
    assert a != b
    lat = lambda f: float(re.search(r'"latitude":(-?[\d.]+)', f.decode()).group(1))   # noqa: E731
    assert lat(b) - lat(a) == pytest.approx(1e-7, rel=1e-3)
