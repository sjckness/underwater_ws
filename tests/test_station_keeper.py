"""ros/src/station_keeper (M12 P8): the ROS-free core against our own vehicle model, ArduSub's mixer and stick
mapping, in closed loop with a current. Host test, numpy only (the node itself needs ROS and is tested live).

The loop: the keeper sees a 10 Hz estimate of the true state (1 cm noise, 0.15 s late, as an EKF over MAVLink would
deliver it) and sends sticks at 20 Hz; a stand-in for ArduSub's ALT_HOLD holds depth, heading and a level attitude
with the vertical and yaw channels; the sticks go through ``vehicles.common.mixer`` (ArduSub's RC mapping and
AP_Motors6DOF) to PWM, and from there through the T200 model into ``vehicles.common.dynamics``.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros" / "src" / "station_keeper"))

from station_keeper import core  # noqa: E402
from vehicles.common import dynamics as D  # noqa: E402
from vehicles.common import mixer as M  # noqa: E402
from vehicles.common.current import Current  # noqa: E402

HEAVY = ROOT / "vehicles" / "bluerov2_heavy" / "vehicle.yaml"


@pytest.fixture(scope="module")
def params():
    return D.load_params(HEAVY)


# ------------------------------------------------------------------------------------------- the model
def test_the_defaults_are_the_heavy():
    v = yaml.safe_load(HEAVY.read_text())
    t, th = v["t200"], core.Thrusters()
    assert (th.t_fwd_max_n, th.t_rev_max_n, th.exponent) == (t["thrust_fwd_max_n"], t["thrust_rev_max_n"],
                                                             t["curve_exponent"])
    assert th.deadband_us == (t["deadband_us"][1] - t["deadband_us"][0]) / 2 == t["pwm_max_us"] - 1500 - 375
    dr = core.Drag()
    assert dr.lin == (-v["damping_linear"]["X_u"], -v["damping_linear"]["Y_v"])
    assert dr.quad == (-v["damping_quadratic"]["X_uu"], -v["damping_quadratic"]["Y_vv"])
    m = v["body"]["mass_kg"]
    for added in ("X_udot", "Y_vdot"):
        assert abs(m - v["added_mass"][added] - 20.0) < 1.0, "the gains' 20 kg is the Heavy's surge/sway mass"


@pytest.mark.parametrize("demand,axis", [("forward", 0), ("lateral", 1)])
@pytest.mark.parametrize("out", [-1.0, -0.5, -0.1, 0.05, 0.2, 0.7, 1.0])
def test_the_force_model_is_ardusubs_chain(params, demand, axis, out):
    """A pure surge or sway demand through AP_Motors6DOF, the PWM, the T200 model and the allocation matrix gives
    the force core.Thrusters predicts, along that axis only (lateral: FRD +y is starboard)."""
    pwm = M.pwm(M.mix(M.VECTORED_6DOF, **{demand: out}))
    thrust = params.t200.thrust_of_command(params.t200.command_of_pwm(pwm))
    tau = params.allocation @ thrust
    want = core.Thrusters().force_of_out(out)
    assert tau[axis] == pytest.approx(want, rel=1e-3, abs=1e-6)
    assert abs(tau[1 - axis]) < 1e-6 and np.allclose(tau[2:], 0.0, atol=1e-6)


def test_out_of_force_inverts_force_of_out():
    th = core.Thrusters()
    for f in (-120.0, -30.0, -th.blend_n, 0.0, th.blend_n, 2.0, 45.0, th.axis_max_n):
        assert th.force_of_out(th.out_of_force(f)) == pytest.approx(f, abs=1e-9)
    assert th.out_of_force(1e6) == 1.0 and th.out_of_force(-1e6) == -1.0
    small = [th.out_of_force(f) for f in np.linspace(-th.blend_n, th.blend_n, 201)]
    assert max(abs(np.diff(small))) < 0.01, "continuous through zero: no +-deadband flip on a noisy zero"
    assert 0.0 <= th.force_of_out(th.out_of_force(0.2)) < 0.2, "below the blend it under-delivers, never over"


def test_the_gains_place_the_poles():
    m, w, z, r = 20.0, 0.6, 0.9, 0.5
    g = core.Gains.from_model(m, w, z, r)
    roots = np.roots([m, g.kd, g.kp, g.ki])
    want = np.roots(np.polymul([1, 2 * z * w, w * w], [1, r * w]))
    assert np.allclose(sorted(roots, key=lambda c: (c.real, c.imag)), sorted(want, key=lambda c: (c.real, c.imag)))


def test_sticks_point_at_the_target():
    """Heading north (ENU yaw 90 deg): a target to the north is ahead (x > 0), one to the east is to starboard (y > 0)."""
    k = core.Keeper(drag_ff=0.0)
    k.hold(0.0, 1.0)
    c = k.update(0.05, 0.0, 0.0, math.pi / 2, 0.0, 0.0)
    assert c.x > 0 and abs(c.y) < 1e-6 and c.z == 500 and c.r == 0
    k.hold(1.0, 0.0)
    c = k.update(0.05, 0.0, 0.0, math.pi / 2, 0.0, 0.0)
    assert c.y > 0 and abs(c.x) < 1e-6


def test_saturation_keeps_the_direction_and_stops_the_integrator():
    k = core.Keeper(js_gain=0.5)
    k.hold(30.0, 30.0)                                    # far away: saturated on both axes
    for _ in range(400):
        c = k.update(0.05, 0.0, 0.0, 0.0, 0.0, 0.0)
    assert c.saturated
    assert abs(c.x) <= 1000 and abs(c.y) <= 1000 and c.x == pytest.approx(-c.y, rel=1e-6), "45 deg kept"
    assert k.gains.ki * math.hypot(*k.integral) <= k.i_max_frac * k.force_limit_n + 1e-9
    assert k.integral == [0.0, 0.0], "never integrated while saturated towards the error"


def test_the_gain_limits_the_force():
    th = core.Thrusters()
    assert core.Keeper(js_gain=0.5).force_limit_n == pytest.approx(th.force_of_out(0.5))
    assert core.Keeper(js_gain=1.0).force_limit_n == pytest.approx(th.axis_max_n)


def test_yaw_of_quaternion():
    for yaw in (-3.0, -1.0, 0.0, 0.4, 2.5):
        q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        assert core.yaw_of_quaternion(*q) == pytest.approx(yaw)
    assert core.body_to_world(math.pi / 2, 1.0, 0.0) == pytest.approx((0.0, 1.0))


# ------------------------------------------------------------------------------------------- closed loop
class AltHold:
    """A stand-in for ArduSub's ALT_HOLD: depth, heading and level attitude on the vertical and yaw channels; the
    pilot's forward and lateral straight to the mixer, as ``ModeAlthold`` does."""

    def __init__(self, depth_m: float, yaw_ned: float):
        self.depth, self.yaw, self.iz = depth_m, yaw_ned, 0.0

    def outputs(self, s: D.State, dt: float, stick_x: float, stick_y: float, gain: float) -> np.ndarray:
        rpy = np.radians(D.frames.rpy_deg_from_quat(s.quat_frd_ned))
        p, q, r = s.rate_frd
        w_down = float((s.rot_frd_ned @ s.velocity_frd)[2])
        ez = float(s.position_ned[2]) - self.depth                 # > 0: too deep
        self.iz = float(np.clip(self.iz + ez * dt, -2.0, 2.0))
        climb = float(np.clip(2.0 * ez + 0.4 * self.iz + 2.0 * w_down, -1.0, 1.0))
        eyaw = (self.yaw - rpy[2] + math.pi) % (2 * math.pi) - math.pi
        yaw = float(np.clip(1.5 * eyaw - 0.8 * r, -1.0, 1.0))
        roll = float(np.clip(-2.0 * rpy[0] - 0.3 * p, -1.0, 1.0))
        pitch = float(np.clip(-2.0 * rpy[1] - 0.3 * q, -1.0, 1.0))
        return M.mix(M.VECTORED_6DOF, roll=roll, pitch=pitch, yaw=yaw, climb=climb,
                     forward=M.stick_to_norm(stick_x, gain), lateral=M.stick_to_norm(stick_y, gain))


def closed_loop(params, current_mps=0.0, current_dir_deg=0.0, heading_enu_deg=90.0, js_gain=1.0,
                base_s=10.0, ramp_s=3.0, hold_s=50.0, seed=1, dt=0.01):
    """Run the loop; returns (t, horizontal error to the held point [m], saturated flags)."""
    rng = np.random.default_rng(seed)
    veh = D.make_vehicle(HEAVY, tank_size=(50.0, 25.0, 5.0), sand_base=0.0, water_level=5.0)
    yaw_ned = math.radians(90.0 - heading_enu_deg)
    s = D.State.rest(params.n_thrusters, position_ned=(12.5, 25.0, 2.0),
                     quat=D.frames.quat_from_rpy_deg((0.0, 0.0, math.degrees(yaw_ned))))
    ap = AltHold(2.0, yaw_ned)
    keeper = core.Keeper(js_gain=js_gain)
    est_period, ctl_period, delay = 0.1, 0.05, 0.15
    history, est, sticks = [], None, (0.0, 0.0)
    t_on = base_s
    n = int(round((base_s + ramp_s + hold_s) / dt))
    out_t, out_e, out_sat = [], [], []
    for i in range(n):
        t = i * dt
        if current_mps and abs(t - t_on) < dt / 2:
            veh.set_current(Current(speed_mps=current_mps, direction_deg=current_dir_deg), ramp_s=ramp_s)
        enu = (float(s.position_ned[1]), float(s.position_ned[0]))
        v_ned = s.rot_frd_ned @ s.velocity_frd
        history.append((t, enu, (float(v_ned[1]), float(v_ned[0])),
                        math.pi / 2 - math.radians(D.frames.rpy_deg_from_quat(s.quat_frd_ned)[2])))
        if i % int(round(est_period / dt)) == 0:                 # a new (late, noisy) estimate
            j = max(0, len(history) - 1 - int(round(delay / dt)))
            _, p, v, yaw = history[j]
            est = (p[0] + rng.normal(0, 0.01), p[1] + rng.normal(0, 0.01), yaw,
                   v[0] + rng.normal(0, 0.01), v[1] + rng.normal(0, 0.01))
        if i % int(round(ctl_period / dt)) == 0:
            if keeper.target is None and t >= 2.0:
                keeper.hold(enu[0], enu[1])
                ref = enu
            if keeper.target is not None:
                c = keeper.update(ctl_period, est[0], est[1], est[2], est[3], est[4])
                sticks = (c.x, c.y)
                out_t.append(t)
                out_e.append(math.hypot(enu[0] - ref[0], enu[1] - ref[1]))
                out_sat.append(c.saturated)
        u = ap.outputs(s, dt, sticks[0], sticks[1], js_gain)
        s = veh.step(s, params.t200.command_of_pwm(M.pwm(u)), dt)
    return np.array(out_t), np.array(out_e), np.array(out_sat)


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def test_still_water(params):
    t, e, _ = closed_loop(params, hold_s=30.0)
    assert rms(e[t > 10.0]) <= 0.05, f"RMS {rms(e[t > 10.0]):.3f} m"


@pytest.mark.parametrize("direction,js_gain", [(0.0, 1.0), (45.0, 1.0), (90.0, 1.0), (180.0, 1.0), (0.0, 0.5)])
def test_a_current_of_0_3_mps(params, direction, js_gain):
    """Heading north; the water at 0.3 m/s towards the given ENU azimuth (0 = from port, 90 = from astern), ramped in
    over 3 s. Steady state is the last 30 s of 50. js_gain 1.0 is the bench's JS_GAIN_DEFAULT, 0.5 ArduSub's."""
    t, e, sat = closed_loop(params, current_mps=0.3, current_dir_deg=direction, js_gain=js_gain)
    steady = t > t[-1] - 30.0
    assert rms(e[steady]) <= 0.10, f"steady RMS {rms(e[steady]):.3f} m, peak {e.max():.2f} m"
    assert e.max() < 0.5, f"peak {e.max():.2f} m"
    assert not sat.any(), "0.3 m/s needs a fraction of the thrust"


def test_a_strong_current_saturates_without_running_away(params):
    """0.6 m/s from port: the sway drag (78 N) is most of what the four horizontals give (130 N), the transient
    saturates; the anti-windup must bring it back without overshooting into a second excursion."""
    t, e, sat = closed_loop(params, current_mps=0.6, current_dir_deg=0.0)
    steady = t > t[-1] - 30.0
    assert sat.any() and not sat[steady].any()
    assert rms(e[steady]) <= 0.10 and e.max() < 2.0, f"steady RMS {rms(e[steady]):.3f} m, peak {e.max():.2f} m"
