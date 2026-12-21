"""vehicles/blueboat/vehicle.yaml: the file, the two-motor map, floating, and the speed it settles at.

The BlueBoat is a surface catamaran, so these tests read the model the way the boat is actually driven: the
physics sees ArduRover's **output** PWM, and the port output is the one the autopilot mirrors
(``SERVO3_REVERSED 1`` in the official BlueBoat120.params).
"""
from pathlib import Path

import numpy as np
import pytest
import yaml

from vehicles.common import dynamics as D
from vehicles.common import frames
from vehicles.common import schema

FILE = Path(__file__).resolve().parents[2] / "vehicles" / "blueboat" / "vehicle.yaml"


@pytest.fixture(scope="module")
def params():
    return D.load_params(FILE)


@pytest.fixture(scope="module")
def boat(params):
    return D.Vehicle(params, surface_model=True)


def test_the_file_matches_the_schema():
    assert schema.validate(yaml.safe_load(FILE.read_text())) == []


def test_the_mirror_point_is_the_servo_trim_not_the_neutral(params):
    """ArduRover maps the throttle over each side of SERVOn_TRIM (1510), while the M200's neutral is 1500. The
    measured pair at one stick was 1728 us to starboard and 1281 to port: mirroring about the trim brings the
    port one back to 1739, within 5 % of its twin; about the neutral it would be 1719, out by the same amount the
    other way."""
    assert params.t200.pwm_trim_us == 1510.0
    assert params.t200.trim_us == 1510.0
    back = params.pwm_of_outputs(np.array([1728.0, 1281.0]))
    assert back[1] == pytest.approx(1739.0)
    cmd = params.t200.command_of_pwm(back)
    assert cmd[1] == pytest.approx(cmd[0], rel=0.06)
    assert D.T200(1100.0, 1500.0, 1900.0, (1475.0, 1525.0), 16.0, 40.0, 25.0, 1.4, 0.15).trim_us == 1500.0


def test_the_port_motor_is_the_reversed_output(params):
    port = [t for t in params.thrusters if t.name == "stern_port"][0]
    starboard = [t for t in params.thrusters if t.name == "stern_starboard"][0]
    assert (port.channel, port.reversed) == (2, True)          # SERVO3 - 1, SERVO3_REVERSED 1
    assert (starboard.channel, starboard.reversed) == (0, False)
    assert port.axis_frd[0] == pytest.approx(1.0)              # both motors push the hull forward
    assert starboard.axis_frd[0] == pytest.approx(1.0)
    assert list(params.pwm_mirror) == [False, True]


def test_full_ahead_is_pure_surge_at_both_motors_full_forward(boat, params):
    """The whole point of the mirror: ArduRover's full ahead is 1900 on one output and 1100 on the other.

    Read as a negative command it would pick the M200's reverse maximum (MOT_THST_ASYM 1.6) for a motor that is
    spinning forward: 65.3 N of surge instead of 80.4 N, and 4.45 N m of yaw the real boat does not have.
    """
    thrust = boat.thrust_of_pwm(np.array([1900.0, 1100.0]))
    assert thrust == pytest.approx([params.t200.thrust_fwd_max_n] * 2)
    X, Y, Z, K, M, N = boat.wrench(thrust)
    assert X == pytest.approx(2 * params.t200.thrust_fwd_max_n)
    assert (Y, Z, K, N) == pytest.approx((0.0, 0.0, 0.0, 0.0))
    assert M > 0.0                       # the motors sit below the CG, so surge pitches the bow up a little


def test_full_astern_is_surge_astern_on_both_motors(boat, params):
    """Both near the reverse maximum, not exactly at it: the mirror point is the trim (1510), so the port output
    the autopilot can still reach (1900, 390 us from the trim) comes back as 1120, 20 us above pwm_min."""
    thrust = boat.thrust_of_pwm(np.array([1100.0, 1900.0]))
    assert thrust[0] == pytest.approx(-params.t200.thrust_rev_max_n)
    assert thrust[1] == pytest.approx(-params.t200.thrust_rev_max_n, rel=0.08)   # 23.2 N against 25.1
    X, Y, Z, K, M, N = boat.wrench(thrust)
    assert X < -2 * 0.92 * params.t200.thrust_rev_max_n
    assert (Y, Z, K) == pytest.approx((0.0, 0.0, 0.0))
    assert abs(N) < 0.7                      # the 7 % between the two sides, on a 0.295 m arm


def test_the_same_pwm_on_both_outputs_turns_the_boat(boat):
    """Equal outputs mean opposite motors: differential thrust, hence a yaw moment and no sideways force."""
    X, Y, Z, K, M, N = boat.wrench(boat.thrust_of_pwm(np.array([1900.0, 1900.0])))
    assert N < -10.0                     # starboard ahead, port astern: bow to port
    assert (Y, Z, K) == pytest.approx((0.0, 0.0, 0.0))
    assert boat.wrench(boat.thrust_of_pwm(np.array([1100.0, 1100.0])))[5] > 10.0      # and the other way


def test_neutral_and_no_pulse_are_both_standstill(boat):
    """A mirrored 0 would be 3000 us, i.e. full ahead on the port motor while the SITL is still booting."""
    assert boat.thrust_of_pwm(np.array([1500.0, 1500.0])) == pytest.approx([0.0, 0.0])
    assert boat.thrust_of_pwm(np.array([0.0, 0.0])) == pytest.approx([0.0, 0.0])
    assert boat.thrust_of_pwm(np.array([1500.0, 0.0])) == pytest.approx([0.0, 0.0])


def test_the_mirror_leaves_a_vehicle_without_it_untouched():
    """Every other vehicle.yaml has no `reversed`, so the PWM path is the one it was (and skips the test)."""
    rov = D.load_params()
    assert rov.pwm_mirror is None
    pwm = np.array([1600.0, 1400.0, 1500.0, 0.0, 1900.0, 1100.0, 1700.0, 1300.0])[:rov.n_thrusters]
    assert rov.pwm_of_outputs(pwm) is pwm


def test_the_boat_floats_at_the_draft_it_was_given(boat, params):
    """Zero thrust: it stays upright and at the surface, at the depth where buoyancy balances the weight."""
    state = D.State.rest(2, (0.0, 0.0, 0.1))
    for _ in range(int(20.0 * params.rate_hz)):
        state = boat.step(state, np.zeros(2), params.dt)
    # The surface model measures the submerged fraction from the body origin, which sits at mid hull height,
    # so equilibrium is where that fraction is weight / buoyancy: 0.6 of a 0.40 m hull, i.e. 0.04 m down.
    fraction = params.weight_n / params.buoyancy_n
    assert float(state.position_ned[2]) == pytest.approx((fraction - 0.5) * params.hull_height_m, abs=0.005)
    assert boat.submerged(state.position_ned[2]) == pytest.approx(fraction, abs=0.01)
    assert np.allclose(frames.rpy_deg_from_quat(state.quat_frd_ned), 0.0, atol=1e-6)
    assert np.allclose(state.nu, 0.0, atol=1e-3)


def test_the_speed_it_settles_at_is_the_catalogue_one(boat, params):
    """3.2 m/s from X_uu = 7.77 N s^2/m^2 [ASTRA] and 2 x 40.2 N, against Blue Robotics' 3 m/s (1.5 m/s cruise)."""
    state = D.State.rest(2, (0.0, 0.0, 0.04))
    cmd = params.t200.command_of_pwm(params.pwm_of_outputs(np.array([1900.0, 1100.0])))
    for _ in range(int(60.0 * params.rate_hz)):
        state = boat.step(state, cmd, params.dt)
    assert float(state.nu[0]) == pytest.approx(3.2, abs=0.2)
    assert abs(float(state.nu[1])) < 0.01
    assert abs(float(frames.rpy_deg_from_quat(state.quat_frd_ned)[2])) < 1e-6


# ------------------------------------------------------------------- the SITL parameters and the pool preset

WS = Path(__file__).resolve().parents[2]
PARM = WS / "deploy" / "hil" / "pi" / "blueboat.parm"
OFFICIAL = WS / "robot" / "blueboat" / "ardurover" / "params" / "BlueBoat120.params"


def _parm(path):
    out = {}
    for line in path.read_text().splitlines():
        line = line.split("#")[0].strip()
        if line:
            name, value = line.split()[:2]
            out[name] = float(value)
    return out


def test_every_bb_parm_value_is_the_official_one():
    """The frame, the servos and the speeds must be Blue Robotics' own, or a boat flown here is another boat."""
    ours, official = _parm(PARM), _parm(OFFICIAL)
    marked = [l.split()[0] for l in PARM.read_text().splitlines()
              if "[BB-PARM]" in l and not l.lstrip().startswith("#")]
    assert len(marked) >= 15
    assert {k: ours[k] for k in marked} == {k: official[k] for k in marked}


def test_the_parm_sets_the_rate_the_physics_runs_at(params):
    """ArduPilot's SITL default is SIM_RATE_HZ 1200, so leaving it out would decouple SITL from the physics."""
    assert _parm(PARM)["SIM_RATE_HZ"] == pytest.approx(params.rate_hz)


def test_the_antenna_offsets_are_zero_because_the_physics_reports_the_cg(params):
    ours = _parm(PARM)
    assert [ours["GPS1_POS_X"], ours["GPS1_POS_Y"], ours["GPS1_POS_Z"]] == [0.0, 0.0, 0.0]


def test_the_pool_preset_puts_the_boat_on_the_water_and_on_the_earth():
    from uw import config
    from vehicles.common.physics_proc import geo_from_config
    cfg = config.load(config.POOL_CONFIG, presets=["blueboat"])
    assert cfg["vehicle"]["params"] == "vehicles/blueboat/vehicle.yaml"
    assert cfg["physics"]["surface_model"] is True
    lat, lon, alt = geo_from_config(cfg)
    assert (round(lat, 3), round(lon, 3)) == (45.070, 7.687)     # Torino, as the pool's HOME_LOC already is
    # The start is the draft the boat settles at, so it does not bob at the first frame.
    boat = D.Vehicle(D.load_params(FILE), surface_model=True)
    depth = cfg["pool"]["water_level"] - cfg["vehicle"]["start"][2]
    fraction = boat.params.weight_n / boat.params.buoyancy_n
    assert boat.submerged(depth) == pytest.approx(fraction, abs=0.01)
    assert geo_from_config(config.load(config.POOL_CONFIG)) is None   # the pool itself is still unplaced
