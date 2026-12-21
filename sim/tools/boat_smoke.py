"""BlueBoat smoke test: drive the simulated boat through ArduRover the way a pilot would, and check that it goes
where the sticks say.

The ROV's twin (sim/tools/pool_smoke.py), whose ``Pilot`` it reuses: same MANUAL_CONTROL at 20 Hz as GCS 255, same
truth from SITL's own SIM_STATE, which is the state our physics replied with. What differs is the vehicle:

- the modes are ArduRover's (MANUAL 0, HOLD 4, AUTO 10, GUIDED 15), not ArduSub's;
- **the throttle's neutral is 0, not 500** (Rover/GCS_MAVLink_Rover.cpp: ``z`` is throttle, ``y`` is steering,
  both scaled 1000..2000, while ArduSub reads ``z`` as 0..1000 with 500 at rest);
- there is no depth and no lights: the boat floats, and the checks are heading, speed, turning and holding;
- ArduRover needs a position, so the physics must run with a ``vehicle.geo``
  (``--preset blueboat``): without it SITL stays at BlueOS's fixed home in Brazil.

Needs ArduRover SITL and the physics with the boat:

    python3 -m vehicles.common.physics_proc --preset blueboat            # the physics
    python -m uw hil local up --vehicle boat                            # SITL on this host
    python3 sim/tools/boat_smoke.py                                     # this

Checks, in order: the heading ArduRover estimates matches the simulated one; the parameters are the boat's; a 3-D
fix and an armable EKF; arm in MANUAL; throttle forward and back; steering turns the right way and turns on the
spot; the boat stays upright at the surface; HOLD stops it and keeps it; GUIDED drives it to a point ahead and
stops there; disarm. Exit code 0 only if every check passed.
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from sim.tools.pool_smoke import Pilot, displacement, horizontal  # noqa: E402

#: ArduRover's flight modes (Rover/mode.h). HOLD is the boat's "stop", GUIDED takes a target from the GCS.
MODES = {"MANUAL": 0, "ACRO": 1, "STEERING": 3, "HOLD": 4, "LOITER": 5, "AUTO": 10, "RTL": 11, "GUIDED": 15}
#: on top of pool_smoke's MSG: where the boat thinks it is, and what its GPS says
EXTRA_MSG = {"GPS_RAW_INT": 24, "GLOBAL_POSITION_INT": 33}
EKF_PRED_POS_HORIZ_ABS = 1 << 8         # EKF_STATUS_FLAGS: enough for ArduRover to arm


def heading_change_deg(a, b) -> float:
    """The shortest way from heading a to heading b [deg]. Only meaningful for turns under 180 degrees."""
    return math.degrees(math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3])))


def drive(p: Pilot, seconds: float, step: float = 0.5, **sticks):
    """Hold the sticks for ``seconds`` and return (start, end, total heading change [deg]).

    The heading is integrated in short slices: a skid-steering boat turns at up to 85 deg/s, so comparing the
    first and the last heading alone cannot tell +267 deg from -93 (which is how a correct turn to starboard
    first read as a turn to port, 2026-12-21).
    """
    a = last = p.truth()
    turned = 0.0
    for _ in range(max(1, int(round(seconds / step)))):
        p.pump(step, **sticks)
        now = p.truth()
        turned += heading_change_deg(last, now)
        last = now
    return a, last, turned


def wait_for_position(p: Pilot, timeout: float = 60.0) -> tuple[bool, str]:
    """A 3-D fix and an EKF that believes it: ArduRover refuses to arm without one."""
    t_end = time.monotonic() + timeout
    detail = "no GPS_RAW_INT"
    while time.monotonic() < t_end:
        quiet(p, 1.0)
        gps, ekf = p.last.get("GPS_RAW_INT"), p.last.get("EKF_STATUS_REPORT")
        if gps is not None:
            detail = (f"fix {gps.fix_type}, {gps.satellites_visible} sats, "
                      f"hdop {gps.eph / 100.0:.2f}" if gps.eph not in (0, 65535) else f"fix {gps.fix_type}")
            if gps.fix_type >= 3 and ekf is not None and ekf.flags & EKF_PRED_POS_HORIZ_ABS:
                return True, detail + ", EKF ready"
    return False, detail


def guided_to(p: Pilot, north_m: float, timeout: float = 60.0) -> tuple[float, float, float]:
    """Send the boat ``north_m`` metres ahead of where it is, in GUIDED. Returns (asked, reached, remaining)."""
    g = p.last["GLOBAL_POSITION_INT"]
    lat0, lon0 = g.lat * 1e-7, g.lon * 1e-7
    a = p.truth()
    fwd_n, fwd_e = math.cos(a[3]), math.sin(a[3])            # a point straight ahead of the bow
    lat = lat0 + math.degrees(north_m * fwd_n / 6378137.0)
    lon = lon0 + math.degrees(north_m * fwd_e / (6378137.0 * math.cos(math.radians(lat0))))
    p.set_mode("GUIDED")
    p.m.mav.set_position_target_global_int_send(
        0, p.m.target_system, p.m.target_component, p.ml.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        0b0000111111111000, int(lat * 1e7), int(lon * 1e7), 0.0,
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    target_ne = (math.radians(lat) * 6378137.0, math.radians(lon) * 6378137.0 * math.cos(math.radians(lat)))
    t_end = time.monotonic() + timeout
    best = horizontal(p.truth(), (*target_ne, 0.0, 0.0))
    while time.monotonic() < t_end:
        p.pump(1.0)
        best = min(best, horizontal(p.truth(), (*target_ne, 0.0, 0.0)))
        if best < 1.5:                                       # WP_RADIUS is 1 m on the real boat
            break
    return north_m, horizontal(a, p.truth()), best


def quiet(p: Pilot, seconds: float) -> None:
    """Keep reading, sending only a GCS heartbeat: no MANUAL_CONTROL at all.

    ArduRover turns a MANUAL_CONTROL into an RC override, and its arming check then reads the throttle channel as
    not neutral and refuses ("Arm: Throttle (RC3) is not neutral", measured 2026-12-21). So while asking to arm,
    the sticks must be silent, not centred.
    """
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        p.m.mav.heartbeat_send(p.ml.MAV_TYPE_GCS, p.ml.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        t_next = min(time.monotonic() + 1.0, t_end)
        while time.monotonic() < t_next:
            msg = p.m.recv_match(blocking=True, timeout=max(0.0, t_next - time.monotonic()))
            if msg is not None and (msg.get_srcSystem(), msg.get_srcComponent()) == (p.m.target_system,
                                                                                     p.m.target_component):
                p.last[msg.get_type()] = msg


def arm(p: Pilot, timeout: float = 40.0) -> tuple[bool, str]:
    """Ask to arm until it takes, up to ``timeout``, and report the autopilot's own last word."""
    t_end = time.monotonic() + timeout
    p.last.pop("STATUSTEXT", None)
    while True:
        p.command(p.ml.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        quiet(p, 3.0)
        said = p.last.get("STATUSTEXT")
        text = f" ({said.text.strip()})" if said is not None else ""
        if p.armed:
            return True, text
        if time.monotonic() > t_end:
            return False, text or " (no STATUSTEXT: check SITL's log)"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--url", default="udpin:0.0.0.0:14560", help="pymavlink connection (default: %(default)s)")
    ap.add_argument("--throttle", type=int, default=600, help="MANUAL throttle for the drive checks (0..1000)")
    ap.add_argument("--hold-tol", type=float, default=1.5,
                    help="HOLD: the most the boat may wander from its place [m] (default %(default)s)")
    ap.add_argument("--guided", type=float, default=10.0, metavar="M",
                    help="GUIDED: how far ahead the target is [m]; 0 skips the check (default %(default)s)")
    ap.add_argument("--simctl", default="127.0.0.1:9020", help="the simulator's control channel (default %(default)s)")
    args = ap.parse_args(argv)

    p = Pilot(args.url, modes=MODES)
    print("waiting for the vehicle ...", flush=True)
    p.wait_heartbeat()
    for name, mid in EXTRA_MSG.items():
        p.command(p.ml.MAV_CMD_SET_MESSAGE_INTERVAL, mid, 1e6 / 10.0)
    p.pump(2.0)
    hb = p.last["HEARTBEAT"]
    print(f"vehicle {p.m.target_system}/{p.m.target_component}, type {hb.type}; driving", flush=True)
    p.check("the autopilot is a ground vehicle", hb.type in (p.ml.MAV_TYPE_GROUND_ROVER, p.ml.MAV_TYPE_SURFACE_BOAT),
            f"MAV_TYPE {hb.type} (10 rover, 11 boat)" if hb.type in (10, 11) else
            f"MAV_TYPE {hb.type}: this is not ArduRover, check which firmware the SITL board runs")

    # The physics restarted without SITL puts the boat back at its start: ArduRover's EKF needs a while to follow
    # the jump in heading, and anything driven before it has would be driven on a wrong one.
    t_end = time.monotonic() + 45.0
    errs: list = []
    while time.monotonic() < t_end:
        errs.append(math.degrees(math.remainder(float(p.last["ATTITUDE"].yaw) - p.truth()[3], 2 * math.pi)))
        if len(errs) >= 5 and max(abs(e) for e in errs[-5:]) < 3.0:
            break
        p.pump(1.0)
    ok = len(errs) >= 5 and max(abs(e) for e in errs[-5:]) < 3.0
    p.check("ArduRover's heading matches the sim", ok, f"{errs[-1]:+.1f} deg off" + (
        " (within 3 deg for 5 s)" if ok else ": restart SITL together with the physics"))

    # the parameters our physics assumes (tests/boat/test_blueboat.py): the frame, the two motors and the rate
    expect = {"FRAME_CLASS": 2, "SERVO1_FUNCTION": 74, "SERVO3_FUNCTION": 73, "SERVO3_REVERSED": 1,
              "SIM_RATE_HZ": 400}
    got = {k: p.param(k) for k in expect}
    bad = {k: v for k, v in got.items() if v is None or round(v) != expect[k]}
    p.check("parameters", not bad,
            "as deploy/hil/pi/blueboat.parm sets them" if not bad else f"unexpected {bad}")

    ready, detail = wait_for_position(p)
    if not p.check("a position to arm on", ready, detail + ("" if ready else
                   ": is the physics running with --preset blueboat (vehicle.geo)?")):
        return 1

    p.set_mode("MANUAL")
    armed, why = arm(p)
    if not p.check("arm in MANUAL", armed, f"armed{why}" if armed else f"refused{why}"):
        return 1

    alt0 = p.truth()[2]          # where it floats before anything is driven, for the surface check below

    # Throttle: z, neutral 0. Both motors ahead means pure surge (vehicle.yaml `reversed`), so a boat that
    # wanders sideways or turns here has its motor map wrong.
    a, b, turned = drive(p, 6.0, z=args.throttle)
    fwd, stb = displacement(a, b, a[3])
    # Not straight, and the real boat is not either: ArduRover maps the throttle over each side of the servo trim,
    # and the port output is reversed, so the two sides differ by about 5 % (measured 2026-12-21: 1728 us to
    # starboard against 1739 to port at this stick, i.e. 9.3 m ahead with 29 deg of turn, a radius near 18 m).
    # Nothing holds the heading in MANUAL, so this only checks that it is a gentle curve and not a pirouette.
    p.check("throttle ahead", fwd > 2.0 and abs(stb) < 0.4 * fwd and abs(turned) < 40.0,
            f"{fwd:+.2f} m ahead, {stb:+.2f} m to starboard, heading {turned:+.1f} deg")
    p.pump(3.0, z=0)

    a, b, _ = drive(p, 5.0, z=-args.throttle)
    fwd, stb = displacement(a, b, a[3])
    p.check("throttle astern", fwd < -0.8 and abs(stb) < 0.5 * abs(fwd),
            f"{fwd:+.2f} m ahead, {stb:+.2f} m to starboard (the M200 gives 1.6x less astern)")
    p.pump(3.0, z=0)

    # Steering: y, neutral 0, positive = to starboard. With no throttle a skid-steering boat turns on the spot.
    a, b, turned = drive(p, 5.0, y=600)
    moved = horizontal(a, b)
    p.check("steering right turns on the spot", turned > 20.0 and moved < 4.0,
            f"{turned:+.0f} deg turned, {moved:.2f} m moved")
    p.pump(2.0)

    a, b, turned = drive(p, 5.0, y=-600)
    p.check("steering left turns the other way", turned < -20.0, f"{turned:+.0f} deg turned")
    p.pump(2.0)

    att = p.last["ATTITUDE"]
    # SIM_STATE's altitude is above mean sea level (vehicle.geo), so what is checked is the change from where the
    # boat floated before it was driven, not an absolute depth.
    sank = p.truth()[2] - alt0
    p.check("it stays upright at the surface",
            abs(math.degrees(att.roll)) < 10.0 and abs(math.degrees(att.pitch)) < 10.0 and abs(sank) < 0.3,
            f"roll {math.degrees(att.roll):+.1f}, pitch {math.degrees(att.pitch):+.1f} deg, "
            f"{sank:+.3f} m deeper than before it moved")

    # HOLD is the boat's brake: motors to neutral and stay there.
    p.pump(4.0, z=args.throttle)
    p.set_mode("HOLD")
    # A boat has no brake: HOLD cuts the motors and the hull coasts. From 2.7 m/s the quadratic damping alone
    # (X_uu 7.77 over 26.4 kg) takes ~20 s to bring it under 0.2 m/s, so that is how long it is given.
    p.pump(20.0)
    a = p.truth()
    track = []
    for _ in range(10):
        p.pump(1.0)
        track.append(p.truth())
    drift = max(horizontal(a, b) for b in track)
    p.check("HOLD stops it and keeps it", drift < args.hold_tol,
            f"{100 * drift:.0f} cm at most from where it was, over 10 s after 20 s of coasting (HOLD only cuts "
            "the motors: it is not a position hold)")

    if args.guided > 0.0:
        asked, travelled, remaining = guided_to(p, args.guided)
        p.check("GUIDED drives to a point ahead", remaining < 1.5,
                f"{asked:.0f} m asked, {travelled:.1f} m travelled, stopped {remaining:.2f} m from the target")
        p.pump(3.0)

    p.set_mode("MANUAL")
    p.command(p.ml.MAV_CMD_COMPONENT_ARM_DISARM, 0)
    p.pump(2.0)
    p.check("disarm", not p.armed, "disarmed" if not p.armed else "still armed")

    failed = [n for n, ok, _ in p.results if not ok]
    print(f"\n{len(p.results) - len(failed)}/{len(p.results)} checks passed"
          + (f"; failed: {failed}" if failed else ""))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
