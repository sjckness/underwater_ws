"""M12 P8: the ROS station keeper flown against the pool, in still water and in a current, with the pilot seat handed
back and forth while a stand-in for Cockpit keeps sending its sticks.

Needs the pool vehicle (physics + ArduSub SITL + BlueOS + a DVL extension, set up with pool_blueos_setup.py --dvl or
--nucleus and --mavros-endpoint) and the rov-sim extension with MAVROS in control mode and the keeper
(`uw deploy rov-sim --start`, docs/ARCHITECTURE.md §7). Talks MAVLink on SITL's second output (UDP 14560) as GCS
255/190, like Cockpit: arming, modes and the depth target (SET_POSITION_TARGET_GLOBAL_INT, which ALT_HOLD takes from
any system); the truth comes from the simulator's control channel (simctl, 20 Hz); the keeper is driven through its
`mode` parameter (sim/tools/keeperctl.py).

    python3 sim/tools/keeper_smoke.py [--current 0.3 --current-dir 0] [--handover-s 120]

Steps: the keeper takes the seat (neutral), ALT_HOLD, arm, the vehicle to the middle of the pool (simctl reposition,
horizontal only) and down to --depth; hold for 10 s to settle, then --still-s in still water; the current on for 60 s
(the last 30 s are the steady state); still water again for 20 s; the seat back to Cockpit (SYSID_MYGCS 255) with the
vehicle still armed; then --handover-s of alternating hold / off every 30 s, with the stand-in for Cockpit sending
neutral sticks at 25 Hz all along, and the vehicle must stay armed throughout; disarm.
Two errors are reported: the keeper's own (ArduSub's estimate, LOCAL_POSITION_NED, against the point it latched:
what the keeper controls, and what the checks hold to --still-tol / --current-tol) and the truth's (the real
distance from where the vehicle was when hold started, from simctl), whose difference is the estimate's drift: the
DVL's dead reckoning, the same for POSHOLD (docs/pool.md, "Station keeper"). Exit 0 only if every check passed; with
--json the numbers, with --series the time series go to files too.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for p in (str(REPO), str(HERE)):
    if p not in sys.path:
        sys.path.insert(0, p)

from keeperctl import KeeperCtl  # noqa: E402
from pool_smoke import Pilot  # noqa: E402
from vehicles.common.simctl_client import SimCtl  # noqa: E402

#: SET_POSITION_TARGET_GLOBAL_INT type mask: everything ignored but the altitude (ArduSub's depth target in ALT_HOLD)
DEPTH_ONLY = 0xFFF & ~0x4 & ~0x200


class Truth:
    """The simulator's state at ``rate_hz`` in a thread of its own (its own simctl connection)."""

    def __init__(self, addr: str, rate_hz: float = 20.0):
        self.samples: list[tuple[float, float, float, float]] = []      # (wall t, x, y, depth), tank ENU
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.sim = SimCtl(addr).connect()
        self.thread = threading.Thread(target=self._run, args=(rate_hz,), daemon=True)
        self.thread.start()

    def _run(self, rate_hz: float) -> None:
        for s in self.sim.stream(rate_hz=rate_hz, fields=["p_tank", "depth_m"]):
            with self.lock:
                self.samples.append((time.monotonic(), s["p_tank"][0], s["p_tank"][1], s["depth_m"]))
            if self.stop.is_set():
                return

    def now(self):
        with self.lock:
            return self.samples[-1] if self.samples else None

    def since(self, t0: float):
        with self.lock:
            return [s for s in self.samples if s[0] >= t0]

    def close(self) -> None:
        self.stop.set()
        self.thread.join(timeout=2.0)
        self.sim.close()


def stats(samples, ref) -> dict:
    d = [math.hypot(s[1] - ref[1], s[2] - ref[2]) for s in samples]
    if not d:
        return {"n": 0, "rms_m": float("nan"), "max_m": float("nan")}
    return {"n": len(d), "rms_m": math.sqrt(sum(x * x for x in d) / len(d)), "max_m": max(d)}


def set_depth(p: Pilot, depth_m: float) -> None:
    p.m.mav.set_position_target_global_int_send(0, p.m.target_system, p.m.target_component, 6, DEPTH_ONLY,
                                                0, 0, -float(depth_m), 0, 0, 0, 0, 0, 0, 0, 0)


class Seat(int):
    """SYSID_MYGCS as last read; truthy when it is the one waited for."""
    ok = False

    def __bool__(self):
        return self.ok


def wait_seat(p: Pilot, sysid: int, timeout_s: float = 10.0) -> Seat:
    t_end = time.monotonic() + timeout_s
    v = None
    while time.monotonic() < t_end:
        v = p.param("SYSID_MYGCS")
        if v is not None and round(v) == sysid:
            break
        p.pump(0.5)
    seat = Seat(-1 if v is None else round(v))
    seat.ok = v is not None and round(v) == sysid
    return seat


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--url", default="udpin:0.0.0.0:14560", help="pymavlink connection (default %(default)s)")
    ap.add_argument("--simctl", default="127.0.0.1:9020")
    ap.add_argument("--keeper", default="host", help="how to reach the keeper: host | docker:<container>")
    ap.add_argument("--seat-sysid", type=int, default=254, help="the keeper's MAVROS system id")
    ap.add_argument("--depth", type=float, default=2.0)
    ap.add_argument("--center", default="25,12.5", help="where to hold, tank x,y [m] (default: the 50 x 25 pool's middle)")
    ap.add_argument("--still-s", type=float, default=30.0)
    ap.add_argument("--current", type=float, default=0.3)
    ap.add_argument("--current-dir", type=float, default=0.0, help="ENU azimuth the water flows towards [deg]")
    ap.add_argument("--still-tol", type=float, default=0.05, help="RMS in still water [m]")
    ap.add_argument("--current-tol", type=float, default=0.15, help="steady-state RMS in the current [m]")
    ap.add_argument("--handover-s", type=float, default=120.0, help="alternating hold/off with Cockpit (0: skip)")
    ap.add_argument("--json", default="", help="write the numbers here too")
    ap.add_argument("--series", default="", help="CSV of the truth (20 Hz) and ArduSub's estimate (10 Hz)")
    args = ap.parse_args(argv)

    p = Pilot(args.url, rate_hz=25.0)                   # the stand-in for Cockpit: GCS 255/190, sticks at 25 Hz
    ekf: list = []                                      # (wall t, east, north) of LOCAL_POSITION_NED: tank x, y axes
    p.on_message = lambda m: ekf.append((time.monotonic(), m.y, m.x)) if m.get_type() == "LOCAL_POSITION_NED" else None
    k = KeeperCtl(args.keeper)
    out: dict = {"args": vars(args)}
    print("waiting for the vehicle ...", flush=True)
    p.wait_heartbeat()
    p.pump(2.0)
    truth = Truth(args.simctl)
    try:
        with SimCtl(args.simctl) as sim:
            sim.still()
            errs = []
            for _ in range(45):                         # ArduSub's heading on the true one (the EKF trap, docs/pool.md)
                errs.append(math.degrees(math.remainder(float(p.last["ATTITUDE"].yaw)
                                                        - math.radians(90.0 - sim.state()["heading_enu_deg"]), 2 * math.pi)))
                if len(errs) >= 5 and max(abs(e) for e in errs[-5:]) < 3.0:
                    break
                p.pump(1.0)
            if not p.check("ArduSub's heading matches the sim", max(abs(e) for e in errs[-5:]) < 3.0,
                           f"{errs[-1]:+.1f} deg off"):
                return 1
            gain = p.param("JS_GAIN_DEFAULT")               # the keeper must map force to sticks with ArduSub's gain
            if gain is not None:
                k.set("js_gain", round(float(gain), 3))
            out["js_gain"] = gain
            k.set_mode("neutral")
            seat = wait_seat(p, args.seat_sysid)
            p.check("the keeper takes the seat", bool(seat), f"SYSID_MYGCS {int(seat)}")
            p.set_mode("ALT_HOLD")
            p.command(p.ml.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            p.pump(2.0)
            if not p.check("arm in ALT_HOLD with the keeper in neutral", p.armed, "armed" if p.armed else "refused"):
                return 1
            cx, cy = (float(v) for v in args.center.split(","))
            sim.reposition(cx, cy)
            set_depth(p, args.depth)
            t_end = time.monotonic() + 40.0
            while time.monotonic() < t_end and abs(truth.now()[3] - args.depth) > 0.05:
                p.pump(1.0)
                set_depth(p, args.depth)
            p.check("down to depth (msg 86 in ALT_HOLD)", abs(truth.now()[3] - args.depth) < 0.1,
                    f"{truth.now()[3]:.2f} m")
            p.pump(5.0)

            k.set_mode("hold")
            t_hold = time.monotonic()
            ref = truth.now()
            p.pump(2.0)
            eref = next((e for e in ekf if e[0] >= t_hold), ekf[-1] if ekf else None)

            def measure(name: str, t_from: float, tol: float) -> dict:
                """Two errors: the keeper's (ArduSub's estimate against the point it latched: what it controls) and
                the truth's (the real distance, which adds the estimate's own drift)."""
                tr = stats(truth.since(t_from), ref)
                est = stats([(t, e, n, 0.0) for t, e, n in ekf if t >= t_from], (0.0, eref[1], eref[2]) if eref else None) \
                    if eref else {"n": 0, "rms_m": float("nan"), "max_m": float("nan")}
                m = {"truth": tr, "estimate": est}
                out[name] = m
                return m

            p.pump(8.0)
            t0 = time.monotonic()
            p.pump(args.still_s)
            m = measure("still", t0, args.still_tol)
            p.check("hold in still water (the estimate)", m["estimate"]["rms_m"] <= args.still_tol,
                    f"estimate RMS {100 * m['estimate']['rms_m']:.1f} cm; truth RMS {100 * m['truth']['rms_m']:.1f} cm, "
                    f"max {100 * m['truth']['max_m']:.1f} cm over {args.still_s:.0f} s")

            if args.current > 0.0:
                sim.set_current(speed_mps=args.current, direction_deg=args.current_dir, ramp_s=3.0)
                t1 = time.monotonic()
                p.pump(30.0)
                t2 = time.monotonic()
                p.pump(30.0)
                peak, steady = measure("current_all", t1, 0), measure("current_steady", t2, args.current_tol)
                p.check(f"hold in {args.current:.2f} m/s towards {args.current_dir:.0f} deg (the estimate)",
                        steady["estimate"]["rms_m"] <= args.current_tol,
                        f"estimate: peak {100 * peak['estimate']['max_m']:.1f} cm, last 30 s RMS "
                        f"{100 * steady['estimate']['rms_m']:.1f} cm; truth: peak {100 * peak['truth']['max_m']:.1f} cm, "
                        f"last 30 s RMS {100 * steady['truth']['rms_m']:.1f} cm")
                sim.still(ramp_s=3.0)
                p.pump(20.0)
                back = measure("recovery", time.monotonic() - 5.0, 0)
                print(f"    20 s after still water, last 5 s RMS: estimate {100 * back['estimate']['rms_m']:.1f} cm, "
                      f"truth {100 * back['truth']['rms_m']:.1f} cm", flush=True)
            if eref is not None and ekf:
                now_t, now_e = truth.now(), ekf[-1]
                drift = math.hypot((now_t[1] - ref[1]) - (now_e[1] - eref[1]), (now_t[2] - ref[2]) - (now_e[2] - eref[2]))
                out["estimate_drift_m"] = drift
                print(f"    the estimate drifted {100 * drift:.1f} cm from the truth over "
                      f"{time.monotonic() - t_hold:.0f} s of hold", flush=True)

            k.set_mode("off")
            seat = wait_seat(p, 255)
            p.pump(5.0)
            p.check("the seat back to Cockpit, still armed", bool(seat) and p.armed,
                    f"SYSID_MYGCS {int(seat)}, {'armed' if p.armed else 'DISARMED'}")

            if args.handover_s > 0:
                t_end, n, disarmed = time.monotonic() + args.handover_s, 0, False
                while time.monotonic() < t_end and not disarmed:
                    k.set_mode("hold" if n % 2 == 0 else "off")
                    n += 1
                    for _ in range(30):
                        p.pump(1.0)
                        if not p.armed:
                            disarmed = True
                            break
                k.set_mode("off")
                wait_seat(p, 255)
                out["handover"] = {"switches": n, "armed_throughout": not disarmed}
                p.check("handover keeper <-> Cockpit", not disarmed,
                        f"{n} switches in {args.handover_s:.0f} s, {'never disarmed' if not disarmed else 'DISARMED'}")
            set_depth(p, 0.3)
            p.pump(5.0)
            p.set_mode("MANUAL")
            p.command(p.ml.MAV_CMD_COMPONENT_ARM_DISARM, 0)
            p.pump(2.0)
    finally:
        try:
            k.set_mode("off")
        except Exception as exc:                        # noqa: BLE001 - report, never mask the real failure
            print(f"  (could not set the keeper off: {exc})", file=sys.stderr)
        truth.close()
    if args.series:
        with open(args.series, "w") as f:
            f.write("t,source,x,y,depth\n")
            for t, x, y, d in truth.samples:
                f.write(f"{t:.3f},truth,{x:.4f},{y:.4f},{d:.4f}\n")
            for t, e, n in ekf:                        # tank axes, EKF origin
                f.write(f"{t:.3f},ekf,{e:.4f},{n:.4f},\n")
    failed = [n for n, ok, _ in p.results if not ok]
    out["checks"] = [{"name": n, "ok": ok, "detail": d} for n, ok, d in p.results]
    if args.json:
        Path(args.json).write_text(json.dumps(out, indent=1))
    print(f"\n{len(p.results) - len(failed)}/{len(p.results)} checks passed" + (f"; failed: {failed}" if failed else ""))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
