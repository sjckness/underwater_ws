"""M12 P9: the 2 x 2 station-keeping bench. Controllers (ArduSub's POSHOLD, the ROS station keeper) x DVLs (Water Linked
A50, Nortek Nucleus1000) x current speed x current direction, on the pool vehicle, from the sim host.

    python3 sim/tools/bench.py plan    --grid smoke                       # the trials, nothing run
    python3 sim/tools/bench.py session --grid smoke                       # ~15 min, then output/bench/<UTC>_<git>/
    python3 sim/tools/bench.py session --grid station_keeping [--resume output/bench/<dir>]
    python3 sim/tools/bench.py report  output/bench/<dir>                 # tables, plots, report.md again

What it drives (all of it already up: the pool stack with BlueOS local, docs/pool.md scenario C; the rov-sim extension
with MAVROS in control mode and the keeper, `uw deploy rov-sim --start`):
- **per DVL, a block**: the physics restarted headless with that DVL (`python -m uw py -m vehicles.common.physics_proc
  --preset <dvl>`, no Isaac), SITL recreated with a wiped eeprom and the bench's parameters (`pool.parm`
  [+ `nucleus.parm`] + `bench.parm`: JS_GAIN_DEFAULT 1.0), only that DVL's BlueOS extension running, BlueOS set up
  (sim/tools/pool_blueos_setup.py --dvl | --nucleus, --mavros-endpoint), then the checks before the first trial:
  ArduSub's heading on the true one within 3 deg for 5 s, the DVL locked, the keeper alive and in the seat.
- **per trial**: still water, ALT_HOLD, the keeper in neutral, the vehicle moved to the middle (simctl, horizontal
  only) at the bench depth, |v| < 2 cm/s; then engage (POSHOLD with the keeper in neutral, or the keeper in hold:
  the same source of sticks either way); ``base_s`` still, the current ramped in over ``ramp_s`` and held ``hold_s``,
  ramped out, ``recovery_s`` still. Abort if the vehicle is more than ``abort.error_m`` from its point, if the
  physics' soft bound pushes, or if the mode or the arming changes.
- **recorded**: the truth from simctl at 50 Hz (position, heading, depth, thrusts, commands), ArduSub's estimate
  (LOCAL_POSITION_NED on SITL's second output, 10 Hz) and the DVL's lock counters; metrics in sim/tools/bench_metrics.py.

Output (output/bench/<UTC>_<git>/): ``session.json``, ``trials.csv`` (one row per trial, appended as they finish, so
``--resume`` skips what is there), ``series/<trial>.csv.gz``, ``plots/``, ``report.md``.

The current's direction is relative to the vehicle's heading at the start of the trial (ALT_HOLD keeps it): 0 = from
astern (it pushes the vehicle ahead), 90 = from port (to starboard), 180 = head-on. ENU azimuth of the water =
heading - direction; both go into trials.csv.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import gzip
import json
import math
import os
import subprocess
import sys
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
for p in (str(REPO), str(HERE)):
    if p not in sys.path:
        sys.path.insert(0, p)

import yaml  # noqa: E402

import bench_metrics as BM  # noqa: E402

GRIDS = REPO / "sim" / "config" / "bench"
COMPOSE = REPO / "deploy" / "docker" / "pool" / "compose.yaml"
CONTROLLERS = ("poshold", "keeper")
DVLS = ("a50", "nucleus")
#: SITL parameter files per DVL block (paths inside the SITL container: deploy/docker/ardusub_sitl/params is /params)
SITL_PARAMS = {"a50": "/opt/ardupilot/default_params/sub-6dof.parm,/params/pool.parm,/params/bench.parm",
               "nucleus": "/opt/ardupilot/default_params/sub-6dof.parm,/params/pool.parm,/params/nucleus.parm,"
                          "/params/bench.parm"}
#: the physics preset and the BlueOS extension (compose service, its page) of each DVL
DVL_SETUP = {"a50": {"preset": [], "service": "dvl", "profiles": ["blueos-local"], "setup": ["--dvl", "http://172.31.250.3"]},
             "nucleus": {"preset": ["--preset", "nucleus"], "service": "nucleus", "profiles": ["blueos-local", "nucleus"],
                         "setup": ["--nucleus", "http://172.31.250.7"]}}
SERIES_FIELDS = ["p_tank", "depth_m", "heading_enu_deg", "v_ground_enu", "v_water_enu", "thrust_n", "cmd",
                 "bound_activations"]
TRIAL_COLUMNS = ["id", "dvl", "controller", "speed_mps", "direction_deg", "repeat", "status", "reason", "started_utc",
                 "heading_enu_deg", "water_azimuth_deg", "duration_s", "err_steady_rms", "err_steady_p95", "err_steady_max", "err_transient_max", "err_base_rms",
                 "err_recovery_rms", "steady_offset_along_m", "steady_offset_across_m", "settling_s",
                 "recovery_settling_s", "heading_rms_deg", "depth_rms_m", "effort_ns", "power_index",
                 "saturation_frac", "saturation_frac_steady", "estimate_drift_end_m", "estimate_drift_max_m",
                 "dvl_lock_frac"]


# ----------------------------------------------------------------------------------------------- the plan
@dataclass(frozen=True)
class Trial:
    dvl: str
    controller: str
    speed_mps: float
    direction_deg: float
    repeat: int

    @property
    def id(self) -> str:
        return f"{self.dvl}_{self.controller}_v{self.speed_mps:.2f}_d{self.direction_deg:03.0f}_r{self.repeat}"


def load_grid(name_or_path: str) -> dict:
    p = Path(name_or_path)
    if not p.suffix:
        p = GRIDS / f"{name_or_path}.yaml"
    g = yaml.safe_load(p.read_text())
    for k in ("controllers", "dvls", "speeds_mps", "directions_deg", "repeats", "timing"):
        if k not in g:
            raise SystemExit(f"{p}: no {k!r}")
    bad = set(g["controllers"]) - set(CONTROLLERS) or set(g["dvls"]) - set(DVLS)
    if bad:
        raise SystemExit(f"{p}: unknown {sorted(bad)}")
    g["name"] = p.stem
    return g


def expand(grid: dict) -> list[Trial]:
    """DVL blocks in the grid's order; inside a block, each (speed, direction, repeat) runs every controller back to
    back, so a slow drift of anything over the session hits both controllers alike. Still water runs once per
    (controller, repeat), whatever the directions."""
    out = []
    for dvl in grid["dvls"]:
        for rep in range(1, int(grid["repeats"]) + 1):
            for v in grid["speeds_mps"]:
                dirs = [0.0] if float(v) == 0.0 else [float(d) for d in grid["directions_deg"]]
                for d in dirs:
                    for c in grid["controllers"]:
                        out.append(Trial(dvl, c, float(v), d, rep))
    return out


def done_ids(out_dir: Path) -> set:
    """Trials already in trials.csv with a result (ok or aborted): --resume skips them; errors are run again."""
    f = out_dir / "trials.csv"
    if not f.is_file():
        return set()
    with f.open() as fh:
        return {r["id"] for r in csv.DictReader(fh) if r.get("status") in ("ok", "aborted")}


def append_row(out_dir: Path, row: dict) -> None:
    f = out_dir / "trials.csv"
    new = not f.is_file()
    with f.open("a", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=TRIAL_COLUMNS, extrasaction="ignore")
        if new:
            w.writeheader()
        w.writerow({k: ("" if row.get(k) is None else row.get(k)) for k in TRIAL_COLUMNS})


def water_azimuth(heading_enu_deg: float, direction_deg: float) -> float:
    """ENU azimuth the water flows towards, for a direction relative to the heading (0 from astern, 90 from port)."""
    return (heading_enu_deg - direction_deg) % 360.0


def session_dir(root: Path) -> Path:
    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    try:
        sha = subprocess.run(["git", "-C", str(REPO), "rev-parse", "--short", "HEAD"], capture_output=True,
                             text=True, timeout=10).stdout.strip() or "nogit"
        dirty = subprocess.run(["git", "-C", str(REPO), "status", "--porcelain"], capture_output=True, text=True,
                               timeout=10).stdout.strip()
    except (OSError, subprocess.TimeoutExpired):
        sha, dirty = "nogit", ""
    return root / f"{stamp}_{sha}{'+' if dirty else ''}"


# ----------------------------------------------------------------------------------------------- the stack
class Stack:
    """Physics, SITL, BlueOS's DVL extension: one DVL block. Shell commands, logged."""

    def __init__(self, out_dir: Path, args):
        self.out, self.args = out_dir, args
        self.physics: subprocess.Popen | None = None
        self.log = (out_dir / "stack.log").open("a")

    def sh(self, cmd: list[str], env=None, timeout=600, check=True) -> str:
        self.log.write(f"$ {' '.join(cmd)}\n")
        self.log.flush()
        r = subprocess.run(cmd, env={**os.environ, **(env or {})}, capture_output=True, text=True, timeout=timeout)
        self.log.write(r.stdout + r.stderr)
        self.log.flush()
        if check and r.returncode != 0:
            raise RuntimeError(f"{' '.join(cmd)}: exit {r.returncode}: {(r.stdout + r.stderr).strip()[-400:]}")
        return r.stdout

    def compose(self, *args, env=None, profiles=("blueos-local",)):
        cmd = ["docker", "compose", "-f", str(COMPOSE)]
        for p in profiles:
            cmd += ["--profile", p]
        return self.sh(cmd + list(args), env={"BLUEOS_HOST": "172.31.250.2", **(env or {})})

    def stop_physics(self) -> None:
        if self.physics is not None and self.physics.poll() is None:
            self.physics.send_signal(2)
            try:
                self.physics.wait(timeout=30)
            except subprocess.TimeoutExpired:
                self.physics.kill()
        self.physics = None

    def start_physics(self, dvl: str) -> None:
        from vehicles.common.simctl_client import SimCtl
        self.stop_physics()
        try:
            with SimCtl(self.args.simctl, timeout_s=2.0) as s:
                s.hello()
            raise SystemExit(f"a physics process already answers on {self.args.simctl}: stop it (uw pool, or a "
                             "standalone physics_proc) before a bench session, or use --keep-physics")
        except OSError:
            pass
        cmd = [sys.executable, "-m", "uw", "py", "-m", "vehicles.common.physics_proc", *DVL_SETUP[dvl]["preset"]]
        logf = (self.out / f"physics_{dvl}.log").open("a")
        self.log.write(f"$ {' '.join(cmd)} &\n")
        self.physics = subprocess.Popen(cmd, cwd=REPO, stdout=logf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        t_end = time.monotonic() + 120.0
        while True:
            try:
                with SimCtl(self.args.simctl, timeout_s=2.0) as s:
                    hello = s.hello()
                dev = [d["kind"] for d in hello.get("devices", [])]
                if (dvl == "a50" and "a50" in dev) or (dvl == "nucleus" and "nucleus" in dev):
                    return
                raise SystemExit(f"the physics runs without the {dvl} (devices {dev})")
            except OSError:
                if self.physics.poll() is not None or time.monotonic() > t_end:
                    raise SystemExit(f"the physics did not come up: see {self.out}/physics_{dvl}.log")
                time.sleep(2.0)

    def block(self, dvl: str) -> None:
        """Everything that changes with the DVL, in the order the EKF trap needs: physics first, then SITL."""
        other = [d for d in DVLS if d != dvl]
        for o in other:
            self.compose("stop", DVL_SETUP[o]["service"], profiles=DVL_SETUP[o]["profiles"])
        if not self.args.keep_physics:
            self.start_physics(dvl)
        self.compose("up", "-d", "--force-recreate", "sitl", env={"SITL_PARAM_FILES": SITL_PARAMS[dvl], "SITL_WIPE": "1"})
        self.compose("up", "-d", "--force-recreate", DVL_SETUP[dvl]["service"], profiles=DVL_SETUP[dvl]["profiles"])
        setup = [sys.executable, str(HERE / "pool_blueos_setup.py"), "--blueos", self.args.blueos,
                 "--rtsp", self.args.rtsp, "--mavros-endpoint", self.args.mavros_endpoint, *DVL_SETUP[dvl]["setup"],
                 "--wait", "240"]
        print(self.sh(setup, timeout=400).rstrip(), flush=True)

    def close(self) -> None:
        if not self.args.keep_physics:
            self.stop_physics()
        self.log.close()


# ----------------------------------------------------------------------------------------------- recording
class Recorder:
    """The truth from simctl at ``rate_hz`` on a connection of its own, in a thread."""

    def __init__(self, addr: str, rate_hz: float = 50.0):
        from vehicles.common.simctl_client import SimCtl
        self.rows: list = []
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.sim = SimCtl(addr).connect()
        self.th = threading.Thread(target=self._run, args=(rate_hz,), daemon=True)
        self.th.start()

    def _run(self, rate_hz):
        try:
            for s in self.sim.stream(rate_hz=rate_hz, fields=SERIES_FIELDS):
                with self.lock:
                    self.rows.append((time.monotonic(), s))
                if self.stop.is_set():
                    return
        except (OSError, ValueError, RuntimeError):     # SimCtlError: the physics went away (end of a block)
            return

    def latest(self):
        with self.lock:
            return self.rows[-1][1] if self.rows else None

    def since(self, t0: float) -> list:
        with self.lock:
            return [(t, s) for t, s in self.rows if t >= t0]

    def close(self):
        self.stop.set()
        self.th.join(timeout=3.0)
        self.sim.close()


def dvl_counts(sim) -> tuple[int, int]:
    st = sim.stats()
    for k in ("a50", "nucleus"):
        if k in st and "counts" in st[k]:
            c = st[k]["counts"]
            return int(c.get("velocity", c.get("bottom_track", 0))), int(c.get("locked", 0))
    return 0, 0


# ----------------------------------------------------------------------------------------------- the trials
class Bench:
    def __init__(self, grid: dict, out_dir: Path, args):
        from keeperctl import KeeperCtl
        from pool_smoke import MODES, Pilot
        from vehicles.common.simctl_client import SimCtl
        self.grid, self.out, self.args = grid, out_dir, args
        self.timing = BM.Timing(**{k: float(v) for k, v in grid["timing"].items()})
        self.modes = MODES
        self.p = Pilot(args.url, rate_hz=10.0)
        self.k = KeeperCtl(args.keeper)
        self.sim = SimCtl(args.simctl)
        self.ekf: list = []
        self.p.on_message = self._on_msg

    def _on_msg(self, m) -> None:
        if m.get_type() == "LOCAL_POSITION_NED":
            self.ekf.append((time.monotonic(), m.y, m.x))      # NED -> (east, north) = tank (x, y) axes

    # ---- vehicle helpers
    def set_depth(self, depth: float) -> None:
        self.p.m.mav.set_position_target_global_int_send(0, self.p.m.target_system, self.p.m.target_component, 6,
                                                         0xFFF & ~0x4 & ~0x200, 0, 0, -float(depth),
                                                         0, 0, 0, 0, 0, 0, 0, 0)

    def mode(self) -> int | None:
        hb = self.p.last.get("HEARTBEAT")
        return None if hb is None else int(hb.custom_mode)

    def seat(self, sysid: int, timeout_s: float = 15.0) -> bool:
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            v = self.p.param("SYSID_MYGCS")
            if v is not None and round(v) == sysid:
                return True
            self.p.pump(0.5)
        return False

    def preflight(self, dvl: str) -> dict:
        """Before a block's first trial: the heading check, the DVL locked, the keeper in the seat, armed at depth."""
        p = self.p
        p.wait_heartbeat(timeout=120.0)
        p.pump(2.0)
        errs = []
        t_end = time.monotonic() + 90.0
        with self.sim.connect():
            while time.monotonic() < t_end:
                st = self.sim.state()
                errs.append(math.degrees(math.remainder(float(p.last["ATTITUDE"].yaw)
                                                        - math.radians(90.0 - st["heading_enu_deg"]), 2 * math.pi)))
                if len(errs) >= 5 and max(abs(e) for e in errs[-5:]) < 3.0:
                    break
                p.pump(1.0)
            n0, l0 = dvl_counts(self.sim)
            p.pump(3.0)
            n1, l1 = dvl_counts(self.sim)
        self.sim.close()
        heading_ok = len(errs) >= 5 and max(abs(e) for e in errs[-5:]) < 3.0
        locked = (n1 - n0) > 0 and (l1 - l0) >= 0.8 * (n1 - n0)
        self.k.set("js_gain", 1.0)                          # bench.parm: JS_GAIN_DEFAULT 1.0
        # off, then neutral: SITL was just recreated with SYSID_MYGCS 255, and a keeper engaged since the last block
        # may still believe it holds the seat (a reboot shorter than MAVROS's 10 s timeout goes unnoticed)
        self.k.set_mode("off")
        self.k.set_mode("neutral")
        seat = self.seat(self.args.seat_sysid)
        out = {"heading_err_deg": errs[-1] if errs else None, "heading_ok": heading_ok, "dvl_reports": n1 - n0,
               "dvl_locked": l1 - l0, "dvl_ok": locked, "keeper_seat": seat}
        if not (heading_ok and seat):
            raise SystemExit(f"preflight for {dvl} failed: {out}")
        p.set_mode("ALT_HOLD")
        p.command(p.ml.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        p.pump(2.0)
        if not p.armed:
            raise SystemExit(f"preflight for {dvl}: ArduSub refused to arm (see SITL's STATUSTEXT)")
        if not locked:
            print(f"  warning: the {dvl} is not locked at the surface ({out}); it should lock at depth", flush=True)
        return out

    def reset(self, rec: Recorder) -> bool:
        """Still water, ALT_HOLD, the keeper in neutral, the vehicle in the middle at depth and nearly still."""
        p, g = self.p, self.grid
        with self.sim.connect():
            self.sim.still(ramp_s=2.0)
            if self.k.mode() != "neutral":
                self.k.set_mode("neutral")
            p.set_mode("ALT_HOLD")
            p.pump(1.0)
            self.sim.reposition(*g.get("center", [25.0, 12.5]))
        self.sim.close()
        t_end = time.monotonic() + 45.0
        while time.monotonic() < t_end:
            self.set_depth(g.get("depth_m", 2.0))
            p.pump(1.0)
            s = rec.latest()
            if s is None:
                continue
            v = math.hypot(*s["v_ground_enu"][:2])
            # ALT_HOLD holds ArduSub's depth, whose zero is where the baro was calibrated (the vehicle afloat, ~8 cm
            # down): the true depth settles a few cm off the target. Settled = still, near the target.
            if abs(s["depth_m"] - g.get("depth_m", 2.0)) < 0.2 and v < 0.02 and abs(s["v_ground_enu"][2]) < 0.01:
                p.pump(2.0)
                return True
        return False

    def run(self, trial: Trial) -> tuple[dict, list]:
        p, t, g = self.p, self.timing, self.grid
        rec = Recorder(self.args.simctl, rate_hz=50.0)
        row = {"id": trial.id, **asdict(trial), "started_utc": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds")}
        try:
            if not p.armed:
                p.set_mode("ALT_HOLD")
                p.command(p.ml.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                p.pump(2.0)
            if not self.reset(rec):
                return {**row, "status": "error", "reason": "reset: not still at depth in 45 s"}, []
            want = self.modes["POSHOLD"] if trial.controller == "poshold" else self.modes["ALT_HOLD"]
            with self.sim.connect():
                n0, l0 = dvl_counts(self.sim)
                if trial.controller == "poshold":
                    p.set_mode("POSHOLD")
                else:
                    self.k.set_mode("hold")
                t0 = time.monotonic()
                self.ekf.clear()
                ref = rec.latest()
                bound0 = ref["bound_activations"]
                # relative to the heading the vehicle has now: ALT_HOLD keeps the one it was armed with, which
                # drifts at the surface between blocks, so the grid's heading_enu_deg is only nominal
                heading = float(ref["heading_enu_deg"])
                azimuth = water_azimuth(heading, trial.direction_deg)
                row.update(heading_enu_deg=round(heading, 1), water_azimuth_deg=round(azimuth, 1))
                status, reason, current_on, current_off = "ok", "", False, False
                while time.monotonic() - t0 < t.total_s:
                    el = time.monotonic() - t0
                    if trial.speed_mps > 0 and not current_on and el >= t.on_s:
                        self.sim.set_current(speed_mps=trial.speed_mps, direction_deg=azimuth, ramp_s=t.ramp_s)
                        current_on = True
                    if current_on and not current_off and el >= t.off_s:
                        self.sim.still(ramp_s=t.ramp_s)
                        current_off = True
                    p.pump(0.5)
                    s = rec.latest()
                    err = math.hypot(s["p_tank"][0] - ref["p_tank"][0], s["p_tank"][1] - ref["p_tank"][1])
                    if err > g.get("abort", {}).get("error_m", 2.5):
                        status, reason = "aborted", f"{err:.2f} m from the point"
                    elif s["bound_activations"] > bound0:
                        status, reason = "aborted", "the soft bound pushed"
                    elif not p.armed:
                        status, reason = "aborted", "disarmed"
                    elif self.mode() != want:
                        status, reason = "aborted", f"mode changed to {self.mode()}"
                    if status != "ok":
                        break
                self.sim.still(ramp_s=1.0)
                n1, l1 = dvl_counts(self.sim)
            self.sim.close()
            self.k.set_mode("neutral")
            p.set_mode("ALT_HOLD")
            rows = rec.since(t0)
            ekf = [(tt - t0, x, y) for tt, x, y in self.ekf if tt >= t0]
            row.update(status=status, reason=reason, duration_s=round(time.monotonic() - t0, 1))
            row.update(self.metrics(rows, ekf, t0, azimuth, (n1 - n0, l1 - l0)))
            return row, [(tt - t0, s) for tt, s in rows] + [("ekf", e) for e in ekf]
        finally:
            rec.close()

    def metrics(self, rows, ekf, t0, azimuth, dvl) -> dict:
        import numpy as np
        if len(rows) < 10:
            return {}
        tt = np.array([r[0] - t0 for r in rows])
        xy = np.array([r[1]["p_tank"][:2] for r in rows])
        m = BM.trial_metrics(tt, xy, [r[1]["heading_enu_deg"] for r in rows], [r[1]["depth_m"] for r in rows],
                             [r[1]["thrust_n"] for r in rows], [r[1]["cmd"] for r in rows], self.timing,
                             current_dir_enu_deg=azimuth,
                             est_t=[e[0] for e in ekf] or None, est_xy=[e[1:] for e in ekf] or None)
        flat = {}
        for k, v in m.items():
            if isinstance(v, dict):
                for kk, vv in v.items():
                    flat[f"{k}_{kk}"] = vv
            else:
                flat[k] = v
        flat["dvl_lock_frac"] = (dvl[1] / dvl[0]) if dvl[0] > 0 else None
        return {k: (round(v, 5) if isinstance(v, float) and math.isfinite(v) else v) for k, v in flat.items()}

    def close(self):
        try:
            self.k.set_mode("off")
        except Exception as exc:                        # noqa: BLE001
            print(f"  (keeper off failed: {exc})", file=sys.stderr)
        try:
            self.p.set_mode("MANUAL")
            self.p.command(self.p.ml.MAV_CMD_COMPONENT_ARM_DISARM, 0)
            self.p.pump(1.0)
        except Exception:                               # noqa: BLE001
            pass


def write_series(out_dir: Path, trial: Trial, series: list) -> None:
    d = out_dir / "series"
    d.mkdir(exist_ok=True)
    with gzip.open(d / f"{trial.id}.csv.gz", "wt") as f:
        f.write("t,source,x,y,depth,heading,vx,vy,water_x,water_y," + ",".join(f"T{i}" for i in range(8)) + ","
                + ",".join(f"c{i}" for i in range(8)) + "\n")
        for t, s in series:
            if t == "ekf":
                e = s
                f.write(f"{e[0]:.3f},ekf,{e[1]:.4f},{e[2]:.4f}" + "," * 22 + "\n")
                continue
            f.write(f"{t:.3f},truth,{s['p_tank'][0]:.4f},{s['p_tank'][1]:.4f},{s['depth_m']:.4f},"
                    f"{s['heading_enu_deg']:.2f},{s['v_ground_enu'][0]:.4f},{s['v_ground_enu'][1]:.4f},"
                    f"{s['v_water_enu'][0]:.4f},{s['v_water_enu'][1]:.4f},"
                    + ",".join(f"{x:.2f}" for x in s["thrust_n"]) + "," + ",".join(f"{x:.3f}" for x in s["cmd"]) + "\n")


# ----------------------------------------------------------------------------------------------- commands
def cmd_plan(args) -> int:
    grid = load_grid(args.grid)
    trials = expand(grid)
    t = BM.Timing(**{k: float(v) for k, v in grid["timing"].items()})
    per = t.total_s + 25.0                              # + reset
    print(f"grid {grid['name']}: {len(trials)} trials, ~{len(trials) * per / 60:.0f} min + "
          f"{len(grid['dvls'])} DVL blocks (~3 min each)")
    for tr in trials:
        print(f"  {tr.id}")
    return 0


def cmd_session(args) -> int:
    grid = load_grid(args.grid)
    out = Path(args.resume) if args.resume else session_dir(Path(args.out))
    out.mkdir(parents=True, exist_ok=True)
    skip = done_ids(out)
    trials = [t for t in expand(grid) if t.id not in skip]
    meta = {"grid": grid, "started_utc": dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
            "args": vars(args), "resumed": bool(args.resume), "skipped": sorted(skip)}
    sessions = []
    if (out / "session.json").is_file():
        sessions = json.loads((out / "session.json").read_text()).get("runs", [])
    print(f"bench {grid['name']}: {len(trials)} trials to run ({len(skip)} already done) -> {out}", flush=True)
    stack = Stack(out, args)
    bench = None
    t_start = time.monotonic()
    try:
        for dvl in [d for d in grid["dvls"] if any(t.dvl == d for t in trials)]:
            print(f"== {dvl}: physics, SITL (wiped), extension, BlueOS", flush=True)
            if not args.no_stack:
                stack.block(dvl)
            if bench is None:
                bench = Bench(grid, out, args)
            meta.setdefault("preflight", {})[dvl] = bench.preflight(dvl)
            (out / "session.json").write_text(json.dumps({"runs": sessions + [meta]}, indent=1, default=str))
            for tr in [t for t in trials if t.dvl == dvl]:
                t0 = time.monotonic()
                try:
                    row, series = bench.run(tr)
                except (OSError, RuntimeError, ValueError, KeyError) as exc:
                    row, series = {"id": tr.id, **asdict(tr), "status": "error", "reason": repr(exc)[:200]}, []
                append_row(out, row)
                if series:
                    write_series(out, tr, series)
                print(f"  {tr.id}: {row['status']}{' (' + row['reason'] + ')' if row.get('reason') else ''}"
                      f"  steady RMS {row.get('err_steady_rms', float('nan')) or float('nan'):.3f} m,"
                      f" peak {row.get('err_transient_max', float('nan')) or float('nan'):.3f} m"
                      f"  [{time.monotonic() - t0:.0f} s]", flush=True)
    finally:
        if bench is not None:
            bench.close()
        stack.close()
        meta["finished_utc"] = dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds")
        meta["wall_s"] = round(time.monotonic() - t_start)
        (out / "session.json").write_text(json.dumps({"runs": sessions + [meta]}, indent=1, default=str))
    import bench_report
    bench_report.make(out)
    print(f"report: {out / 'report.md'}")
    return 0


def cmd_report(args) -> int:
    import bench_report
    bench_report.make(Path(args.dir))
    print(f"report: {Path(args.dir) / 'report.md'}")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("plan")
    a.add_argument("--grid", default="smoke")
    a = sub.add_parser("session")
    a.add_argument("--grid", default="smoke")
    a.add_argument("--out", default=str(REPO / "output" / "bench"))
    a.add_argument("--resume", default="", help="an earlier session's folder: run only what it lacks")
    a.add_argument("--url", default="udpin:0.0.0.0:14560", help="SITL's second MAVLink output")
    a.add_argument("--simctl", default="127.0.0.1:9020")
    a.add_argument("--keeper", default="host", help="host | docker:<container> (sim/tools/keeperctl.py)")
    a.add_argument("--seat-sysid", type=int, default=254)
    a.add_argument("--blueos", default="http://127.0.0.1:28080")
    a.add_argument("--rtsp", default="rtsp://172.31.250.1:8654/rov")
    a.add_argument("--mavros-endpoint", default="172.31.250.1:14555")
    a.add_argument("--keep-physics", action="store_true",
                   help="use the physics already running (uw pool --visual): then only its DVL can be benched")
    a.add_argument("--no-stack", action="store_true", help="touch neither physics nor SITL nor BlueOS (debugging)")
    a = sub.add_parser("report")
    a.add_argument("dir")
    args = ap.parse_args(argv)
    return {"plan": cmd_plan, "session": cmd_session, "report": cmd_report}[args.cmd](args)


if __name__ == "__main__":
    raise SystemExit(main())
