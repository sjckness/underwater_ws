"""`uw hil`: the HIL on the bench Raspberry Pi 5 (docs/HIL_PI.md). ArduPilot SITL runs on the Pi under BlueOS 1.4.7
(board SITL, frame JSON); the physics runs here; our extension relays the JSON link between the two.

Two vehicles, one at a time, chosen by --vehicle (default: the target's `hil.vehicle`, else rov, so a command
without it is the BlueROV it has always been):

    --vehicle rov     BlueROV2 Heavy on ArduSub,  deploy/hil/pi/sitl.parm,     sim/tools/pool_smoke.py
    --vehicle boat    BlueBoat on ArduRover,      deploy/hil/pi/blueboat.parm, sim/tools/boat_smoke.py,
                      physics --preset blueboat (docs/BLUEBOAT.md)

BlueOS keeps one firmware slot and one eeprom.bin per platform, so `setup --vehicle X` also moves the eeprom of
the vehicle that was there aside, as eeprom.<vehicle>.bin, and brings X's back if it has flown here before.

    uw hil pi status   [--target hil-pi|fakepi]         read-only: physics, relay, board, frame, firmware, heartbeat
    uw hil pi setup    [--target T] [--yes] [--dry-run] [--vehicle rov|boat]
                                                         once per vehicle: SITL firmware (pinned 4.7.2), frame
                                                         JSON, board SITL, the eeprom of the right vehicle
    uw hil pi params   [--target T] [--yes] [--dry-run]  once per vehicle: its .parm into SITL's eeprom, restart
    uw hil pi up       [--target T] [--yes] [--dry-run] [--preset gate30]
                                                         physics here (pool, or the world of --preset), relay on the
                                                         Pi, SITL restarted with them
    uw hil pi down     [--target T] [--yes] [--dry-run]  relay and physics off (the board stays SITL)
    uw hil pi fly      [--target T]                      the vehicle's smoke test through BlueOS: refuses unless SITL
    uw hil pi measure  [--target T] [--minutes 15]       CPU, temperature, throttling, link: output/hil_pi/<stamp>.*
    uw hil pi bench    [--target T] [--minutes 15] [--yes] [--no-record] [--no-pull]
                                                         while flying: light bag + ping + measure, bag to logs.dest
    uw hil local up|down|status                          SITL x86 4.7.2 + physics on linus, no Pi (development)

Every call that changes the Pi is printed and asked (uw/blueos.py: board, frame, firmware, parameters, autopilot
restart; and the relay started in our extension). --yes answers yes, --dry-run sends nothing. The physics and the
relay are not services: `up` starts them, `down` stops them; the physics' pid, log and statistics are in
~/.cache/uw/hil/<target>/.

Why the physics is restarted together with SITL: restarting one without the other teleports the vehicle under a
running EKF (docs/pool.md); a SITL restart alone is handled by the physics (physics.on_sitl_restart: reset).
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import shlex
import signal
import subprocess
import sys
import time
from pathlib import Path

from . import blueos, targets
from .remote import Remote, RemoteError

WS = targets.WS
STATE = Path(os.environ.get("UW_HIL_STATE", Path.home() / ".cache" / "uw" / "hil"))
VERSION = "4.7.2"

#: The vehicles this HIL can fly. One entry per autopilot firmware: BlueOS keeps a single firmware slot and a
#: single eeprom.bin per platform, so flying the other one is a switch (``Pi.switch_vehicle``), never both at
#: once. Without --vehicle everything is the BlueROV, exactly as before (docs/HIL_PI.md).
VEHICLES: dict[str, dict] = {
    "rov": {"name": "BlueROV2 Heavy", "ap": "Sub", "binary": "ardusub", "parm": "deploy/hil/pi/sitl.parm",
            "smoke": "sim/tools/pool_smoke.py", "presets": [], "mav_types": ("MAV_TYPE_SUBMARINE", 12)},
    "boat": {"name": "BlueBoat", "ap": "Rover", "binary": "ardurover", "parm": "deploy/hil/pi/blueboat.parm",
             "smoke": "sim/tools/boat_smoke.py", "presets": ["blueboat"], "wipe": False, "detach": True,
             "mav_types": ("MAV_TYPE_GROUND_ROVER", "MAV_TYPE_SURFACE_BOAT", 10, 11)},
}
DEFAULT_VEHICLE = "rov"
#: ardupilot_manager's folder inside blueos-core: the firmware slot and SITL's own eeprom.bin live here
FIRMWARE_DIR = "/root/.config/ardupilot-manager/firmware"
#: our own note of which vehicle the eeprom.bin now there belongs to (BlueOS does not record it)
EEPROM_MARK = f"{FIRMWARE_DIR}/eeprom.uw-vehicle"
SITL_PARM = WS / VEHICLES[DEFAULT_VEHICLE]["parm"]      # kept: the BlueROV's, for callers that know only one


def confirm(question: str, yes: bool) -> bool:
    if yes:
        return True
    if not sys.stdin.isatty():
        print("uw hil: not a terminal and no --yes: stopping", file=sys.stderr)
        return False
    return input(f"{question} [y/N] ").strip().lower() in ("y", "yes", "s", "si", "sì")


def _mav_type(message: dict):
    """The HEARTBEAT's MAV_TYPE as mavlink2rest gives it: a name ("MAV_TYPE_SUBMARINE"), or a number."""
    v = message.get("mavtype", message.get("type"))
    if isinstance(v, dict):
        v = v.get("type", v.get("name"))
    return v


def vehicle_of(args, t: dict | None = None) -> str:
    """Which vehicle a command is about: --vehicle, else the target's ``hil.vehicle``, else the BlueROV."""
    name = getattr(args, "vehicle", None) or ((t or {}).get("hil") or {}).get("vehicle") or DEFAULT_VEHICLE
    if name not in VEHICLES:
        raise RemoteError(f"unknown vehicle {name!r}: {', '.join(VEHICLES)}")
    return name


def _sitl_fetch():
    sys.path.insert(0, str(WS / "deploy" / "hil" / "pi"))
    import sitl_fetch  # noqa: E402 - a script folder, not a package
    return sitl_fetch


# ------------------------------------------------------------------------------------------------ the physics
class Physics:
    """vehicles.common.physics_proc with the hil_pi preset, as a background process of this host. ``presets`` pick
    the world (e.g. ["gate30"]: sim/config/pool/presets/*/gate30.yaml); hil_pi goes last, so the link settings win."""

    def __init__(self, name: str, bind: str, port: int, extra: list[str] = (), presets: list[str] = ()):
        self.dir = STATE / name
        self.bind, self.port, self.extra, self.presets = bind, int(port), list(extra), list(presets)
        self.pidfile, self.log, self.stats_file = self.dir / "physics.pid", self.dir / "physics.log", self.dir / "physics.json"
        self.world_file = self.dir / "physics.world"

    def world(self) -> list[str] | None:
        """The world presets the running physics was started with ([] = the pool), None if it is not running."""
        if self.pid() is None:
            return None
        try:
            return json.loads(self.world_file.read_text())
        except (OSError, ValueError):
            return []

    def pid(self) -> int | None:
        try:
            pid = int(self.pidfile.read_text())
            cmd = Path(f"/proc/{pid}/cmdline").read_bytes()
        except (OSError, ValueError):
            return None
        return pid if b"vehicles.common.physics_proc" in cmd else None

    def cpu_ticks(self) -> tuple[int, float] | None:
        """(utime + stime in clock ticks, wall time) of the physics process, None if it is not running."""
        pid = self.pid()
        try:
            f = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
            return int(f[11]) + int(f[12]), time.monotonic()
        except (OSError, IndexError, ValueError, TypeError):
            return None

    def stats(self) -> dict | None:
        try:
            st = json.loads(self.stats_file.read_text())
        except (OSError, ValueError):
            return None
        st["age_s"] = time.time() - st.get("wall", 0)
        return st

    def start(self, dry: bool = False) -> int:
        worlds = [a for p in self.presets for a in ("--preset", p)]
        argv = [sys.executable, "-m", "vehicles.common.physics_proc", *worlds, "--preset", "hil_pi",
                "--set", f"physics.bind={self.bind}", "--set", f"physics.port={self.port}", *self.extra,
                "--stats-json", str(self.stats_file)]
        print(f"  physics: {shlex.join(argv)}\n    log {self.log}")
        if dry:
            return 0
        self.dir.mkdir(parents=True, exist_ok=True)
        self.stats_file.unlink(missing_ok=True)
        with open(self.log, "ab") as log:
            p = subprocess.Popen(argv, cwd=WS, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                 start_new_session=True)
        self.pidfile.write_text(str(p.pid))
        self.world_file.write_text(json.dumps(self.presets))
        for _ in range(100):                      # until it listens (or dies: a busy port, no such address)
            time.sleep(0.1)
            if p.poll() is not None:
                raise RemoteError(f"the physics exited ({p.returncode}): {self.log.read_text()[-600:]}")
            if b"listening on" in self.log.read_bytes()[-4000:]:
                return p.pid
        raise RemoteError(f"the physics did not start listening in 10 s: see {self.log}")

    def stop(self, dry: bool = False) -> None:
        pid = self.pid()
        if pid is None:
            print("  physics: not running")
            return
        print(f"  physics: stop pid {pid}")
        if dry:
            return
        os.kill(pid, signal.SIGTERM)
        for _ in range(50):
            if self.pid() is None:
                break
            time.sleep(0.1)
        else:
            os.kill(pid, signal.SIGKILL)
        self.pidfile.unlink(missing_ok=True)


# ------------------------------------------------------------------------------------------------ the Pi
class Pi:
    def __init__(self, t: dict, args):
        self.t, self.args = t, args
        self.url = t.get("blueos_url") or f"http://{t['host']}"
        self.r = Remote(t, dry_run=getattr(args, "dry_run", False))
        self.h = t.get("hil", {})
        spec = json.loads((WS / t["extension_spec"]).read_text())
        self.container = t.get("container") or blueos.extension_container(spec["docker"], spec["tag"])
        self.api = blueos.BlueOS(self.url, lambda q: confirm(q, getattr(args, "yes", False)),
                                 dry_run=getattr(args, "dry_run", False))
        self.vehicle = vehicle_of(args, t)
        self.v = VEHICLES[self.vehicle]
        self.physics = Physics(t["name"], self.h.get("physics_bind", "192.168.2.1"), self.h.get("physics_port", 9002),
                               presets=[*(getattr(args, "preset", None) or []), *self.v["presets"]])
        # --isaac: the physics is the one inside `uw pool --preset <world> --preset hil_pi` (Isaac draws the scene and
        # streams the camera); uw hil neither starts nor stops it and reads it over its control channel (simctl)
        self.isaac = bool(getattr(args, "isaac", False))
        self.simctl = self.h.get("simctl", "127.0.0.1:9031")

    def physics_stats(self) -> dict | None:
        """The physics' link statistics: ours (the stats file), or with --isaac the pool app's over simctl."""
        if not self.isaac:
            return self.physics.stats() if self.physics.pid() else None
        sys.path.insert(0, str(WS))
        from vehicles.common.simctl_client import SimCtl, SimCtlError
        try:
            with SimCtl(self.simctl, timeout_s=2.0) as sim:
                st = sim.stats()
        except (OSError, SimCtlError):
            return None
        if st.get("step_ms"):
            st["step_ms"].setdefault("p99", st["step_ms"].get("p95"))   # simctl reports p95: shown in the p99 column
        st["age_s"] = 0.0
        return st

    # ---- read-only facts
    def sitl_args(self) -> str:
        """The running SITL's command line on the Pi (BlueOS's argv: the frame is in --model), '' if none."""
        out = self.r.sh("for p in $(pgrep -f '[a]rdupilot_sitl'); do tr '\\0' ' ' < /proc/$p/cmdline; echo; done "
                        "2>/dev/null || true", check=False)
        return next((ln for ln in out.splitlines() if "ardupilot_sitl" in ln and "--model" in ln), "")

    def extension_running(self) -> bool:
        return self.r.sh(f"{self.r.docker()} inspect -f '{{{{.State.Running}}}}' {shlex.quote(self.container)} "
                         "2>/dev/null || true", check=False).strip() == "true"

    def relay_stats(self) -> dict | None:
        if not self.extension_running():
            return None
        out = self.r.sh(f"{self.r.docker()} exec {shlex.quote(self.container)} cat /tmp/uw_json_relay.json 2>/dev/null "
                        "|| true", check=False).strip()
        try:
            st = json.loads(out)
        except ValueError:
            return None
        st["age_s"] = time.time() - st.get("wall", 0)
        return st

    def relay_running(self) -> bool:
        return bool(self.extension_running() and self.r.sh(
            f"{self.r.docker()} exec {shlex.quote(self.container)} pgrep -f uw_json_relay.py || true",
            check=False).strip())

    def facts(self) -> dict:
        f: dict = {"blueos": self.url}
        try:
            b = blueos.board(self.url)
            f["board"] = b and f"{b.get('name')} ({b.get('platform')})"
            f["sitl_board"] = blueos.is_sitl(b)
            fw = blueos.firmware_info(self.url)
            f["firmware"] = fw and fw.get("version")
        except blueos.BlueOSError as e:
            f["blueos_error"] = str(e)
            return f
        args = self.sitl_args()
        f["sitl_model"] = args.split("--model", 1)[1].split()[0] if args else None
        hb = blueos.live_message(self.url, "HEARTBEAT")       # not the one kept from another firmware
        f["heartbeat"] = bool(hb and hb.get("message"))
        if f["heartbeat"]:
            f["armed"] = bool(int(hb["message"]["base_mode"]["bits"]) & 128)
            f["mav_type"] = _mav_type(hb["message"])
        f["vehicle"] = f"{self.vehicle} ({self.v['name']}, ArduPilot {self.v['ap']})"
        f["extension"] = self.extension_running()
        f["relay"] = self.relay_stats()
        f["physics"] = self.physics_stats()
        f["world"] = "isaac (uw pool)" if self.isaac else self.physics.world()
        return f

    def require_sitl(self) -> None:
        f = self.facts()
        if not f.get("sitl_board"):
            raise RemoteError(f"BlueOS on {self.url} does not run the SITL board ({f.get('board')}): refusing "
                              "(`uw hil pi setup` switches it)")
        if f.get("sitl_model") not in (None, "JSON"):
            raise RemoteError(f"SITL runs --model {f['sitl_model']}, not JSON: `uw hil pi setup` sets the frame")
        got = f.get("mav_type")
        if got is not None and got not in self.v["mav_types"]:
            other = next((k for k, v in VEHICLES.items() if got in v["mav_types"]), None)
            raise RemoteError(f"the autopilot says it is a {got}, not the {self.v['name']}: SITL runs "
                              + (f"the {VEHICLES[other]['name']} ({other})" if other else "another vehicle")
                              + f". `uw hil pi setup --vehicle {self.vehicle}` switches the firmware")

    # ---- commands
    def status(self) -> int:
        f = self.facts()
        print(f"uw hil pi status: {self.t['name']} ({self.r.where()})")
        for k, v in f.items():
            if k in ("relay", "physics") and isinstance(v, dict):
                rtt = v.get("rtt_ms") or v.get("step_ms") or {}
                print(f"  {k:<11} rate {_fmt(v.get('rate_hz'), '.0f')} Hz, rtf {_fmt(v.get('rtf'), '.3f')}, "
                      f"{'rtt' if k == 'relay' else 'step'} p50 {_fmt(rtt.get('p50'), '.2f')} / p99 "
                      f"{_fmt(rtt.get('p99'), '.2f')} ms, resends/dup {v.get('resends', v.get('dup'))}, "
                      f"age {_fmt(v.get('age_s'), '.1f')} s")
            else:
                print(f"  {k:<11} {v}")
        return 0

    def setup(self) -> int:
        """Once per Pi and vehicle: the pinned SITL firmware, the JSON frame, the SITL board. Each step asked.

        BlueOS keeps one firmware slot and one eeprom.bin per platform, so switching vehicle also moves the
        eeprom aside (``switch_vehicle``): the parameters of the other vehicle are kept, not thrown away.
        """
        platform = self.h.get("sitl_platform", "armhf")
        binary = _sitl_fetch().fetch(platform, vehicle={"rov": "sub", "boat": "rover"}[self.vehicle])
        print(f"uw hil pi setup: {self.t['name']}, {self.v['name']}: Ardu{self.v['ap']} SITL {VERSION} "
              f"{platform} ({binary})")
        self.switch_vehicle()
        b = blueos.board(self.url)
        print(f"  now: board {b and b.get('name')}, firmware {(blueos.firmware_info(self.url) or {}).get('version')}, "
              f"SITL argv: {self.sitl_args() or '-'}")
        self.api.set_sitl_frame("JSON")
        try:
            self.api.install_sitl_firmware(binary)
        except blueos.BlueOSError as e:
            # BlueOS installs the file, then restarts the autopilot; with no board chosen yet (a Pi without a
            # Navigator) that restart fails with this message, after the install (seen on BlueOS 1.4.7)
            if "wasn't explicitly chosen" not in str(e):
                raise
            print("    installed; BlueOS could not restart an autopilot because no board is chosen yet")
        if not blueos.is_sitl(blueos.board(self.url)) or self.args.dry_run:
            self.api.use_sitl_board("JSON")
        self.r.sh(f"{self.r.docker()} exec blueos-core sh -c {shlex.quote(f'echo {self.vehicle} > ' + EEPROM_MARK)}",
                  mutating=True, check=False)
        print(f"uw hil pi setup: done. Next: `uw hil pi up --vehicle {self.vehicle}`, then "
              f"`uw hil pi params --vehicle {self.vehicle}` once ({self.v['parm']})")
        return 0

    def eeprom_vehicle(self) -> str | None:
        """Which vehicle the SITL eeprom.bin on the Pi belongs to, as `setup` last recorded it (None: never set)."""
        out = self.r.sh(f"{self.r.docker()} exec blueos-core sh -c {shlex.quote('cat ' + EEPROM_MARK)} 2>/dev/null "
                        "|| true", check=False).strip()
        return out if out in VEHICLES else None

    def switch_vehicle(self) -> None:
        """Put the eeprom.bin of the vehicle now installed aside and bring back this vehicle's, if there is one.

        SITL's parameters all live in one ``eeprom.bin``, whatever the vehicle (BlueOS 1.4.7
        ``FirmwareManagement.firmware_path``), so without this the boat would boot on the ROV's parameters and
        the other way round. Nothing is deleted: each vehicle's file is kept as ``eeprom.<vehicle>.bin``. Every
        step is printed, and under --dry-run only printed.
        """
        # No marker means the Pi has only ever flown the BlueROV (this is the first switch), so the eeprom that
        # is there is the BlueROV's: with --vehicle rov nothing happens at all, as before.
        was = self.eeprom_vehicle() or DEFAULT_VEHICLE
        if was == self.vehicle:
            return
        eeprom, mine = f"{FIRMWARE_DIR}/eeprom.bin", f"{FIRMWARE_DIR}/eeprom.{self.vehicle}.bin"
        steps = [f"[ -f {eeprom} ] && cp -f {eeprom} {FIRMWARE_DIR}/eeprom.{was}.bin || true"]
        # this vehicle's own parameters if it has flown here before, otherwise none: SITL writes a fresh eeprom
        steps.append(f"if [ -f {mine} ]; then cp -f {mine} {eeprom}; else rm -f {eeprom}; fi")
        # recorded with the move, not at the end of setup: if the firmware install fails, running setup again must
        # not copy what is now in eeprom.bin over the parameters just put aside
        steps.append(f"echo {self.vehicle} > {EEPROM_MARK}")
        print(f"  change: the SITL eeprom belongs to {was}, this run is {self.vehicle}")
        for step in steps:
            cmd = f"{self.r.docker()} exec blueos-core sh -c {shlex.quote(step)}"
            print(f"    {self.r.where()}$ {cmd}")
        if not confirm(f"  move the eeprom aside and bring back {self.vehicle}'s?",
                       self.args.yes or self.args.dry_run):
            raise RemoteError("stopped before touching the eeprom")
        for step in steps:
            self.r.sh(f"{self.r.docker()} exec blueos-core sh -c {shlex.quote(step)}", mutating=True)

    def params(self) -> int:
        """The vehicle's .parm into the running SITL (its own eeprom.bin), the ones that differ, then a restart."""
        self.require_sitl()
        parm = WS / self.v["parm"]
        print(f"uw hil pi params: {self.v['name']}, {self.v['parm']}")
        want = blueos.read_params_file(parm)
        diff = {}
        for name, value in want.items():
            cur = blueos.read_param(self.url, name)
            print(f"  {name:<16} {cur!s:>10} -> {value:g}" + ("" if cur is not None and abs(cur - value) < 1e-6 else "  *"))
            if cur is None or abs(cur - value) > 1e-6:
                diff[name] = value
        if not diff:
            print(f"uw hil pi params: SITL already has {self.v['parm']}")
            return 0
        for name, value in diff.items():
            self.api.set_param(name, value)
            if self.args.dry_run:
                continue
            got = blueos.read_param(self.url, name)
            if got is None or abs(got - value) > 1e-6:
                raise RemoteError(f"{name} reads back {got} after the set, not {value:g}: stopping before the restart")
        if not self.args.dry_run:
            time.sleep(2.0)                      # SITL writes eeprom.bin behind the set: let it land before a restart
        self.api.restart_autopilot()             # FRAME_CONFIG and the SERVOn functions are read at boot
        return 0

    def up(self) -> int:
        print(f"uw hil pi up: {self.t['name']} ({self.r.where()})")
        self.require_sitl()
        if not self.extension_running():
            raise RemoteError(f"{self.container} is not running: `uw deploy {self.t['name']} --image` first")
        fresh = self.physics.pid() is None
        if self.isaac:
            if self.physics.pid() is not None:
                raise RemoteError("uw hil's own physics runs too: `uw hil pi down` first (one physics per SITL)")
            if self.physics_stats() is None:
                raise RemoteError(f"no physics answers on {self.simctl}: start Isaac first, e.g. "
                                  "`python -m uw pool --preset gate30 --preset hil_pi`")
            print(f"  physics: Isaac's (uw pool), control channel {self.simctl}")
            fresh = True                          # it has just started: SITL restarts with it (the EKF trap)
        elif fresh:
            self.physics.start(self.args.dry_run)
        elif self.physics.world() != self.physics.presets:
            raise RemoteError(f"the physics runs world {self.physics.world() or ['pool']}, not "
                              f"{self.physics.presets or ['pool']}: `uw hil pi down` first (SITL restarts with it)")
        else:
            print(f"  physics: running (pid {self.physics.pid()})")
        if not self.relay_running():
            to = f"{self.physics.bind}:{self.physics.port}"
            relay = (f"exec python3 /usr/local/bin/uw_json_relay.py --to {to} --listen {self.h.get('relay_listen', '127.0.0.1:9002')} "
                     "--status /tmp/uw_json_relay.json >> /root/persistent_ws/logs/json_relay.log 2>&1")
            cmd = f"{self.r.docker()} exec -d {shlex.quote(self.container)} bash -c {shlex.quote(relay)}"
            print(f"  change: start the JSON relay in {self.container} (-> {to})\n    {self.r.where()}$ {cmd}")
            if not self.args.dry_run:
                if not confirm("Start the relay?", self.args.yes):
                    raise RemoteError("not confirmed: relay (nothing more done)")
                self.r.sh(cmd)
        else:
            print("  relay: running")
        if fresh:                                 # SITL and the physics start together (the EKF trap)
            self.api.restart_autopilot()
        if self.args.dry_run:
            return 0
        print("  waiting for packets and a heartbeat ...")
        for _ in range(60):
            time.sleep(1)
            ps, hb = self.physics_stats(), blueos.live_message(self.url, "HEARTBEAT")
            if ps and ps.get("packets", 0) > 400 and hb and hb.get("message"):
                break
        return self.status()

    def down(self) -> int:
        print(f"uw hil pi down: {self.t['name']}")
        if self.relay_running():
            cmd = f"{self.r.docker()} exec {shlex.quote(self.container)} pkill -f uw_json_relay.py"
            print(f"  change: stop the relay\n    {self.r.where()}$ {cmd}")
            if not self.args.dry_run and confirm("Stop the relay?", self.args.yes):
                self.r.sh(cmd, check=False)
        if self.isaac:
            print("  physics: Isaac's, left alone (stop `uw pool` with Ctrl-C)")
        else:
            self.physics.stop(self.args.dry_run)
        print("  (SITL now waits for its physics and prints 'resending servos' every second: harmless)")
        return 0

    def fly(self) -> int:
        """The vehicle's smoke test against the Pi's SITL through BlueOS's MAVLink, with the physics' control channel
        here. It ARMS: only ever against the SITL board."""
        self.require_sitl()
        url = self.h.get("mavlink_url") or f"udpout:{self.t['host']}:14660"
        argv = [sys.executable, str(WS / self.v["smoke"]), "--url", url, "--simctl", "127.0.0.1:9031"]
        print(f"uw hil pi fly: {shlex.join(argv)}")
        return subprocess.run(argv, cwd=WS).returncode

    def sample(self) -> dict:
        """One row of `measure`: the Pi's load, temperature, throttling, the SITL process and our container, the link."""
        r = self.r
        row: dict = {"wall": time.time()}
        cpu0 = self.physics.cpu_ticks()
        out = r.sh("p=$(pgrep -f '[a]rdupilot_sitl' | head -1); "
                   "a=$(awk '{print $14+$15}' /proc/$p/stat 2>/dev/null); "
                   "s1=$(head -1 /proc/stat); sleep 1; "
                   "b=$(awk '{print $14+$15}' /proc/$p/stat 2>/dev/null); s2=$(head -1 /proc/stat); "
                   "echo \"$a|$b|$s1|$s2\"; "
                   "cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null || echo; "
                   "vcgencmd get_throttled 2>/dev/null || echo; nproc", check=False).splitlines()
        try:
            a, b, s1, s2 = out[0].split("|")
            v1, v2 = [int(x) for x in s1.split()[1:]], [int(x) for x in s2.split()[1:]]
            tot = max(1, sum(v2) - sum(v1))
            row["cpu_total_pct"] = 100.0 * (1 - ((v2[3] + v2[4]) - (v1[3] + v1[4])) / tot)
            ncpu = int(out[3]) if len(out) > 3 and out[3].isdigit() else 1
            row["cpu_ardupilot_pct_of_core"] = 100.0 * (float(b) - float(a)) / tot * ncpu if a and b else None
        except (ValueError, IndexError):
            pass
        if len(out) > 1 and out[1].strip().isdigit():
            row["temp_c"] = int(out[1]) / 1000.0
        if len(out) > 2 and "throttled=" in out[2]:
            row["throttled"] = out[2].split("=", 1)[1].strip()
        st = r.sh(f"{r.docker()} stats --no-stream --format '{{{{.CPUPerc}}}} {{{{.MemUsage}}}}' "
                  f"{shlex.quote(self.container)} 2>/dev/null || true", check=False).strip()
        if st:
            row["container_cpu_pct"] = float(st.split()[0].rstrip("%"))
            row["container_mem"] = " ".join(st.split()[1:])
        rel, phy = self.relay_stats() or {}, self.physics_stats() or {}
        for k in ("p50", "p99", "max"):
            row[f"relay_rtt_{k}_ms"] = (rel.get("rtt_ms") or {}).get(k)
        row.update(relay_rate_hz=rel.get("rate_hz"), relay_resends=rel.get("resends"), physics_rate_hz=phy.get("rate_hz"),
                   physics_rtf=phy.get("rtf"), physics_dup=phy.get("dup"), physics_missed=phy.get("missed"),
                   physics_resets=phy.get("resets"), physics_stalls=phy.get("stalls"),
                   physics_step_p50_ms=(phy.get("step_ms") or {}).get("p50"),
                   physics_step_p99_ms=(phy.get("step_ms") or {}).get("p99"),
                   physics_step_max_ms=(phy.get("step_ms") or {}).get("max"))
        cpu1 = self.physics.cpu_ticks()
        if cpu0 and cpu1:   # linus: the physics process (% of one core) and the load it shares the CPUs with
            row["linus_physics_cpu_pct"] = 100.0 * (cpu1[0] - cpu0[0]) / os.sysconf("SC_CLK_TCK") / max(
                1e-3, cpu1[1] - cpu0[1])
        row["linus_load1"] = os.getloadavg()[0]
        return row

    def measure(self, minutes: float, every_s: float = 10.0, tag: str = "", ping_first: bool = True,
                extra=None) -> Path:
        """Sample every ``every_s`` for ``minutes`` (Ctrl-C ends it early and keeps what was sampled), then write
        output/hil_pi/<stamp><tag>.csv and .json. ``extra()``, if given, is merged into the summary at the end."""
        out_dir = WS / "output" / "hil_pi"
        out_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y-%m-%d_%H%M%S") + tag
        rows = []
        ping_line = None
        if ping_first:
            ping = subprocess.run(["ping", "-c", "50", "-i", "0.2", "-q", self.t["host"]], capture_output=True,
                                  text=True)
            ping_line = (ping.stdout.strip().splitlines() or [""])[-1]
        print(f"uw hil pi measure: {minutes:g} min every {every_s:g} s"
              + (f"; ping {self.t['host']}: {ping_line}" if ping_line else "") + " (Ctrl-C ends it early)")
        t_end = time.time() + 60 * minutes
        try:
            while time.time() < t_end:
                t0 = time.time()
                row = self.sample()
                rows.append(row)
                print("  " + ", ".join(f"{k} {_fmt(v, '.2f') if isinstance(v, float) else v}" for k, v in row.items()
                                       if k != "wall"))
                time.sleep(max(0.0, every_s - (time.time() - t0)))
        except KeyboardInterrupt:
            print(f"  stopped by hand after {len(rows)} samples")
        keys = sorted({k for r in rows for k in r})
        with open(out_dir / f"{stamp}.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)
        summary = {"target": self.t["name"], "minutes": minutes, "every_s": every_s, "samples": len(rows)}
        if ping_line:
            summary["ping"] = ping_line
        for k in keys:
            vals = [r[k] for r in rows if isinstance(r.get(k), (int, float)) and k != "wall"]
            if vals:
                summary[k] = {"mean": sum(vals) / len(vals), "max": max(vals), "min": min(vals)}
        summary["throttled"] = sorted({r.get("throttled") for r in rows if r.get("throttled")})
        if extra:
            summary.update(extra())
        (out_dir / f"{stamp}.json").write_text(json.dumps(summary, indent=1))
        print(f"uw hil pi measure: {out_dir / stamp}.csv and .json")
        return out_dir / stamp

    # ---- the benchmark: bag + continuous ping + measure, then the bag copied to linus
    def _bag_pids(self) -> str:
        return self.r.sh(f"{self.r.docker()} exec {shlex.quote(self.container)} pgrep -f 'ros2 bag record' || true",
                         check=False).strip()

    def record_start(self, profile: str = "light") -> bool:
        """`ros2 run rov_bringup record` in our extension (it execs `ros2 bag record`), detached. Asked."""
        if self._bag_pids():
            print("  bag: a recording already runs in the extension: left alone, not stopped at the end")
            return False
        inner = (f"source {shlex.quote(self.t.get('ros_setup', '/root/uw_ws/install/setup.bash'))} && exec ros2 run "
                 f"rov_bringup record --profile {shlex.quote(profile)} --vehicle {shlex.quote(self.t.get('vehicle', 'rov1'))}"
                 " >> /root/persistent_ws/logs/record.log 2>&1")
        cmd = f"{self.r.docker()} exec -d {shlex.quote(self.container)} bash -c {shlex.quote(inner)}"
        print(f"  change: record a '{profile}' bag in {self.container}\n    {self.r.where()}$ {cmd}")
        if self.args.dry_run or not confirm(f"Start the {profile} bag?", self.args.yes):
            return False
        self.r.sh(cmd)
        for _ in range(30):
            time.sleep(0.5)
            if self._bag_pids():
                return True
        raise RemoteError("the bag did not start: /usr/blueos/extensions/ros2/logs/record.log on the Pi")

    def record_stop(self) -> str | None:
        """SIGINT to our `ros2 bag record` (rosbag2 then closes the MCAP); the newest bag folder's name."""
        print(f"  bag: stop (SIGINT to ros2 bag record in {self.container})")
        self.r.sh(f"{self.r.docker()} exec {shlex.quote(self.container)} pkill -INT -f 'ros2 bag record' || true",
                  check=False)
        for _ in range(60):
            if not self._bag_pids():
                break
            time.sleep(0.5)
        else:
            print("  bag: still recording 30 s after SIGINT", file=sys.stderr)
        newest = self.r.sh(f"{self.r.docker()} exec {shlex.quote(self.container)} sh -c "
                           "'ls -1td /root/persistent_ws/bags/*/ 2>/dev/null | head -1'", check=False).strip()
        return newest.rstrip("/").rsplit("/", 1)[-1] or None

    def revision(self) -> str:
        return self.r.sh(f"{self.r.docker()} inspect -f '{{{{index .Config.Labels \"org.opencontainers.image.revision\"}}}}' "
                         f"{shlex.quote(self.container)} 2>/dev/null || true", check=False).strip()

    def bench(self, minutes: float, every_s: float, record: bool = True, pull: bool = True) -> int:
        """Everything at once while someone flies: a 'light' bag, a ping every 0.2 s for the whole run, `measure`
        every ``every_s`` (5 s: the relay's and the physics' windows are ~5 s, so their max covers every frame), then
        the bag stopped and copied to logs.dest. Needs `uw hil pi up` first; changes nothing but the bag."""
        self.require_sitl()
        f = self.facts()
        missing = [k for k in ("heartbeat", "extension", "relay", "physics") if not f.get(k)]
        if missing:
            raise RemoteError(f"not running: {', '.join(missing)} (`uw hil pi up` first)")
        head = {"firmware": f.get("firmware"), "board": f.get("board"), "image_revision": self.revision(),
                "linus_revision": subprocess.run(["git", "-C", str(WS), "rev-parse", "--short", "HEAD"],
                                                 capture_output=True, text=True).stdout.strip()}
        print(f"uw hil pi bench: {self.t['name']}, {minutes:g} min; ArduSub {head['firmware']}, image "
              f"{head['image_revision']}; fly now (Cockpit: MANUAL, then DEPTH_HOLD)")
        ping = Ping(self.t["host"])
        bag, recording = None, False
        try:
            recording = record and self.record_start()

            def extra() -> dict:
                nonlocal bag
                if recording:
                    bag = self.record_stop()
                return {**head, "ping_ms": ping.stop(), "bag": bag}

            stem = self.measure(minutes, every_s, tag="_bench", ping_first=False, extra=extra)
        finally:
            ping.stop()
            if recording and bag is None and self._bag_pids():
                self.record_stop()
        summary = json.loads(stem.with_suffix(".json").read_text())
        p = summary.get("ping_ms") or {}
        print(f"  ping: {p.get('received')}/{p.get('sent')}, p50 {_fmt(p.get('p50'), '.3f')} / p99 "
              f"{_fmt(p.get('p99'), '.3f')} / max {_fmt(p.get('max'), '.3f')} ms; bag {summary.get('bag')}")
        if recording and pull and summary.get("bag"):
            from . import logs
            logs.pull(self.t, argparse.Namespace(dry_run=False, only="bags"))
        return 0


class Ping:
    """`ping -i 0.2` in the background for the whole run; ``stop()`` -> sent, received, loss and RTT percentiles."""

    def __init__(self, host: str):
        self.p = subprocess.Popen(["ping", "-n", "-i", "0.2", host], stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL, text=True)
        self.result: dict | None = None

    def stop(self) -> dict:
        if self.result is None:
            self.p.send_signal(signal.SIGINT)
            out = self.p.communicate(timeout=10)[0]
            self.result = parse_ping(out)
        return self.result


def parse_ping(out: str) -> dict:
    import re
    times = sorted(float(m) for m in re.findall(r"time=([\d.]+) ms", out))
    m = re.search(r"(\d+) packets transmitted, (\d+) received", out)
    res: dict = {"sent": int(m.group(1)) if m else None, "received": int(m.group(2)) if m else len(times)}
    if times:
        pick = lambda q: times[min(len(times) - 1, int(q * len(times)))]  # noqa: E731
        res.update(min=times[0], p50=pick(0.5), p99=pick(0.99), max=times[-1], n=len(times))
    return res


def _fmt(v, spec: str) -> str:
    return "-" if v is None else format(v, spec)


# ------------------------------------------------------------------------------------------------ linus only
class Local:
    """SITL x86 4.7.2 and the physics on linus, no Pi: the protocol and the vehicle, for development. Ports out of
    the pool's way and the Pi's: the physics on 127.0.0.1:9012 with its control channel on 9032, SITL instance 3
    (TCP 5790-5793), MAVLink to UDP 14570."""
    PORT, CTL, MAV = 9012, 9032, "udpclient:127.0.0.1:14570"

    def __init__(self, args):
        self.args = args
        self.vehicle = vehicle_of(args)
        self.v = VEHICLES[self.vehicle]
        self.physics = Physics("local", "127.0.0.1", self.PORT, ["--set", f"physics.control.port={self.CTL}"],
                               presets=[*(getattr(args, "preset", None) or []), *self.v["presets"]])
        self.dir = STATE / "local"
        self.sitl_pid = self.dir / "sitl.pid"

    def sitl_running(self) -> int | None:
        try:
            pid = int(self.sitl_pid.read_text())
            cmdline = Path(f"/proc/{pid}/cmdline").read_bytes()
            return pid if self.v["binary"].encode() in cmdline else None
        except (OSError, ValueError):
            return None

    def up(self) -> int:
        if self.physics.pid() is None:
            self.physics.start(self.args.dry_run)
        elif self.physics.world() != self.physics.presets:
            raise RemoteError(f"the physics runs world {self.physics.world() or ['pool']}: `uw hil local down` first")
        if self.sitl_running() is None:
            binary = _sitl_fetch().fetch("x86_64", vehicle={"rov": "sub", "boat": "rover"}[self.vehicle])
            work = self.dir / ("sitl" if self.vehicle == DEFAULT_VEHICLE else self.vehicle)   # the ROV's eeprom
                                                                                                  # stays where it was
            argv = [str(binary), "--model", "JSON:127.0.0.1", "--sim-port-out", str(self.PORT), "-I", "3",
                    "--serial0", self.MAV, "--defaults", str(WS / self.v["parm"]),
                    "--home", "45.0703,7.6869,0,0"]
            # -w (wipe the eeprom at boot) makes ArduRover 4.7.2 exit instead of carrying on: a SITL started with
            # it is simply gone a few seconds later (measured 2026-12-21; ArduSub stays up, so it keeps -w and its
            # start is unchanged). Deleting the file does the same thing, and the defaults are loaded at every boot.
            if self.v.get("wipe", True):
                argv.append("-w")
            if self.v.get("detach"):
                # ArduRover applies the --defaults and then reboots itself, re-executing a few times. That new
                # incarnation dies as soon as the process that started it goes away, whatever we wait for
                # (measured 2026-12-21: every time, with and without -w). `setsid --fork` makes the SITL an orphan
                # from birth, which survives; its pid is then not Popen's, so it is read back from /proc.
                argv = ["setsid", "--fork", *argv]
            print(f"  sitl: (cd {work}) {shlex.join(argv)}"
                  + ("" if self.v.get("wipe", True) else f"\n    (first: rm -f {work / 'eeprom.bin'})"))
            if not self.args.dry_run:
                work.mkdir(parents=True, exist_ok=True)
                if not self.v.get("wipe", True):
                    (work / "eeprom.bin").unlink(missing_ok=True)
                with open(work / "sitl.log", "ab") as log:
                    p = subprocess.Popen(argv, cwd=work, stdout=log, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, start_new_session=True)
                self.sitl_pid.write_text(str(p.pid))
                if self.v.get("detach"):
                    pid = self._find_sitl(timeout_s=15.0)
                    if pid is None:
                        raise RemoteError(f"the SITL did not come up: see {work / 'sitl.log'}")
                    self.sitl_pid.write_text(str(pid))
                else:
                    self._wait_until_settled(p, work / "sitl.log")
        print(f"uw hil local up: {self.v['name']}, MAVLink on udpin:0.0.0.0:14570; fly with\n"
              f"  python3 {self.v['smoke']} --url udpin:0.0.0.0:14570 --simctl 127.0.0.1:{self.CTL}")
        return 0

    def _find_sitl(self, timeout_s: float = 15.0) -> int | None:
        """The pid of a SITL of this vehicle, from /proc: what `setsid --fork` costs us."""
        want = self.v["binary"].encode()
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            for entry in Path("/proc").iterdir():
                if not entry.name.isdigit():
                    continue
                try:
                    cmdline = (entry / "cmdline").read_bytes()
                except OSError:
                    continue
                if want in cmdline and b"--model" in cmdline:
                    return int(entry.name)
            time.sleep(0.25)
        return None

    @staticmethod
    def _wait_until_settled(p, log: Path, quiet_s: float = 8.0, timeout_s: float = 45.0) -> None:
        """Wait until the SITL has stopped rebooting, i.e. its log has been quiet for ``quiet_s``.

        A SITL booted on a fresh eeprom applies the --defaults and reboots itself, more than once. If the process
        that started it goes away while that is happening, the rebooted SITL dies with it and leaves a log ending
        at "Loaded defaults" (measured 2026-12-21 with ArduRover 4.7.2: every time, while holding the parent for a
        few seconds was enough). So we hold it, and say what happened if it dies anyway.
        """
        t_end = time.monotonic() + timeout_s
        size, quiet_since = -1, time.monotonic()
        while time.monotonic() < t_end:
            if p.poll() is not None:
                tail = log.read_text(errors="replace")[-600:]
                raise RemoteError(f"the SITL exited ({p.returncode}) while booting:\n{tail}")
            now = log.stat().st_size
            if now != size:
                size, quiet_since = now, time.monotonic()
            elif time.monotonic() - quiet_since > quiet_s:
                return
            time.sleep(0.25)
        print(f"  sitl: still printing after {timeout_s:.0f} s, going on (see {log})")

    def down(self) -> int:
        pid = self.sitl_running()
        if pid:
            print(f"  sitl: stop pid {pid}")
            if not self.args.dry_run:
                os.kill(pid, signal.SIGTERM)
                self.sitl_pid.unlink(missing_ok=True)
        self.physics.stop(self.args.dry_run)
        return 0

    def status(self) -> int:
        print(f"uw hil local ({self.vehicle}): sitl pid {self.sitl_running()}, physics pid {self.physics.pid()}, "
              f"physics {json.dumps(self.physics.stats())}")
        return 0


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(prog="uw hil", description=__doc__.split("\n\n")[0])
    ap.add_argument("where", choices=["pi", "local"])
    ap.add_argument("action", choices=["status", "setup", "params", "up", "down", "fly", "measure", "bench"])
    ap.add_argument("--target", default="hil-pi", help="pi: hil-pi (the bench Pi) or fakepi (its stand-in on linus)")
    ap.add_argument("--vehicle", choices=sorted(VEHICLES), default=None,
                    help="which vehicle to fly (default: the target's hil.vehicle, else " + DEFAULT_VEHICLE
                         + "): rov = BlueROV2 Heavy on ArduSub, boat = BlueBoat on ArduRover")
    ap.add_argument("--yes", action="store_true", help="do not ask before changing the Pi")
    ap.add_argument("--dry-run", action="store_true", help="print the changes, send nothing")
    ap.add_argument("--minutes", type=float, default=15.0, help="measure, bench: duration (default %(default)s)")
    ap.add_argument("--every", type=float, default=None,
                    help="measure, bench: seconds between samples (default 10, bench 5)")
    ap.add_argument("--no-record", action="store_true", help="bench: no bag")
    ap.add_argument("--isaac", action="store_true",
                    help="pi up/down/status/bench: the physics is Isaac's (`uw pool --preset WORLD --preset hil_pi`): "
                         "not started or stopped here, read over its control channel (hil.simctl, 127.0.0.1:9031)")
    ap.add_argument("--preset", action="append", default=[], metavar="NAME",
                    help="up: the world for the physics, e.g. gate30 (sim/config/pool/presets/*/NAME.yaml); repeatable")
    ap.add_argument("--no-pull", action="store_true", help="bench: leave the bag on the Pi")
    args = ap.parse_args(argv)
    try:
        if args.where == "local":
            loc = Local(args)
            act = {"up": loc.up, "down": loc.down, "status": loc.status}.get(args.action)
            if act is None:
                print(f"uw hil local: {args.action} is for `uw hil pi`", file=sys.stderr)
                return 2
            return act()
        pi = Pi(targets.load(args.target), args)
        if args.action == "measure":
            pi.measure(args.minutes, args.every or 10.0)
            return 0
        if args.action == "bench":
            return pi.bench(args.minutes, args.every or 5.0, record=not args.no_record, pull=not args.no_pull)
        return getattr(pi, args.action)()
    except (RemoteError, targets.TargetError, blueos.BlueOSError) as e:
        print(f"uw hil: {e}", file=sys.stderr)
        return 1
