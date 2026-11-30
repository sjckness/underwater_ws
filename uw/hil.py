"""`uw hil`: the HIL on the bench Raspberry Pi 5 (docs/HIL_PI.md). ArduSub SITL runs on the Pi under BlueOS 1.4.7
(board SITL, frame JSON); the physics runs here; our extension relays the JSON link between the two.

    uw hil pi status   [--target hil-pi|fakepi]         read-only: physics, relay, board, frame, firmware, heartbeat
    uw hil pi setup    [--target T] [--yes] [--dry-run]  once: SITL firmware (pinned 4.7.2), frame JSON, board SITL
    uw hil pi params   [--target T] [--yes] [--dry-run]  once: deploy/hil/pi/sitl.parm into SITL's eeprom, restart
    uw hil pi up       [--target T] [--yes] [--dry-run]  physics here, relay on the Pi, SITL restarted with them
    uw hil pi down     [--target T] [--yes] [--dry-run]  relay and physics off (the board stays SITL)
    uw hil pi fly      [--target T]                      sim/tools/pool_smoke.py through BlueOS: refuses unless SITL
    uw hil pi measure  [--target T] [--minutes 15]       CPU, temperature, throttling, link: output/hil_pi/<stamp>.*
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
SITL_PARM = WS / "deploy" / "hil" / "pi" / "sitl.parm"
VERSION = "4.7.2"


def confirm(question: str, yes: bool) -> bool:
    if yes:
        return True
    if not sys.stdin.isatty():
        print("uw hil: not a terminal and no --yes: stopping", file=sys.stderr)
        return False
    return input(f"{question} [y/N] ").strip().lower() in ("y", "yes", "s", "si", "sì")


def _sitl_fetch():
    sys.path.insert(0, str(WS / "deploy" / "hil" / "pi"))
    import sitl_fetch  # noqa: E402 - a script folder, not a package
    return sitl_fetch


# ------------------------------------------------------------------------------------------------ the physics
class Physics:
    """vehicles.common.physics_proc with the hil_pi preset, as a background process of this host."""

    def __init__(self, name: str, bind: str, port: int, extra: list[str] = ()):
        self.dir = STATE / name
        self.bind, self.port, self.extra = bind, int(port), list(extra)
        self.pidfile, self.log, self.stats_file = self.dir / "physics.pid", self.dir / "physics.log", self.dir / "physics.json"

    def pid(self) -> int | None:
        try:
            pid = int(self.pidfile.read_text())
            cmd = Path(f"/proc/{pid}/cmdline").read_bytes()
        except (OSError, ValueError):
            return None
        return pid if b"vehicles.common.physics_proc" in cmd else None

    def stats(self) -> dict | None:
        try:
            st = json.loads(self.stats_file.read_text())
        except (OSError, ValueError):
            return None
        st["age_s"] = time.time() - st.get("wall", 0)
        return st

    def start(self, dry: bool = False) -> int:
        argv = [sys.executable, "-m", "vehicles.common.physics_proc", "--preset", "hil_pi",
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
        self.physics = Physics(t["name"], self.h.get("physics_bind", "192.168.2.1"), self.h.get("physics_port", 9002))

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
        hb = blueos.message(self.url, "HEARTBEAT")
        f["heartbeat"] = bool(hb and hb.get("message"))
        if f["heartbeat"]:
            f["armed"] = bool(int(hb["message"]["base_mode"]["bits"]) & 128)
        f["extension"] = self.extension_running()
        f["relay"] = self.relay_stats()
        f["physics"] = self.physics.stats() if self.physics.pid() else None
        return f

    def require_sitl(self) -> None:
        f = self.facts()
        if not f.get("sitl_board"):
            raise RemoteError(f"BlueOS on {self.url} does not run the SITL board ({f.get('board')}): refusing "
                              "(`uw hil pi setup` switches it)")
        if f.get("sitl_model") not in (None, "JSON"):
            raise RemoteError(f"SITL runs --model {f['sitl_model']}, not JSON: `uw hil pi setup` sets the frame")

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
        """Once per Pi: the pinned SITL firmware, the JSON frame, the SITL board. Each step asked."""
        platform = self.h.get("sitl_platform", "armhf")
        binary = _sitl_fetch().fetch(platform)
        print(f"uw hil pi setup: {self.t['name']}, ArduSub SITL {VERSION} {platform} ({binary})")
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
        print("uw hil pi setup: done. Next: `uw hil pi up`, then `uw hil pi params` once (FRAME_CONFIG 2 ...)")
        return 0

    def params(self) -> int:
        """deploy/hil/pi/sitl.parm into the running SITL (its own eeprom.bin), the ones that differ, then a restart."""
        self.require_sitl()
        want = blueos.read_params_file(SITL_PARM)
        diff = {}
        for name, value in want.items():
            cur = blueos.read_param(self.url, name)
            print(f"  {name:<16} {cur!s:>10} -> {value:g}" + ("" if cur is not None and abs(cur - value) < 1e-6 else "  *"))
            if cur is None or abs(cur - value) > 1e-6:
                diff[name] = value
        if not diff:
            print("uw hil pi params: SITL already has deploy/hil/pi/sitl.parm")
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
        if fresh:
            self.physics.start(self.args.dry_run)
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
            ps, hb = self.physics.stats(), blueos.message(self.url, "HEARTBEAT")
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
        self.physics.stop(self.args.dry_run)
        print("  (SITL now waits for its physics and prints 'resending servos' every second: harmless)")
        return 0

    def fly(self) -> int:
        """sim/tools/pool_smoke.py against the Pi's SITL through BlueOS's MAVLink, with the physics' control channel
        here. It ARMS: only ever against the SITL board."""
        self.require_sitl()
        url = self.h.get("mavlink_url") or f"udpout:{self.t['host']}:14660"
        argv = [sys.executable, str(WS / "sim" / "tools" / "pool_smoke.py"), "--url", url, "--simctl", "127.0.0.1:9031"]
        print(f"uw hil pi fly: {shlex.join(argv)}")
        return subprocess.run(argv, cwd=WS).returncode

    def sample(self) -> dict:
        """One row of `measure`: the Pi's load, temperature, throttling, the SITL process and our container, the link."""
        r = self.r
        row: dict = {"wall": time.time()}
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
        rel, phy = self.relay_stats() or {}, self.physics.stats() or {}
        for k in ("p50", "p99", "max"):
            row[f"relay_rtt_{k}_ms"] = (rel.get("rtt_ms") or {}).get(k)
        row.update(relay_rate_hz=rel.get("rate_hz"), relay_resends=rel.get("resends"), physics_rate_hz=phy.get("rate_hz"),
                   physics_rtf=phy.get("rtf"), physics_dup=phy.get("dup"), physics_missed=phy.get("missed"),
                   physics_resets=phy.get("resets"), physics_stalls=phy.get("stalls"),
                   physics_step_p50_ms=(phy.get("step_ms") or {}).get("p50"))
        return row

    def measure(self, minutes: float, every_s: float = 10.0) -> int:
        out_dir = WS / "output" / "hil_pi"
        out_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y-%m-%d_%H%M%S")
        rows = []
        ping = subprocess.run(["ping", "-c", "50", "-i", "0.2", "-q", self.t["host"]], capture_output=True, text=True)
        ping_line = (ping.stdout.strip().splitlines() or [""])[-1]
        print(f"uw hil pi measure: {minutes:g} min every {every_s:g} s; ping {self.t['host']}: {ping_line}")
        t_end = time.time() + 60 * minutes
        while time.time() < t_end:
            t0 = time.time()
            row = self.sample()
            rows.append(row)
            print("  " + ", ".join(f"{k} {_fmt(v, '.2f') if isinstance(v, float) else v}" for k, v in row.items()
                                   if k != "wall"))
            time.sleep(max(0.0, every_s - (time.time() - t0)))
        keys = sorted({k for r in rows for k in r})
        with open(out_dir / f"{stamp}.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(rows)
        summary = {"target": self.t["name"], "minutes": minutes, "ping": ping_line, "samples": len(rows)}
        for k in keys:
            vals = [r[k] for r in rows if isinstance(r.get(k), (int, float)) and k != "wall"]
            if vals:
                summary[k] = {"mean": sum(vals) / len(vals), "max": max(vals), "min": min(vals)}
        summary["throttled"] = sorted({r.get("throttled") for r in rows if r.get("throttled")})
        (out_dir / f"{stamp}.json").write_text(json.dumps(summary, indent=1))
        print(f"uw hil pi measure: {out_dir / stamp}.csv and .json")
        return 0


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
        self.physics = Physics("local", "127.0.0.1", self.PORT, ["--set", f"physics.control.port={self.CTL}"])
        self.dir = STATE / "local"
        self.sitl_pid = self.dir / "sitl.pid"

    def sitl_running(self) -> int | None:
        try:
            pid = int(self.sitl_pid.read_text())
            return pid if b"ardusub" in Path(f"/proc/{pid}/cmdline").read_bytes() else None
        except (OSError, ValueError):
            return None

    def up(self) -> int:
        if self.physics.pid() is None:
            self.physics.start(self.args.dry_run)
        if self.sitl_running() is None:
            binary = _sitl_fetch().fetch("x86_64")
            work = self.dir / "sitl"
            argv = [str(binary), "--model", "JSON:127.0.0.1", "--sim-port-out", str(self.PORT), "-I", "3",
                    "--serial0", self.MAV, "--defaults", str(SITL_PARM), "--home", "45.0703,7.6869,0,0", "-w"]
            print(f"  sitl: (cd {work}) {shlex.join(argv)}")
            if not self.args.dry_run:
                work.mkdir(parents=True, exist_ok=True)
                with open(work / "sitl.log", "ab") as log:
                    p = subprocess.Popen(argv, cwd=work, stdout=log, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, start_new_session=True)
                self.sitl_pid.write_text(str(p.pid))
        print("uw hil local up: MAVLink on udpin:0.0.0.0:14570; fly with\n"
              f"  python3 sim/tools/pool_smoke.py --url udpin:0.0.0.0:14570 --simctl 127.0.0.1:{self.CTL}")
        return 0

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
        print(f"uw hil local: sitl pid {self.sitl_running()}, physics pid {self.physics.pid()}, "
              f"physics {json.dumps(self.physics.stats())}")
        return 0


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(prog="uw hil", description=__doc__.split("\n\n")[0])
    ap.add_argument("where", choices=["pi", "local"])
    ap.add_argument("action", choices=["status", "setup", "params", "up", "down", "fly", "measure"])
    ap.add_argument("--target", default="hil-pi", help="pi: hil-pi (the bench Pi) or fakepi (its stand-in on linus)")
    ap.add_argument("--yes", action="store_true", help="do not ask before changing the Pi")
    ap.add_argument("--dry-run", action="store_true", help="print the changes, send nothing")
    ap.add_argument("--minutes", type=float, default=15.0, help="measure: duration (default %(default)s)")
    ap.add_argument("--every", type=float, default=10.0, help="measure: seconds between samples")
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
            return pi.measure(args.minutes, args.every)
        return getattr(pi, args.action)()
    except (RemoteError, targets.TargetError, blueos.BlueOSError) as e:
        print(f"uw hil: {e}", file=sys.stderr)
        return 1
