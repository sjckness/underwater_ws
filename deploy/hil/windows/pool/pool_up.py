"""The pool on the Work machine in one command (M12): checks, one-time setup, assets, then run_pool.bat.

    pool.bat                    (repo root; runs this file with the Isaac environment's Python)
    pool.bat --gui              every option after the ones below goes to `uw pool` (--gui, --preset turbid, ...)
    pool.bat --check            only report what is ready and what is not; change nothing
    pool.bat --no-props         do not fetch the COCO objects' models (the pool draws boxes in their place)
    pool.bat --no-cockpit       do not open Cockpit
    pool.bat --no-isaac         the physics process alone instead of Isaac (no GPU, no camera); pool.bat adds it by
                                itself on a PC without an Isaac environment
    pool.bat --test             --no-isaac, then BlueOS and the DVL configured, `stack.sh status` and the automatic
                                flight (`stack.sh smoke --dvl`): report in output/pool/test, exit code 0 only if it passed
    pool.bat --bench            how well this PC runs it, in about 3 minutes (pool_bench.py; bench.bat is the same): real
                                time, the reserve, Isaac's frames where it is installed. Exit code 0 only above the minimum
    pool.bat --setup            the setup and the images, without starting anything (install.bat calls this)

What it does, each step only when needed, so that the second run goes straight to the pool:
 1. the repo: the files WSL reads must have LF line endings (fixed by re-checkout when `git status` is clean);
 2. WSL: version 2, with mirrored networking on Windows 11 22H2 and later, behind its NAT on Windows 10 (below, "Two
    networks"); %UserProfile%\\.wslconfig gets the keys of wslconfig.example or wslconfig.win10.example that it lacks,
    then `wsl --shutdown`); the distribution UW_WSL_DISTRO (Ubuntu-24.04), installed if missing, with a user of its
    own and no questions (provision_wsl.sh; a distribution that was there keeps its user and its sudo password);
 3. inside it, Docker Engine and systemd: setup_blueos_wsl.sh, restarting the distribution when that script asks for it
    (systemd just enabled, the docker group just joined);
 4. the Windows ports the stack and Isaac need (BlueOS's 80 and 8000 first);
 5. the 3-D models: the ROV (vehicles/bluerov2_heavy/fetch_bluerov2.py) and the COCO objects (sim/tools/fetch_props.py);
 6. Cockpit: the desktop app if installed (UW_COCKPIT, or the usual install folders), else BlueOS in the browser;
 7. run_pool.bat: the WSL stack up, a fresh SITL, BlueOS and the DVL configured in the background, Isaac.

Two networks. Mirrored: Windows and WSL share 127.0.0.1 and everything listens there. NAT: they do not, so the physics,
the emulated A50 and the control channel listen on Windows' side of WSL's virtual network, with a firewall rule for it
(asked once), and stack.sh sends SITL and the DVL extension there. The address is read from WSL at every start.

Windows only for the actions; the decisions are plain functions (tests/test_pool_up.py runs them on linus).
Standard library only: it runs before anything else is known to be installed.
"""
from __future__ import annotations

import argparse
import base64
import contextlib
import ipaddress
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path
from typing import NamedTuple

REPO = Path(__file__).resolve().parents[4]
HERE = Path(__file__).resolve().parent
DISTRO = os.environ.get("UW_WSL_DISTRO", "Ubuntu-24.04")
WSLCONFIG = Path(os.environ.get("USERPROFILE", str(Path.home()))) / ".wslconfig"
MIRRORED_BUILD = 22621                           # Windows 11 22H2: the first with WSL's mirrored networking
DOCKER_NET = ipaddress.ip_network("172.31.250.0/24")       # compose.yaml's bridge; WSL's NAT picks its own 172.x range
# NAT only: who may come in from WSL. The sockets listen on WSL's virtual adapter alone, never on the LAN's
FIREWALL = {"uw-pool-wsl-udp": ("UDP", "9002"), "uw-pool-wsl-tcp": ("TCP", "8061,16171,9020,9031")}
# Where Windows keeps the rules added on this PC, one value per rule, named as New-NetFirewallRule's -Name
FIREWALL_RULES = r"HKLM\SYSTEM\CurrentControlSet\Services\SharedAccess\Parameters\FirewallPolicy\FirewallRules"
# What the WSL side reads from this checkout (CRLF there breaks bash and the SITL entrypoint)
LF_PATHS = ("deploy/docker", "deploy/hil/windows/pool")
# Windows ports: BlueOS in WSL's host network (mirrored) and the Isaac side
STACK_PORTS = {80: "BlueOS", 8000: "BlueOS ardupilot-manager", 8654: "mediamtx RTSP", 8889: "mediamtx WebRTC",
               14551: "BlueOS MAVLink"}
ISAAC_PORTS = {9002: "physics (UDP)", 16171: "A50 emulated", 8061: "A50 HTTP API", 9020: "control channel"}
ROV_ASSET = REPO / "vehicles" / "bluerov2_heavy" / "assets" / "bluerov2_heavy.usd"
COCKPIT_CANDIDATES = (r"%LOCALAPPDATA%\Programs\Cockpit\Cockpit.exe", r"%ProgramFiles%\Cockpit\Cockpit.exe",
                      r"%LOCALAPPDATA%\Programs\cockpit\Cockpit.exe")


# ------------------------------------------------------------------------------------------------ decisions

def decode(raw: bytes) -> str:
    """wsl.exe writes UTF-16LE (with NULs between the letters) for its own messages, UTF-8 for a Linux command's."""
    if b"\x00" in raw:
        return raw.decode("utf-16-le", errors="replace").replace("﻿", "")
    return raw.decode("utf-8", errors="replace")


def wsl_major_version(text: str) -> int | None:
    """``wsl --version``'s first line, "WSL version: 2.3.26.0" (localised label, so only the number counts)."""
    m = re.search(r"(\d+)\.\d+\.\d+", text)
    return int(m.group(1)) if m else None


def distros(text: str) -> list[str]:
    """``wsl -l -q``: one name per line."""
    return [ln.strip() for ln in text.splitlines() if ln.strip()]


def merge_wslconfig(current: str | None, example: str) -> tuple[str, list[str]]:
    """The .wslconfig with every key of the example present: a missing file becomes the example; an existing one
    keeps its own keys and values and gets the missing ones appended to their section (created if absent).
    Returns (text, the keys added as "section.key")."""
    if current is None:
        return example, ["(the whole example)"]

    def keys(text):
        out, sec = {}, None
        for ln in text.splitlines():
            s = ln.strip()
            if s.startswith("[") and s.endswith("]"):
                sec = s[1:-1].strip().lower()
                out.setdefault(sec, {})
            elif sec is not None and "=" in s and not s.startswith(("#", ";")):
                k, v = s.split("=", 1)
                out[sec][k.strip().lower()] = (k.strip(), v.strip())
        return out

    have, want = keys(current), keys(example)
    lines = current.splitlines()
    added = []
    for sec, kv in want.items():
        missing = [orig for k, orig in kv.items() if k not in have.get(sec, {})]
        if not missing:
            continue
        added += [f"{sec}.{k}" for k, _ in missing]
        new = [f"{k}={v}" for k, v in missing]
        idx = next((i for i, ln in enumerate(lines) if ln.strip().lower() == f"[{sec}]"), None)
        if idx is None:
            lines += ["", f"[{sec}]"] + new
        else:
            end = idx + 1
            while end < len(lines) and not lines[end].strip().startswith("["):
                end += 1
            while end > idx + 1 and not lines[end - 1].strip():
                end -= 1
            lines[end:end] = new
    return "\n".join(lines) + "\n", added


def networking_mode(wslconfig: str) -> str | None:
    """``[wsl2] networkingMode`` of a .wslconfig, as written (None when absent)."""
    sec = None
    for ln in wslconfig.splitlines():
        s = ln.strip()
        if s.startswith("[") and s.endswith("]"):
            sec = s[1:-1].strip().lower()
        elif sec == "wsl2" and "=" in s and not s.startswith(("#", ";")):
            k, v = s.split("=", 1)
            if k.strip().lower() == "networkingmode":
                return v.strip()
    return None


class Net(NamedTuple):
    """How Windows and WSL reach each other: ``stack.sh ready``."""
    mode: str                                    # mirrored | nat | what else wslinfo says
    host: str                                    # Windows as seen from WSL: 127.0.0.1 when mirrored
    guest: str = ""                              # WSL's own address/prefix

    @property
    def nat(self) -> bool:
        return self.mode == "nat"

    def problem(self) -> tuple[str, str] | None:
        """(what, how to fix it), or None when the pool can run on this network."""
        if self.mode not in ("mirrored", "nat"):
            return (f"WSL networking is {self.mode or 'unknown'}",
                    "the pool needs mirrored (Windows 11 22H2 or later) or nat: networkingMode in "
                    f"{WSLCONFIG}, then `wsl --shutdown`")
        if self.nat:
            try:
                ipaddress.IPv4Address(self.host)
                wsl_net = ipaddress.ip_interface(self.guest).network
            except ValueError:
                return f"WSL has no network (Windows {self.host or '?'}, WSL {self.guest or '?'})", "`wsl --shutdown`, then again"
            if wsl_net.overlaps(DOCKER_NET):
                return (f"WSL picked the network {wsl_net}, which contains the one of the pool's containers ({DOCKER_NET})",
                        "restart Windows: WSL picks another one")
        return None

    def args(self, control_only: bool = False) -> list[str]:
        """The physics' options for this network. ``control_only``: the HIL, whose packets come from the Pi's cable."""
        if not self.nat:
            return []
        control = ["--set", f"physics.control.bind=[127.0.0.1,{self.host}]"]
        if control_only:
            return control
        return ["--set", f"physics.bind={self.host}", "--set", f"dvl.device.bind={self.host}", *control]


def parse_net(ready: str) -> Net:
    kv = dict(ln.strip().split("=", 1) for ln in ready.splitlines() if "=" in ln)
    return Net(kv.get("MODE", "").lower(), kv.get("HOST", ""), kv.get("GUEST", ""))


def wslconfig_example(build: int, current: str | None) -> str:
    """The file name of the example for this Windows; a networkingMode=nat the user chose on Windows 11 stays."""
    mode = networking_mode(current or "")
    if build >= MIRRORED_BUILD and (mode is None or mode.lower() == "mirrored"):
        return "wslconfig.example"
    return "wslconfig.win10.example"


def encoded(script: str) -> str:
    """For powershell -EncodedCommand: no quoting between Python, the outer PowerShell and the elevated one."""
    return base64.b64encode(script.encode("utf-16-le")).decode()


def crlf_files(ls_files_eol: str) -> list[str]:
    """``git ls-files --eol``: the files checked out with CRLF that .gitattributes does not want so (.bat and .ps1 are)."""
    out = []
    for ln in ls_files_eol.splitlines():
        info, sep, path = ln.partition("\t")                 # "i/lf w/crlf attr/text eol=lf<TAB>path"
        parts = info.split()
        if sep and len(parts) >= 2 and parts[0] == "i/lf" and parts[1] == "w/crlf" and "eol=crlf" not in parts:
            out.append(path.strip())
    return out


def listening_ports(netstat: str, also: str = "127.0.0.1") -> dict[int, str]:
    """``netstat -ano``: local port -> PID, for listening TCP sockets and bound UDP ones on any, loopback or ``also``."""
    out = {}
    for ln in netstat.splitlines():
        p = ln.split()
        if len(p) >= 4 and p[0] in ("TCP", "UDP"):
            addr = p[1]
            host, _, port = addr.rpartition(":")
            if host not in ("0.0.0.0", "127.0.0.1", "[::]", "[::1]", also) or not port.isdigit():
                continue
            if p[0] == "TCP" and (len(p) < 5 or p[3] != "LISTENING"):
                continue
            out[int(port)] = p[-1]
    return out


def no_isaac_args(pool_args: list[str]) -> list[str]:
    """The options that only `uw pool` (Isaac) knows, among those that would go to the physics process."""
    return [a for a in pool_args if a.split("=")[0] in ("--gui", "--view", "--stats-file", "--headless")]


def missing_props(cfg_text_ids: list[str], props_dir: Path) -> list[str]:
    return [i for i in cfg_text_ids if not (props_dir / i / f"{i}.usd").is_file()]


# -------------------------------------------------------------------------------------------------- actions

class Step:
    def __init__(self, check_only: bool):
        self.check_only = check_only
        self.problems: list[str] = []

    def ok(self, what: str) -> None:
        print(f"[pool] ok    {what}", flush=True)

    def do(self, what: str) -> bool:
        """Announce an action; False in --check mode (the caller then only records it)."""
        print(f"[pool] {'TODO ' if self.check_only else 'fix  '} {what}", flush=True)
        if self.check_only:
            self.problems.append(what)
        return not self.check_only

    def fail(self, what: str, how: str) -> None:
        print(f"[pool] FAIL  {what}\n             {how}", flush=True)
        raise SystemExit(1)


def run(cmd, **kw) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, capture_output=True, **kw)


def wsl(*args, distro: str | None = DISTRO, interactive: bool = False) -> subprocess.CompletedProcess:
    cmd = ["wsl"] + (["-d", distro] if distro else []) + list(args)
    if interactive:                                      # sudo prompts, the distro's first-user dialogue
        return subprocess.run(cmd)
    return run(cmd)


def wsl_script(*args: str, user: str | None = None, interactive: bool = False) -> subprocess.CompletedProcess:
    """`bash <repo script> <plain words>` in the distribution. Only plain words: what follows `--` is parsed again by a
    shell inside WSL, so a `$(...)` or a quote in an argument would not arrive as written."""
    return wsl(*(["-u", user] if user else []), "--cd", str(REPO), "--", "bash", *args, interactive=interactive)


STACK = "deploy/hil/windows/pool/stack.sh"


def ps(script: str) -> subprocess.CompletedProcess:
    return run(["powershell", "-NoProfile", "-EncodedCommand", encoded(script)])


def ps_admin(script: str) -> bool:
    """Run one PowerShell line as administrator (Windows asks). True if it succeeded."""
    inner = encoded(f"$ErrorActionPreference = 'Stop'; {script}")
    r = ps("$p = Start-Process powershell -Verb RunAs -Wait -PassThru -WindowStyle Hidden -ArgumentList "
           f"'-NoProfile','-EncodedCommand','{inner}'; exit $p.ExitCode")
    return r.returncode == 0


def rule_ok(*names: str) -> bool:
    """Are these firewall rules there? Read in the registry, which every user may read: Windows 10 refuses
    Get-NetFirewallRule to a user who is not elevated (access denied), so the rules looked missing at every start."""
    return all(run(["reg", "query", FIREWALL_RULES, "/v", n]).returncode == 0 for n in names)


def check_repo(st: Step) -> None:
    if shutil.which("git") is None:
        print("[pool] note  git is not on PATH: line endings not checked (README §2.2)", flush=True)
        return
    eol = run(["git", "ls-files", "--eol", *LF_PATHS], cwd=REPO)
    bad = crlf_files(decode(eol.stdout))
    if not bad:
        st.ok("line endings (LF where WSL reads)")
        return
    dirty = decode(run(["git", "status", "--porcelain"], cwd=REPO).stdout).strip()
    if dirty:
        st.fail(f"{len(bad)} files with CRLF ({bad[0]}, ...) and local changes in the checkout",
                "commit nothing on the Work: save the changes elsewhere, then `git rm -rq --cached .` and "
                "`git reset -q --hard` (deploy/hil/windows/pool/README.md, 'Fine riga')")
    if st.do(f"{len(bad)} files with CRLF: checking them out again with LF (.gitattributes)"):
        run(["git", "rm", "-rq", "--cached", "."], cwd=REPO)
        run(["git", "reset", "-q", "--hard"], cwd=REPO)


def check_wsl(st: Step) -> None:
    v = wsl_major_version(decode(run(["wsl", "--version"]).stdout))
    if v is None or v < 2:
        st.fail(f"WSL {v or 'too old'}: the store version 2.x is needed", "`wsl --update` (as administrator), then again")
    st.ok(f"WSL {v}")
    current = WSLCONFIG.read_text(encoding="utf-8-sig") if WSLCONFIG.is_file() else None
    name = wslconfig_example(sys.getwindowsversion().build, current)
    text, added = merge_wslconfig(current, (HERE / name).read_text(encoding="utf-8"))
    if not added:
        st.ok(f"{WSLCONFIG} ({name})")
    elif st.do(f"{WSLCONFIG}: adding {', '.join(added)}; then wsl --shutdown"):
        if current is not None:
            shutil.copyfile(WSLCONFIG, WSLCONFIG.parent / ".wslconfig.bak")
        WSLCONFIG.write_text(text, encoding="utf-8")
        run(["wsl", "--shutdown"])
    names = distros(decode(run(["wsl", "-l", "-q"]).stdout))
    if DISTRO not in names:
        if st.do(f"the WSL distribution {DISTRO}: installing it (a download of a few hundred MB)"):
            subprocess.run(["wsl", "--install", "-d", DISTRO, "--no-launch"])
            if DISTRO not in distros(decode(run(["wsl", "-l", "-q"]).stdout)):
                st.fail(f"{DISTRO} is not installed", "`wsl --install -d Ubuntu-24.04`, create the user, then again")
            r = wsl_script("deploy/hil/windows/pool/provision_wsl.sh", user="root")
            if r.returncode != 0:
                st.fail(f"{DISTRO}: its user was not created", decode(r.stdout + r.stderr).strip()[-400:])
            run(["wsl", "--terminate", DISTRO])
    else:
        st.ok(f"distribution {DISTRO}")


def docker_ready() -> tuple[bool, Net | None]:
    """(Docker usable in the distribution, its network; None when the distribution did not answer)."""
    out = decode(wsl_script(STACK, "ready").stdout)
    return "DOCKER_OK" in out, parse_net(out) if "MODE=" in out else None


def check_docker(st: Step) -> Net | None:
    """Docker and systemd in the distribution; the network it is on (None only in --check, when it does not answer)."""
    for attempt in range(4):
        ready, net = docker_ready()
        if net is not None and net.problem():
            st.fail(*net.problem())
        if ready:
            st.ok("Docker Engine and systemd in WSL")
            return net
        if not st.do("Docker and systemd in WSL: setup_blueos_wsl.sh (sudo may ask for the WSL password)"):
            return net
        wsl_script("deploy/hil/windows/pool/setup_blueos_wsl.sh", interactive=True)
        print(f"[pool]       restarting {DISTRO} (systemd, the docker group)", flush=True)
        run(["wsl", "--terminate", DISTRO])
        time.sleep(3)
    st.fail("Docker is still not usable in WSL", "run `bash deploy/hil/windows/pool/setup_blueos_wsl.sh` in the "
            "distribution and read its messages")


def check_network(st: Step, net: Net | None) -> None:
    if net is None:
        return
    if not net.nat:
        st.ok("network: mirrored, Windows and WSL share 127.0.0.1")
        return
    st.ok(f"network: NAT, Windows is {net.host} for WSL")
    if rule_ok(*FIREWALL):
        st.ok("firewall: WSL may reach the physics and the DVL")
    elif st.do("firewall: letting WSL reach the physics and the DVL (Windows asks for permission, once)"):
        rules = "; ".join(f"Remove-NetFirewallRule -Name {n} -ErrorAction SilentlyContinue; New-NetFirewallRule -Name {n} "
                          f"-DisplayName 'uw pool: from WSL ({proto})' -Direction Inbound -Protocol {proto} -LocalPort {ports} "
                          "-RemoteAddress LocalSubnet -Profile Any -Action Allow" for n, (proto, ports) in FIREWALL.items())
        if not ps_admin(rules):
            st.fail("the firewall rules were not added", "run it again and answer yes: without them WSL cannot reach the physics")


def check_ports(st: Step, net: Net | None) -> None:
    held = listening_ports(decode(run(["netstat", "-ano"]).stdout), net.host if net else "127.0.0.1")
    stack_up = DISTRO in distros(decode(run(["wsl", "-l", "-q"]).stdout)) and wsl_script(STACK, "is-up").returncode == 0
    for port, what in {**({} if stack_up else STACK_PORTS), **ISAAC_PORTS}.items():
        if port in held:
            pid = held[port]
            name = decode(run(["tasklist", "/fi", f"pid eq {pid}", "/fo", "csv", "/nh"]).stdout).split(",")[0]
            st.fail(f"port {port} ({what}) is taken on Windows by PID {pid} {name}",
                    "close that program (or `uw pool` still running?); for 80 see deploy/hil/windows/pool/README.md §5. "
                    "Nothing is uninstalled or disabled for you")
    st.ok("Windows ports free" + (" (the stack is already up)" if stack_up else ""))


def uw_py(args: list[str]) -> int:
    """`python -m uw py ...` in the native runtime, as run_pool.bat sets it up."""
    env = dict(os.environ, UW_RUNTIME="native", UW_PYTHON=sys.executable, OMNI_KIT_ACCEPT_EULA="YES",
               PIP_CONFIG_FILE="nul")
    return subprocess.run([sys.executable, "-m", "uw", "py", *args], cwd=REPO, env=env).returncode


def placed_object_ids() -> list[str]:
    sys.path.insert(0, str(REPO))
    from physics.pool_geometry import placed_objects
    from uw import config
    return sorted({pl["id"] for pl, _ in placed_objects(config.load(config.POOL_CONFIG, profile="workstation"))})


def check_assets(st: Step, props: bool) -> None:
    if ROV_ASSET.is_file():
        st.ok("the ROV's 3-D model")
    elif st.do("the ROV's 3-D model: vehicles/bluerov2_heavy/fetch_bluerov2.py (network, a minute)"):
        if uw_py(["vehicles/bluerov2_heavy/fetch_bluerov2.py"]) != 0:
            print("[pool] WARN  the ROV model did not convert: the pool shows a box instead", flush=True)
    if not props:
        return
    ids = missing_props(placed_object_ids(), REPO / "assets" / "props")
    if not ids:
        st.ok("the COCO objects' models")
    elif st.do(f"the COCO objects' models ({', '.join(ids)}): sim/tools/fetch_props.py (network, Kit, a few minutes)"):
        if uw_py(["sim/tools/fetch_props.py", *ids]) != 0:
            print("[pool] WARN  some objects did not convert: boxes stand in for them", flush=True)


def find_cockpit() -> Path | None:
    for c in ([os.environ["UW_COCKPIT"]] if os.environ.get("UW_COCKPIT") else []) + list(COCKPIT_CANDIDATES):
        p = Path(os.path.expandvars(c))
        if p.is_file():
            return p
    return None


def open_cockpit(st: Step) -> None:
    exe = find_cockpit()
    if exe is not None:
        st.ok(f"Cockpit: {exe} (vehicle address 127.0.0.1, Settings > General, once)")
        if not st.check_only:
            # its log, several lines a second, would cover ours in this window
            subprocess.Popen([str(exe)], close_fds=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return
    print("[pool] note  no Cockpit desktop app found (UW_COCKPIT, or install 1.19.0 from github.com/bluerobotics/cockpit/"
          "releases); BlueOS opens in the browser: Extensions > Cockpit > Install", flush=True)
    if not st.check_only:
        os.startfile("http://localhost")  # noqa: S606 - Windows only, the default browser


def physics_env() -> dict:
    return dict(os.environ, PYTHONUTF8="1", PYTHONUNBUFFERED="1")


def stack_step(out: Path, what: str, name: str, *args: str) -> tuple[bool, str]:
    """One of stack.sh's actions, its output in ``out``/<name>.log and its last lines here."""
    print(f"[pool] {what:<5} {name} ...", flush=True)
    r = wsl_script(STACK, *args)
    text = decode(r.stdout) + decode(r.stderr)
    (out / f"{name}.log").write_text(text, encoding="utf-8")
    return r.returncode == 0, text


@contextlib.contextmanager
def physics_process(log: Path, pool_args: list[str]):
    """The physics on its own, without Isaac, until the end of the block."""
    with open(log, "wb") as f:
        p = subprocess.Popen([sys.executable, "-m", "vehicles.common.physics_proc", "--profile", "workstation", *pool_args],
                             cwd=REPO, env=physics_env(), stdin=subprocess.DEVNULL, stdout=f, stderr=subprocess.STDOUT)
        try:
            yield p
        finally:
            if p.poll() is None:
                p.terminate()
                p.wait(10)


def run_test(pool_args: list[str]) -> int:
    """The functional test without Isaac: the stack, a fresh ArduSub, the physics process here, BlueOS and the DVL
    configured, then the automatic flight. Each step's output is in output/pool/test/<step>.log."""
    out = REPO / "output" / "pool" / "test"
    out.mkdir(parents=True, exist_ok=True)
    results: list[tuple[str, bool]] = []

    def step(name: str, *args: str) -> bool:
        ok, text = stack_step(out, "test", name, *args)
        ok = ok and not (name == "status" and status_failures(text))
        results.append((name, ok))
        print("\n".join("             " + ln for ln in text.strip().splitlines()[-24:]), flush=True)
        return ok

    if step("up", "up") and step("restart-sitl", "restart-sitl"):
        with physics_process(out / "physics.log", pool_args) as physics:
            if step("configure", "configure"):
                step("status", "status")
                step("smoke", "smoke", "--dvl")
            results.append(("physics still running", physics.poll() is None))
    ok = len(results) == 6 and all(good for _, good in results)
    lines = [f"  [{'ok' if good else 'FAIL'}] {name}" for name, good in results]
    (out / "summary.txt").write_text("\n".join(lines + ["PASSED" if ok else "FAILED"]) + "\n", encoding="utf-8")
    print("\n".join(["[pool] test result", *lines, f"[pool] {'PASSED' if ok else 'FAILED'}: logs in {out}"]), flush=True)
    return 0 if ok else 1


BENCH = REPO / "output" / "pool" / "bench"


def sample_physics(physics: subprocess.Popen, settle_s: float, seconds: float, wait_s: float = 60.0) -> list[dict]:
    """The running physics' statistics every 2 s for ``seconds``, from ``settle_s`` after ArduSub's first packet."""
    sys.path.insert(0, str(REPO))
    from vehicles.common.simctl_client import SimCtl, SimCtlError
    end = time.monotonic() + wait_s
    while True:                                  # the process needs a moment, ArduSub a few seconds more
        try:
            with SimCtl() as sim:
                if sim.stats()["sitl"]:
                    break
        except (OSError, SimCtlError):
            pass
        if physics.poll() is not None or time.monotonic() > end:
            return []
        time.sleep(1.0)
    time.sleep(settle_s)
    out = []
    with SimCtl() as sim:
        t0 = time.monotonic()
        while time.monotonic() - t0 <= seconds:
            st = sim.stats()
            out.append({"wall": time.monotonic(), "t": sim.hello()["sim_t"], **{k: st[k] for k in ("stalls", "resets", "step_ms")}})
            time.sleep(2.0)
    return out


def run_bench(pool_args: list[str], isaac: bool) -> int:
    """pool_bench.py's three measurements and its verdict; the logs and result.json in output/pool/bench."""
    import pool_bench as pb
    BENCH.mkdir(parents=True, exist_ok=True)
    (BENCH / "result.json").unlink(missing_ok=True)
    print("[pool] bench about 3 minutes: leave the PC alone meanwhile", flush=True)

    def failed(what: str) -> int:
        print(f"[pool] bench FAILED: {what}. `pool.bat --test` says what does not work; logs in {BENCH}", flush=True)
        return 2

    def step(name: str) -> bool:
        ok, text = stack_step(BENCH, "bench", name, name)
        if not ok:
            print("\n".join("             " + ln for ln in text.strip().splitlines()[-12:]), flush=True)
        return ok

    facts = json.loads(decode(ps(pb.FACTS).stdout))
    smi = shutil.which("nvidia-smi")
    nvidia = pb.parse_smi(decode(run([smi, "--query-gpu=name,memory.total", "--format=csv,noheader,nounits"]).stdout)) if smi else None
    if not (step("up") and step("restart-sitl")):
        return failed("the stack did not start")
    with physics_process(BENCH / "live.log", pool_args) as physics:
        if not step("configure"):                # BlueOS and the DVL at work, as in a session
            return failed("BlueOS was not configured")
        print("[pool] bench real time, 40 s ...", flush=True)
        live = pb.speed(sample_physics(physics, 5.0, 40.0))
    try:
        if not step("fast-sitl"):
            return failed("ArduSub did not restart")
        with physics_process(BENCH / "free.log", [*pool_args, "--set", "physics.rtf=0"]) as physics:
            print("[pool] bench as fast as it goes, 20 s ...", flush=True)
            free = pb.speed(sample_physics(physics, 10.0, 20.0))
    finally:
        step("up")                               # ArduSub back to real time (`up` does it at any later start too)
    if live is None or free is None:
        return failed("ArduSub did not talk to the physics all the time")
    frames = None
    if isaac:
        if not step("restart-sitl"):
            return failed("ArduSub did not restart")
        print("[pool] bench Isaac, 2 minutes after its start (the first start compiles shaders for minutes) ...", flush=True)
        env = dict(os.environ, UW_RUNTIME="native", UW_PYTHON=sys.executable, PYTHONUTF8="1", OMNI_KIT_ACCEPT_EULA="YES",
                   PIP_CONFIG_FILE="nul")
        with open(BENCH / "isaac.log", "wb") as log:
            subprocess.run([sys.executable, "-m", "uw", "pool", "--profile", "workstation", "--duration", "120", *pool_args],
                           cwd=REPO, env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT)
        frames = pb.isaac_fps((BENCH / "isaac.log").read_text(encoding="utf-8", errors="replace"))
        if frames is None:
            return failed("Isaac did not draw (isaac.log)")
    ok, lines, data = pb.report(facts, nvidia, live, free, frames)
    (BENCH / "result.json").write_text(json.dumps(data, indent=1), encoding="utf-8")
    print("\n".join(["[pool] bench result", *lines, f"[pool] {'PASSED' if ok else 'BELOW THE MINIMUM'}: details in "
                     f"{BENCH / 'result.json'}"]), flush=True)
    return 0 if ok else 1


def status_failures(text: str) -> list[str]:
    """`stack.sh status`: the links that do not answer; without Isaac nobody publishes the camera, so not that one."""
    return [ln.strip() for ln in text.splitlines() if "[FAIL]" in ln and "camera publishing" not in ln]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="pool.bat", description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--check", action="store_true", help="only report; change nothing")
    ap.add_argument("--no-props", action="store_true", help="do not fetch the COCO objects' models")
    ap.add_argument("--no-cockpit", action="store_true", help="do not open Cockpit")
    ap.add_argument("--no-isaac", action="store_true", help="the physics process alone: no GPU, no camera")
    ap.add_argument("--test", action="store_true", help="without Isaac: everything up, the automatic flight, a report")
    ap.add_argument("--bench", action="store_true", help="how well this PC runs it (about 3 minutes)")
    ap.add_argument("--setup", action="store_true", help="set up and fetch the images, start nothing")
    args, pool_args = ap.parse_known_args(argv)
    args.no_isaac = args.no_isaac or args.test
    if args.no_isaac and no_isaac_args(pool_args):
        raise SystemExit(f"[pool] {' '.join(no_isaac_args(pool_args))}: only with Isaac (here --no-isaac)")
    if os.name != "nt":
        raise SystemExit("pool.bat is for the Work machine (Windows); on linus see docs/pool.md, scenario C")
    st = Step(args.check)
    print(f"[pool] repo {REPO}, WSL distribution {DISTRO}", flush=True)
    check_repo(st)
    check_wsl(st)
    net = check_docker(st)
    check_network(st, net)
    check_ports(st, net)
    if not args.no_isaac:
        check_assets(st, props=not args.no_props)
    if args.check:
        print(f"[pool] {len(st.problems)} things to do" if st.problems else "[pool] all ready: pool.bat starts it")
        return 1 if st.problems else 0
    pool_args += net.args()
    if args.setup:
        print("[pool] images: SITL is built, BlueOS and the rest are pulled (about 2 GB the first time)", flush=True)
        rc = wsl_script(STACK, "fetch", interactive=True).returncode
        print(f"[pool] setup {'done' if rc == 0 else 'FAILED: the images did not arrive, run it again'}", flush=True)
        return rc
    if args.test:
        return run_test(pool_args)
    if args.bench:
        return run_bench(pool_args, isaac=not args.no_isaac)
    import pool_bench
    warning = pool_bench.last_warning(BENCH / "result.json")
    if warning:
        print(f"[pool] WARN  {warning}: expect lag. After a change to the PC: bench.bat", flush=True)
    if not args.no_cockpit:
        open_cockpit(st)
    print("[pool] starting: deploy\\hil\\windows\\pool\\run_pool.bat " + " ".join(pool_args), flush=True)
    env = dict(os.environ)
    if args.no_isaac:
        env.update(UW_POOL_NO_ISAAC="1", UW_PYTHON=sys.executable)
    run_pool = subprocess.Popen(["cmd", "/c", str(HERE / "run_pool.bat"), *pool_args], cwd=REPO, env=env)
    stopped = False
    while True:
        try:
            rc = run_pool.wait()
            return 0 if stopped else rc
        except KeyboardInterrupt:           # the same Ctrl+C reached run_pool.bat: wait until it has closed everything
            stopped = True


if __name__ == "__main__":
    sys.exit(main())
