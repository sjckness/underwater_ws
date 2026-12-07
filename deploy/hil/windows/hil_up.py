"""The HIL with the bench Raspberry Pi from a Windows PC (docs/HIL_PI.md, "Da Windows"): hil.bat.

    hil.bat setup       once: this PC's address on the Pi's cable (192.168.2.1), the firewall rule, the SSH key
    hil.bat check       what is ready and what is not; changes nothing
    hil.bat             (= up) the physics here, the relay on the Pi, ArduSub on the Pi restarted; Ctrl+C stops it all
    hil.bat fly         the automatic flight, from a second window while `up` runs. It ARMS the simulated vehicle
    hil.bat status | smoke | measure --minutes 15 | params ...      everything else goes to `uw hil pi` in WSL

The physics is a Windows process (vehicles.common.physics_proc --preset hil_pi), so the Pi's packets stop at Windows'
own address and firewall. What talks to the Pi over SSH and HTTP is `python3 -m uw hil pi ... --external-physics` in the
WSL distribution of pool.bat: that code reads /proc and drives ssh, and runs there unchanged. The two meet on the
physics' control channel, port 9031: on 127.0.0.1 with mirrored networking (Windows 11), on Windows' side of WSL's NAT on
Windows 10 (pool_up.py, "Two networks"; the firewall rule for it is pool.bat's, and install.bat adds it).

`uw hil` prints and asks before every change to the Pi; --yes answers for it. UW_HIL_TARGET picks another target
(deploy/targets), UW_WSL_DISTRO another distribution. Standard library only, like pool_up.py.
"""
from __future__ import annotations

import os
import re
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(HERE / "pool"))
import pool_up as pu  # noqa: E402 - the WSL helpers of the launcher next door

PC, PI, PORT, CONTROL = "192.168.2.1", "192.168.2.2", 9002, 9031
RULE = "uw-hil-json"
TARGET = os.environ.get("UW_HIL_TARGET", "hil-pi")
LOCAL = ("up", "setup", "check")                # handled here; the rest is `uw hil pi`'s (smoke is `uw smoke`)


# ------------------------------------------------------------------------------------------------ decisions

def uw_args(action: str, rest: list[str], target: str = TARGET, host: str = "127.0.0.1") -> list[str]:
    """`python3 -m uw ...` for one action. The physics is never uw hil's here, hence --external-physics; ``host`` is where
    WSL finds it."""
    if action == "smoke":
        return ["smoke", target, *rest]
    return ["hil", "pi", action, "--target", target, "--external-physics", "--simctl", f"{host}:{CONTROL}", *rest]


def split_presets(rest: list[str]) -> tuple[list[str], list[str]]:
    """(`--preset X` pairs for the physics here, what is left for `uw hil`)."""
    presets, other, it = [], [], iter(rest)
    for a in it:
        if a == "--preset":
            presets += ["--preset", next(it, "")]
        elif a.startswith("--preset="):
            presets += ["--preset", a.split("=", 1)[1]]
        else:
            other.append(a)
    return presets, other


def has_address(ipconfig: str, address: str = PC) -> bool:
    return re.search(rf"(?<![\d.]){re.escape(address)}(?![\d.])", ipconfig) is not None


def adapters(text: str) -> list[tuple[int, str, str]]:
    """`Get-NetAdapter` as printed by LIST_ADAPTERS: (interface index, name, status)."""
    out = []
    for ln in text.splitlines():
        p = [x.strip() for x in ln.split("|")]
        if len(p) == 3 and p[0].isdigit():
            out.append((int(p[0]), p[1], p[2]))
    return out


# -------------------------------------------------------------------------------------------------- actions
LIST_ADAPTERS = ("Get-NetAdapter -Physical | Where-Object { $_.MediaType -eq '802.3' } | "
                 "ForEach-Object { $a = (Get-NetIPAddress -InterfaceIndex $_.ifIndex -AddressFamily IPv4 -ErrorAction "
                 "SilentlyContinue).IPAddress -join ' '; if (-not $a) { $a = 'no address' }; "
                 "\"$($_.ifIndex)|$($_.Name)|$($_.Status), $a\" }")


def address_ok() -> bool:
    return has_address(pu.decode(pu.run(["ipconfig"]).stdout))


def pi_answers() -> bool:
    return pu.run(["ping", "-n", "1", "-w", "1000", PI]).returncode == 0


def ssh_ok() -> bool:
    return pu.wsl("--cd", str(REPO), "--", "bash", "deploy/hil/windows/hil_ssh.sh", "check", TARGET).returncode == 0


def check() -> int:
    if pu.DISTRO not in pu.distros(pu.decode(pu.run(["wsl", "-l", "-q"]).stdout)):
        print(f"[hil] FAIL  no WSL distribution {pu.DISTRO}: install.bat first", flush=True)
        return 1
    bad = 0
    for what, ok, how in ((f"this PC is {PC} on the Pi's cable", address_ok, "hil.bat setup"),
                          (f"firewall: UDP {PORT} from the Pi", lambda: pu.rule_ok(RULE), "hil.bat setup"),
                          (f"the Pi answers at {PI}", pi_answers, "the cable, the Pi's power, then hil.bat setup"),
                          ("SSH to the Pi from WSL, without a password", ssh_ok, "hil.bat setup")):
        good = ok()
        bad += not good
        print(f"[hil] {'ok   ' if good else 'FAIL '} {what}" + ("" if good else f"  -> {how}"), flush=True)
    print("[hil] ready: hil.bat" if not bad else f"[hil] {bad} things to fix", flush=True)
    return 1 if bad else 0


def setup() -> int:
    if not address_ok():
        nics = adapters(pu.decode(pu.ps(LIST_ADAPTERS).stdout))
        if not nics:
            print("[hil] no Ethernet adapter found: plug in the one the Pi is on, then again", flush=True)
            return 1
        print(f"[hil] which adapter is the Pi's cable on? It gets the fixed address {PC}/24 and no longer asks a router "
              "for one. Before that the Pi's has no address, or one that starts with 169.254:\n" + "\n".join(f"   {i}  {name} ({status})" for i, name, status in nics), flush=True)
        choice = input("[hil] number (Enter: none, stop): ").strip()
        if choice not in [str(i) for i, _, _ in nics]:
            print("[hil] nothing changed", flush=True)
            return 1
        if not pu.ps_admin(f"New-NetIPAddress -InterfaceIndex {choice} -IPAddress {PC} -PrefixLength 24"):
            print("[hil] the address was not set (refused, or the adapter has another fixed one)", flush=True)
            return 1
    if not pu.rule_ok(RULE):
        print(f"[hil] firewall: letting UDP {PORT} in, from {PI} only (Windows asks for permission)", flush=True)
        if not pu.ps_admin(f"New-NetFirewallRule -Name {RULE} -DisplayName 'uw HIL: ArduSub JSON from the Pi' -Direction Inbound "
                        f"-Protocol UDP -LocalPort {PORT} -RemoteAddress {PI} -Profile Any -Action Allow"):
            print("[hil] the rule was not added", flush=True)
            return 1
    if not pi_answers():
        print(f"[hil] the Pi does not answer at {PI}: cable and power, then `hil.bat setup` again for the SSH key", flush=True)
        return 1
    if not ssh_ok():
        print("[hil] SSH key: the Pi asks for its user's password, once", flush=True)
        pu.wsl("--cd", str(REPO), "--", "bash", "deploy/hil/windows/hil_ssh.sh", "setup", TARGET,
               interactive=True)
    return check()


def network() -> pu.Net:
    net = pu.docker_ready()[1]
    if net is None or net.problem():
        what, how = net.problem() if net else (f"{pu.DISTRO} does not answer", "install.bat first")
        raise SystemExit(f"[hil] {what}\n[hil] {how}")
    if net.nat and not pu.rule_ok(*pu.FIREWALL):
        raise SystemExit("[hil] the firewall does not let WSL reach the physics' control channel: `pool.bat --setup` adds the rule")
    return net


def uw(action: str, rest: list[str], net: pu.Net) -> int:
    return pu.wsl("--cd", str(REPO), "--", "python3", "-m", "uw", *uw_args(action, rest, host=net.host),
                  interactive=True).returncode


def up(rest: list[str]) -> int:
    """The physics in this console, then the relay and the restart on the Pi; until Ctrl+C."""
    if check() != 0:
        return 1
    net = network()
    presets, rest = split_presets(rest)
    out = REPO / "output" / "hil"
    out.mkdir(parents=True, exist_ok=True)
    argv = [sys.executable, "-m", "vehicles.common.physics_proc", *presets, "--preset", "hil_pi",
            "--set", f"physics.bind={PC}", "--set", f"physics.port={PORT}", *net.args(control_only=True)]
    print(f"[hil] physics: {' '.join(argv[1:])}\n[hil]          log {out / 'physics.log'}", flush=True)
    with open(out / "physics.log", "wb") as log:
        physics = subprocess.Popen(argv, cwd=REPO, env=pu.physics_env(), stdin=subprocess.DEVNULL, stdout=log,
                                   stderr=subprocess.STDOUT)
    started = False
    try:
        time.sleep(3)
        if physics.poll() is not None:
            print(f"[hil] the physics exited ({physics.returncode}): {out / 'physics.log'}", flush=True)
            return 1
        started = True
        if uw("up", rest, net) != 0:
            return 1
        print("[hil] flying: Cockpit on http://192.168.2.2, `hil.bat fly` or `hil.bat status` in another window. "
              "Ctrl+C stops the HIL", flush=True)
        while physics.poll() is None:
            time.sleep(1)
        print(f"[hil] the physics exited ({physics.returncode}): {out / 'physics.log'}", flush=True)
        return 0 if physics.returncode == 0 else 1      # 0: the same Ctrl+C, which reached it first
    except KeyboardInterrupt:
        return 0
    finally:
        if started:
            uw("down", [a for a in rest if a == "--yes"], net)
        if physics.poll() is None:
            physics.terminate()
            physics.wait(10)
        print("[hil] physics stopped", flush=True)


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else list(argv)
    if argv and argv[0] in ("-h", "--help", "help", "/?"):
        print(__doc__)
        return 0
    if os.name != "nt":
        raise SystemExit("hil.bat is for a Windows PC; on linus `python -m uw hil pi` (docs/HIL_PI.md)")
    action, rest = (argv[0], argv[1:]) if argv and not argv[0].startswith("-") else ("up", argv)
    if action == "pi-setup":                    # `uw hil pi setup`: the firmware, frame and board on a new Pi
        action = "setup"
    elif action in LOCAL:
        return {"up": lambda: up(rest), "setup": setup, "check": check}[action]()
    return uw(action, rest, network())


if __name__ == "__main__":
    sys.exit(main())
