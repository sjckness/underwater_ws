"""`uw deploy work|thor|rov|rov-sim`: bring a machine to this checkout's code.

    uw deploy rov [--dry-run] [--yes] [--discover] [--start] [--no-restart]
    uw deploy hil-pi|fakepi --image [--install-extension] [--dry-run] [--yes]
    uw deploy thor|work [--dry-run] [--yes]

rov (and rov-sim, its test double on linus): the vehicle runs our ROS code only inside the BlueOS ROS 2 extension.
1. read the target (deploy/targets/rov.local over rov.example); with --discover, find the extension's container
   and its persistent folder on the Pi (`docker ps`, `docker inspect`) and write them to rov.local;
2. check through mavlink2rest that ArduSub is live and DISARMED — otherwise stop, nothing changed;
3. ask (or --yes);
4. rsync the target's `packages` from ros/src to <persistent>/<workspace>/src (only those folders, --delete inside
   them), `colcon build` them inside the extension container;
5. check DISARMED again and restart the extension container (unless --no-restart), so no node of the old build
   keeps running; with --start, launch `rov_bringup bringup.launch.py` detached in it, and the target's `launch:`
   list next to it (rov-sim: the station keeper).
Only the extension container and its persistent folder are touched: never blueos-core, never ArduSub's parameters.

--image (targets with `deploy: image`, the bench Pi of the HIL and its fake on linus, docs/HIL_PI.md): our own
extension image instead of a build on the Pi.
1. the image `uw image rov` built for the target's arch (uw-rov:<sha>, or uw-rov:<sha>-amd64 for the fake Pi);
2. safe to touch: the vehicle DISARMED, or no autopilot running, or BlueOS's SITL board waiting for its physics
   (a bench Pi without the physics up has no heartbeat, and SITL is no vehicle);
3. ask; `docker save | zstd | ssh '<zstd -d> | docker load'` (no registry, no internet on the Pi), unless the Pi
   has that image already; retag it as the extension's docker:tag (uw-rov:pi);
4. first time (--install-extension): kraken's manual install from the target's extension_spec; then each time
   kraken's restart, which recreates the container from the local image (asked separately, as every BlueOS call);
5. wait until the container runs the new image, print its revision.

thor / work: they only pull. Over SSH: `git pull --ff-only` in the target's checkout (and, on thor, rebuild the
stack image). --dry-run prints the commands.
"""
from __future__ import annotations

import argparse
import json
import shlex
import subprocess
import sys
import time

from . import blueos, image, targets
from .remote import Remote, RemoteError, require_disarmed, vehicle_state

WS = targets.WS


def qpath(p: str) -> str:
    """Shell-quote a path for the target, leaving a leading ~/ to the target's shell."""
    p = str(p)
    return "~/" + shlex.quote(p[2:]) if p.startswith("~/") else shlex.quote(p)


def confirm(question: str, yes: bool) -> bool:
    if yes:
        return True
    if not sys.stdin.isatty():
        print("uw deploy: not a terminal and no --yes: stopping", file=sys.stderr)
        return False
    return input(f"{question} [y/N] ").strip().lower() in ("y", "yes", "s", "si", "sì")


def discover(r: Remote, t: dict) -> dict:
    """The extension container (by image) and the host folder mounted at its persistent path."""
    out = r.sh(f"{r.docker()} ps --format '{{{{.Names}}}}\t{{{{.Image}}}}'")
    image_hint = t.get("extension_image", "blueos-ros2")
    hits = [ln.split("\t") for ln in out.splitlines() if image_hint in ln]
    if len(hits) != 1:
        raise RemoteError(f"expected one running container from an image matching {image_hint!r}, found "
                          f"{[h[0] for h in hits] or 'none'}:\n{out}")
    name, image = hits[0]
    mounts = json.loads(r.sh(f"{r.docker()} inspect --format '{{{{json .Mounts}}}}' {shlex.quote(name)}"))
    dest = t.get("persistent_container", "/root/persistent_ws").rstrip("/")
    src = [m["Source"] for m in mounts if m.get("Destination", "").rstrip("/") == dest]
    if not src:
        raise RemoteError(f"{name} has no mount at {dest}: {[m.get('Destination') for m in mounts]}")
    return {"container": name, "extension_image_found": image, "persistent_host": src[0].rstrip("/")}


def mavros_args(t: dict) -> str:
    """The launch arguments a target adds to rov_bringup: `mavros_control: true` loads the control plugins (M12, the
    station keeper; a vehicle target leaves it out: telemetry only), `mavros_system_id` MAVROS's own sysid."""
    out = ""
    if t.get("mavros_control"):
        out += "control:=true "
    if t.get("mavros_system_id") not in (None, ""):
        out += f"system_id:={int(t['mavros_system_id'])} "
    return out


def extra_launches(t: dict) -> list[tuple[str, str, str]]:
    """`launch: ["<package> <file>", ...]` of a target: what --start runs next to rov_bringup, each detached with its
    own log (<package>.log in the persistent folder). Every package must be one the target deploys."""
    out = []
    for spec in t.get("launch") or []:
        pkg, _, file = str(spec).partition(" ")
        if not file or pkg not in (t.get("packages") or []):
            raise RemoteError(f"target launch {spec!r}: '<package> <file.launch.py>' of a deployed package")
        out.append((pkg, file.strip(), f"{pkg}.log"))
    return out


def deploy_rov(t: dict, args) -> int:
    r = Remote(t, dry_run=args.dry_run)
    print(f"uw deploy {t['name']}: {r.where()}{' (dry run)' if args.dry_run else ''}")
    if args.discover or not t.get("container"):
        found = discover(r, t)
        print(f"  found: container {found['container']} ({found['extension_image_found']}), "
              f"persistent {found['persistent_host']}")
        if not args.dry_run:
            print(f"  wrote deploy/targets/{targets.update_local(t['name'], found).name}")
        t = {**t, **found}
        r = Remote(t, dry_run=args.dry_run)
    c, pc = t["container"], t.get("persistent_container", "/root/persistent_ws").rstrip("/")
    ws_host = f"{r.path(t['persistent_host']).rstrip('/')}/{t.get('workspace', 'ros2_ws')}"
    ws_cont = f"{pc}/{t.get('workspace', 'ros2_ws')}"
    pkgs = list(t.get("packages") or [])
    missing = [p for p in pkgs if not (WS / "ros" / "src" / p / "package.xml").is_file()]
    if not pkgs or missing:
        raise RemoteError(f"target packages must be folders of ros/src with a package.xml; missing: {missing or 'all'}")

    require_disarmed(t)
    print(f"  plan: rsync ros/src/{{{','.join(pkgs)}}} -> {ws_host}/src, colcon build in {c}"
          + ("" if args.no_restart else f", restart {c}") + (", start rov_bringup" if args.start else ""))
    if not confirm(f"Deploy to {r.where()}?", args.yes or args.dry_run):
        return 1

    r.sh(f"{t.get('sudo', '')} mkdir -p {shlex.quote(ws_host + '/src')}".strip(), mutating=True)
    for p in pkgs:
        r.rsync(f"{WS / 'ros' / 'src' / p}/", f"{ws_host}/src/{p}/",
                ["--delete", "--exclude", "__pycache__", "--exclude", "*.pyc"], sudo=bool(t.get("sudo")))
    build = (f"source /opt/ros/jazzy/setup.bash && cd {shlex.quote(ws_cont)} && "
             f"colcon build --packages-select {' '.join(pkgs)} {' '.join(map(str, t.get('colcon_args', [])))}")
    print(f"  build in {c}: {build}")
    out = r.exec_in(c, build, mutating=True, timeout=1800)
    if out:
        print("  " + "\n  ".join(out.strip().splitlines()[-4:]))
    if not args.no_restart:
        require_disarmed(t)                     # again: a build on the Pi takes minutes
        r.sh(f"{r.docker()} restart {shlex.quote(c)}", mutating=True, timeout=180)
        if not args.dry_run:
            print(f"  restarted {c}")
    if args.start:
        launch = (f"source /opt/ros/jazzy/setup.bash && source {shlex.quote(ws_cont)}/install/setup.bash && "
                  f"export ROS_DOMAIN_ID={int(t.get('ros_domain_id', 73))} && "
                  f"exec ros2 launch rov_bringup bringup.launch.py vehicle:={t.get('vehicle', 'rov1')} "
                  f"fcu_url:={shlex.quote(str(t.get('fcu_url', 'tcp://127.0.0.1:5777')))} "
                  + mavros_args(t) +
                  f"> {shlex.quote(pc)}/bringup.log 2>&1")
        r.sh(f"{r.docker()} exec -d {shlex.quote(c)} bash -lc {shlex.quote(launch)}", mutating=True)
        if not args.dry_run:
            print(f"  started rov_bringup in {c} (log: {pc}/bringup.log)")
        for pkg, file, log in extra_launches(t):
            cmd = (f"source /opt/ros/jazzy/setup.bash && source {shlex.quote(ws_cont)}/install/setup.bash && "
                   f"export ROS_DOMAIN_ID={int(t.get('ros_domain_id', 73))} && "
                   f"exec ros2 launch {shlex.quote(pkg)} {shlex.quote(file)} vehicle:={t.get('vehicle', 'rov1')} "
                   f"> {shlex.quote(pc)}/{log} 2>&1")
            r.sh(f"{r.docker()} exec -d {shlex.quote(c)} bash -lc {shlex.quote(cmd)}", mutating=True)
            if not args.dry_run:
                print(f"  started {pkg} {file} in {c} (log: {pc}/{log})")
    print("uw deploy: done" + (" (dry run: nothing changed)" if args.dry_run else ""))
    return 0


def require_safe(t: dict, echo=print) -> str:
    """For a bench target: DISARMED, or no autopilot to arm. Returns what it found; raises otherwise."""
    url = t.get("blueos_url") or f"http://{t['host']}"
    try:
        s = vehicle_state(url)
    except RemoteError:
        s = {"armed": False, "live": False, "system_status": None, "frequency_hz": 0}
    if s["armed"]:
        raise RemoteError("the vehicle is ARMED: disarm it first (nothing was changed)")
    if s["live"]:
        echo(f"  vehicle: disarmed, heartbeat live ({s['system_status']}, {s['frequency_hz']} Hz)")
        return "disarmed"
    try:
        b = blueos.board(url)
    except blueos.BlueOSError as e:
        raise RemoteError(f"no heartbeat and BlueOS does not answer ({e}): cannot tell (nothing was changed)") from e
    if b is None:
        echo("  vehicle: no autopilot running on BlueOS (nothing that could be armed)")
        return "no autopilot"
    if blueos.is_sitl(b):
        echo(f"  vehicle: BlueOS's SITL ({b.get('platform')}) without a heartbeat: waiting for its physics, not a vehicle")
        return "sitl stalled"
    raise RemoteError(f"no live HEARTBEAT and the board is {b.get('name')}: cannot confirm it is disarmed "
                      "(nothing was changed)")


def _remote_image_id(r: Remote, ref: str) -> str:
    return r.sh(f"{r.docker()} image inspect -f '{{{{.Id}}}}' {shlex.quote(ref)} 2>/dev/null || true").strip()


def deploy_image(t: dict, args) -> int:
    r = Remote(t, dry_run=args.dry_run)
    url = t.get("blueos_url") or f"http://{t['host']}"
    spec = json.loads((WS / t["extension_spec"]).read_text())
    arch = t.get("arch", "arm64")
    ref = f"uw-rov:{image.tag_for('rov', f'linux/{arch}')}"
    ext_ref = f"{spec['docker']}:{spec['tag']}"
    container = blueos.extension_container(spec["docker"], spec["tag"])
    print(f"uw deploy {t['name']}: {r.where()}, image {ref} -> {ext_ref} ({container}){' (dry run)' if args.dry_run else ''}")
    local_id = image.image_id(ref)
    if not local_id:
        raise RemoteError(f"no local image {ref}: build it first with `python -m uw image rov --platform linux/{arch}`")
    got_arch = subprocess.run(["docker", "image", "inspect", "-f", "{{.Architecture}}", ref], capture_output=True,
                              text=True).stdout.strip()
    if got_arch != arch:
        raise RemoteError(f"{ref} is {got_arch}, the target is {arch}")
    require_safe(t)
    installed = any(e.get("identifier") == spec["identifier"] for e in blueos.installed_extensions(url))
    if not installed and not args.install_extension:
        raise RemoteError(f"extension {spec['identifier']} is not installed on {url}: the first deploy needs "
                          "--install-extension (kraken's manual install)")
    same = _remote_image_id(r, ref) == local_id
    print(f"  plan: {'(the target has ' + ref + ' already) ' if same else 'copy ' + ref + ', '}"
          f"tag it {ext_ref}, " + ("install the extension" if not installed else "restart the extension")
          + ", wait for the new container")
    if not confirm(f"Deploy {ref} to {r.where()}?", args.yes or args.dry_run):
        return 1
    if not same:
        r.load_image(ref, t.get("image_compress", "zstd"))
    r.sh(f"{r.docker()} tag {shlex.quote(ref)} {shlex.quote(ext_ref)}", mutating=True)
    api = blueos.BlueOS(url, lambda q: confirm(q, args.yes), dry_run=args.dry_run)
    if not installed:
        api.install_extension(spec)
    else:
        require_safe(t)                          # again, right before the container goes
        api.restart_extension(spec["identifier"])
    if args.dry_run:
        print("uw deploy: done (dry run: nothing changed)")
        return 0
    want = _remote_image_id(r, ext_ref)
    for _ in range(90):                          # kraken's loop recreates it within ~5 s
        cur = r.sh(f"{r.docker()} inspect -f '{{{{.State.Running}}}} {{{{.Image}}}}' {shlex.quote(container)} "
                   "2>/dev/null || true").strip()
        if cur == f"true {want}":
            break
        time.sleep(2)
    else:
        raise RemoteError(f"{container} is not running {ext_ref} ({want[:19]}) after 3 min: `{cur}`")
    rev = r.sh(f"{r.docker()} image inspect -f '{{{{index .Config.Labels \"org.opencontainers.image.revision\"}}}}' "
               f"{shlex.quote(ext_ref)}").strip()
    print(f"  {container} runs {ext_ref} = {ref} (revision {rev})")
    print("uw deploy: done")
    return 0


def deploy_pull(t: dict, args) -> int:
    """work / thor: they never commit; they fast-forward to origin/main (or the target's branch)."""
    r = Remote(t, dry_run=args.dry_run)
    repo = qpath(t["repo"])
    branch = t.get("branch", "main")
    steps = [f'test "$(git -C {repo} branch --show-current)" = {shlex.quote(branch)} '
             f'|| {{ echo "{t["repo"]} is not on {branch}: switch it by hand"; exit 1; }}',
             f"git -C {repo} pull --ff-only"]
    steps += [f"cd {repo} && {s}" for s in t.get("after_pull", [])]
    print(f"uw deploy {t['name']}: {r.where()}, {repo} -> {branch}")
    for s in steps:
        print(f"  {s}")
    if not confirm(f"Run these on {r.where()}?", args.yes or args.dry_run):
        return 1
    for s in steps:
        out = r.sh(s, mutating=True, timeout=1800)
        if out.strip():
            print("  " + "\n  ".join(out.strip().splitlines()[-3:]))
    return 0


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(prog="uw deploy", description=__doc__.splitlines()[0])
    ap.add_argument("target", help=f"one of {', '.join(targets.names())}")
    ap.add_argument("--dry-run", action="store_true", help="print what would change, change nothing")
    ap.add_argument("--yes", action="store_true", help="do not ask")
    ap.add_argument("--discover", action="store_true", help="rov: find container and paths, write <target>.local")
    ap.add_argument("--start", action="store_true", help="rov: launch rov_bringup after the restart")
    ap.add_argument("--no-restart", action="store_true", help="rov: build only, keep the container running")
    ap.add_argument("--image", action="store_true", help="deploy our extension image (targets with deploy: image)")
    ap.add_argument("--install-extension", action="store_true", help="--image: the first time, install it in kraken")
    args = ap.parse_args(argv)
    try:
        t = targets.load(args.target)
        kind = t.get("kind", args.target)
        if kind == "rov" and (args.image or t.get("deploy") == "image"):
            if t.get("deploy") != "image":
                print(f"uw deploy: target {args.target!r} is not an image target (deploy: image)", file=sys.stderr)
                return 2
            return deploy_image(t, args)
        if kind == "rov":
            return deploy_rov(t, args)
        if kind in ("work", "thor", "pull"):
            return deploy_pull(t, args)
        print(f"uw deploy: target {args.target!r} has kind {kind!r}: rov | work | thor", file=sys.stderr)
        return 2
    except (RemoteError, targets.TargetError, blueos.BlueOSError) as e:
        print(f"uw deploy: {e}", file=sys.stderr)
        return 1
