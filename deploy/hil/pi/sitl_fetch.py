#!/usr/bin/env python3
"""The official ArduPilot SITL binaries of the HIL on the bench Pi (docs/HIL_PI.md), pinned by version and sha256.

    python3 deploy/hil/pi/sitl_fetch.py [--vehicle sub|rover|all] [--platform x86_64|armhf|all] [--dest DIR]

From firmware.ardupilot.org/<Sub|Rover>/stable-<version>/<platform>/<ardusub|ardurover> into
``<dest>/<vehicle>/<version>/<platform>/<binary>`` (default dest ~/.cache/uw/ardupilot), checked against the
sha256 below; a mismatch removes the download and fails. Already there and matching: nothing is downloaded.

- ``x86_64`` (SITL_x86_64_linux_gnu, static): SITL on linus and in the fake Pi's BlueOS (amd64).
- ``armhf`` (SITL_arm_linux_gnueabihf, static, 32-bit ARM): the file BlueOS 1.4.7 itself uses on any ARM board,
  uploaded to the Pi with ``uw hil pi setup`` (BlueOS's install_firmware_from_file, board SITL).

Two vehicles, one version, one commit:

- ``sub`` (ArduSub): the BlueROV2 Heavy. 4.7.2 is the firmware of the real ROV's Navigator ("ArduSub V4.7.2
  (fb773567)", backup of 2026-11-27).
- ``rover`` (ArduRover): the BlueBoat, FRAME_CLASS 2 (docs/BLUEBOAT.md). Rover 4.7.2 is **the same commit** as
  ArduSub 4.7.2 (both git-version.txt read fb773567 on 2026-12-21), so the two SITLs stay in step.

Standard library only.
"""
from __future__ import annotations

import argparse
import hashlib
import os
import sys
import urllib.request
from pathlib import Path

VERSION = "4.7.2"
COMMIT = "fb773567896014da007bca58358704d4a0d8516f"
BASE = "https://firmware.ardupilot.org/{dir}/stable-{version}/{platform}/{binary}"

# vehicle: (firmware-server directory, binary name, {short platform: (server platform, sha256)}).
# The Sub checksums were read on 2026-11-30, the Rover ones on 2026-12-21.
VEHICLES: dict[str, tuple[str, str, dict[str, tuple[str, str]]]] = {
    "sub": ("Sub", "ardusub", {
        "x86_64": ("SITL_x86_64_linux_gnu", "cc1ea9446f7a34388588c2398ffa17c914f43cd4d302cf187211a7bfc4204f2e"),
        "armhf": ("SITL_arm_linux_gnueabihf", "3ca1046108ac0754fea0ea231a6433bd9fcffaeaf7f0670d4a6ff856b6fffda4"),
    }),
    "rover": ("Rover", "ardurover", {
        "x86_64": ("SITL_x86_64_linux_gnu", "f453fd8217b9d798c873e5c424e139a2a3597b52e31658f76b2c177b523391af"),
        "armhf": ("SITL_arm_linux_gnueabihf", "23afecd435b2db6ffe73eca90033be3c26a8573935fa448300793a33e6b90e5b"),
    }),
}
PLATFORMS = ("x86_64", "armhf")
DEFAULT_VEHICLE = "sub"
DEFAULT_DEST = Path.home() / ".cache" / "uw" / "ardupilot"


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def binary_path(short: str, dest: Path = DEFAULT_DEST, vehicle: str = DEFAULT_VEHICLE) -> Path:
    """Where ``fetch`` puts (or found) the binary. Reads nothing."""
    _, binary, platforms = VEHICLES[vehicle]
    return dest / vehicle / VERSION / platforms[short][0] / binary


def fetch(short: str, dest: Path = DEFAULT_DEST, echo=print, vehicle: str = DEFAULT_VEHICLE) -> Path:
    """The pinned binary of ``vehicle`` (sub | rover) for ``short`` (x86_64 | armhf), downloaded if needed;
    raises on a checksum mismatch."""
    if vehicle not in VEHICLES:
        raise RuntimeError(f"sitl_fetch: no vehicle {vehicle!r} (have: {', '.join(VEHICLES)})")
    directory, binary, platforms = VEHICLES[vehicle]
    if short not in platforms:
        raise RuntimeError(f"sitl_fetch: no platform {short!r} for {vehicle} (have: {', '.join(platforms)})")
    platform, want = platforms[short]
    out = binary_path(short, dest, vehicle)
    if out.is_file() and sha256(out) == want:
        return out
    out.parent.mkdir(parents=True, exist_ok=True)
    url = BASE.format(dir=directory, version=VERSION, platform=platform, binary=binary)
    echo(f"sitl_fetch: {url}")
    tmp = out.with_suffix(".part")
    with urllib.request.urlopen(url, timeout=60) as r, open(tmp, "wb") as f:
        while True:
            chunk = r.read(1 << 20)
            if not chunk:
                break
            f.write(chunk)
    got = sha256(tmp)
    if got != want:
        tmp.unlink()
        raise RuntimeError(f"{url}: sha256 {got}, expected {want} (pinned in {__file__}): not used")
    os.chmod(tmp, 0o755)
    os.replace(tmp, out)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--vehicle", choices=[*VEHICLES, "all"], default=DEFAULT_VEHICLE)
    ap.add_argument("--platform", choices=[*PLATFORMS, "all"], default="x86_64")
    ap.add_argument("--dest", type=Path, default=DEFAULT_DEST)
    args = ap.parse_args(argv)
    for vehicle in (VEHICLES if args.vehicle == "all" else [args.vehicle]):
        for short in (VEHICLES[vehicle][2] if args.platform == "all" else [args.platform]):
            try:
                print(fetch(short, args.dest, echo=lambda m: print(m, file=sys.stderr), vehicle=vehicle))
            except Exception as exc:  # noqa: BLE001 - one line, exit 1
                print(f"sitl_fetch: {exc}", file=sys.stderr)
                return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
