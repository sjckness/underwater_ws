#!/usr/bin/env python3
"""The official ArduSub SITL binaries of the HIL on the bench Pi (docs/HIL_PI.md), pinned by version and sha256.

    python3 deploy/hil/pi/sitl_fetch.py [--platform x86_64|armhf|all] [--dest DIR]    # prints the path(s)

From firmware.ardupilot.org/Sub/stable-<version>/<platform>/ardusub into
``<dest>/<version>/<platform>/ardusub`` (default dest ~/.cache/uw/ardusub), checked against the sha256 below; a
mismatch removes the download and fails. Already there and matching: nothing is downloaded.

- ``x86_64`` (SITL_x86_64_linux_gnu, static): SITL on linus and in the fake Pi's BlueOS (amd64).
- ``armhf`` (SITL_arm_linux_gnueabihf, static, 32-bit ARM): the file BlueOS 1.4.7 itself uses on any ARM board,
  uploaded to the Pi with ``uw hil pi sitl-install`` (BlueOS's install_firmware_from_file, board SITL).

4.7.2 is the firmware of the real ROV's Navigator ("ArduSub V4.7.2 (fb773567)", backup of 2026-11-27); every
platform below is the same commit (its git-version.txt). Standard library only.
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
BASE = "https://firmware.ardupilot.org/Sub/stable-{version}/{platform}/ardusub"
PLATFORMS = {                       # short name: (firmware-server platform, sha256 of ardusub, read 2026-11-30)
    "x86_64": ("SITL_x86_64_linux_gnu", "cc1ea9446f7a34388588c2398ffa17c914f43cd4d302cf187211a7bfc4204f2e"),
    "armhf": ("SITL_arm_linux_gnueabihf", "3ca1046108ac0754fea0ea231a6433bd9fcffaeaf7f0670d4a6ff856b6fffda4"),
}
DEFAULT_DEST = Path.home() / ".cache" / "uw" / "ardusub"


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def fetch(short: str, dest: Path = DEFAULT_DEST, echo=print) -> Path:
    """The pinned binary for ``short`` (x86_64 | armhf), downloaded if needed; raises on a checksum mismatch."""
    platform, want = PLATFORMS[short]
    out = dest / VERSION / platform / "ardusub"
    if out.is_file() and sha256(out) == want:
        return out
    out.parent.mkdir(parents=True, exist_ok=True)
    url = BASE.format(version=VERSION, platform=platform)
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
    ap.add_argument("--platform", choices=[*PLATFORMS, "all"], default="x86_64")
    ap.add_argument("--dest", type=Path, default=DEFAULT_DEST)
    args = ap.parse_args(argv)
    for short in (PLATFORMS if args.platform == "all" else [args.platform]):
        try:
            print(fetch(short, args.dest, echo=lambda m: print(m, file=sys.stderr)))
        except Exception as exc:  # noqa: BLE001 - one line, exit 1
            print(f"sitl_fetch: {exc}", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
