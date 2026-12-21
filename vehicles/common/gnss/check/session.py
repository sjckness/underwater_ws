"""A session folder: manifest.json, events.jsonl, rtcm.bin + rtcm.jsonl, next to the receiver's raw.ubx and pos.csv.

Everything is flushed as it is written, so a session cut short (Ctrl+C, cable, power) stays readable; its
``outcome`` then says ``incomplete``, or still ``running`` if the process was killed.
"""
from __future__ import annotations

import datetime as dt
import json
import os
import subprocess
import threading
import time
from pathlib import Path

from ..ntrip import RtcmCounter


def git_commit(repo: Path) -> str:
    try:
        out = subprocess.run(["git", "describe", "--always", "--dirty"], cwd=repo, capture_output=True, text=True,
                             timeout=10)
        return out.stdout.strip() or "unknown"
    except (OSError, subprocess.TimeoutExpired):
        return "unknown"


class Session:
    def __init__(self, root: str | Path, name: str, manifest: dict, secrets=()):
        stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.dir = Path(root).expanduser() / f"{stamp}_{name}"
        k = 2
        while self.dir.exists():
            self.dir = Path(root).expanduser() / f"{stamp}_{name}_{k}"
            k += 1
        self.dir.mkdir(parents=True)
        self.secrets = [s for s in secrets if s]
        self.manifest = {"created": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
                         "outcome": "running", **manifest}
        self.lock = threading.Lock()
        self._events = open(self.dir / "events.jsonl", "a", encoding="utf-8")
        self._rtcm = open(self.dir / "rtcm.bin", "ab")
        self._rtcm_index = open(self.dir / "rtcm.jsonl", "a", encoding="utf-8")
        self.rtcm_bytes = 0
        self.receiver = None                 # set once it exists: events carry its offset in raw.ubx
        self.save()

    def clean(self, text: str) -> str:
        """``text`` with the caster's user and password blanked: nothing of them reaches the disk."""
        for s in self.secrets:
            text = text.replace(str(s), "***")
        return text

    def save(self) -> None:
        tmp = self.dir / "manifest.json.tmp"
        with self.lock:
            tmp.write_text(self.clean(json.dumps(self.manifest, indent=2, default=str)), encoding="utf-8")
            os.replace(tmp, self.dir / "manifest.json")

    def event(self, kind: str, **data) -> dict:
        rx = self.receiver
        ep = rx.last_epoch if rx else None
        ev = {"t": time.time(), "event": kind, "offset": rx.raw_bytes if rx else 0, "rtcm_offset": self.rtcm_bytes,
              "itow": ep["itow"] if ep else None, **data}
        with self.lock:
            self._events.write(self.clean(json.dumps(ev, default=str)) + "\n")
            self._events.flush()
        return ev

    def rtcm(self, data: bytes) -> None:
        """Corrections as they arrive from the caster, with their time."""
        counter = RtcmCounter()
        counter.feed(data)                   # a frame cut in two by the socket is not named: the bytes are all here
        with self.lock:
            if self._rtcm.closed:
                return
            self._rtcm.write(data)
            self._rtcm_index.write(json.dumps({"t": round(time.time(), 3), "offset": self.rtcm_bytes,
                                               "len": len(data), "types": sorted(counter.types)}) + "\n")
            self._rtcm.flush()
            self._rtcm_index.flush()
            self.rtcm_bytes += len(data)

    def finish(self, outcome: str, error: str | None = None) -> None:
        self.manifest["outcome"] = outcome
        self.manifest["ended"] = dt.datetime.now().astimezone().isoformat(timespec="seconds")
        if error:
            self.manifest["error"] = error
        self.event("end", outcome=outcome, error=error)
        self.save()
        for f in (self._events, self._rtcm, self._rtcm_index):
            f.close()
