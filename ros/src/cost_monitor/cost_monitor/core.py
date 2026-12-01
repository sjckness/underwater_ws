"""The cost monitor without ROS: the probe's JSON into diagnostic rows and scalar topics, and the cost of this machine.

Standard library only (it runs in the BlueOS extension and on a Raspberry Pi, and imports nothing of the simulator).
The probe is sim/tools/costprobe.py on the sim host; its ``/json`` is ``{"components": {name: {"kind", "cpu_pct",
"mem_mb", "vram_mb", "metrics": {...}, "age_s"}}}``.
"""
from __future__ import annotations

import json
import math
import os
import re
import socket
import time
import urllib.request

STALE_S = 5.0
_NAME = re.compile(r"[^A-Za-z0-9_]")


def topic_name(*parts: str) -> str:
    """A ROS-legal name segment per part: letters, digits, underscores; a leading digit gets an underscore."""
    out = []
    for p in parts:
        s = _NAME.sub("_", str(p)).strip("_") or "x"
        out.append(f"_{s}" if s[0].isdigit() else s)
    return "/".join(out)


def fetch(url: str, timeout_s: float = 0.8) -> dict:
    with urllib.request.urlopen(url, timeout=timeout_s) as r:
        return json.loads(r.read())


def scalars(snap: dict) -> dict:
    """(component, metric) -> float, for every finite number of every fresh component: cpu_pct, mem_mb, vram_mb,
    and the component's own metrics."""
    out = {}
    for name, c in (snap.get("components") or {}).items():
        if c.get("age_s", 0.0) > STALE_S:
            continue
        for k in ("cpu_pct", "mem_mb", "vram_mb", "util_pct"):
            v = c.get(k)
            if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v):
                out[(name, k)] = float(v)
        for k, v in (c.get("metrics") or {}).items():
            if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v):
                out[(name, k)] = float(v)
    return out


def rows(snap: dict, cpu_warn_pct: float = 90.0) -> list[tuple[str, int, str, dict]]:
    """One diagnostic row per component: (name, level 0 OK / 1 WARN / 2 ERROR / 3 STALE, message, key -> text)."""
    out = []
    for name, c in sorted((snap.get("components") or {}).items()):
        age = float(c.get("age_s", 0.0))
        cpu = c.get("cpu_pct")
        kv = {k: _txt(c.get(k)) for k in ("kind", "cpu_pct", "mem_mb", "vram_mb") if c.get(k) is not None}
        kv.update({k: _txt(v) for k, v in (c.get("metrics") or {}).items()})
        kv["age_s"] = f"{age:.1f}"
        if age > STALE_S:
            out.append((name, 3, f"no data for {age:.0f} s", kv))
        elif c.get("error"):
            out.append((name, 2, str(c["error"])[:120], kv))
        elif isinstance(cpu, (int, float)) and cpu > cpu_warn_pct:
            out.append((name, 1, f"CPU {cpu:.0f} %", kv))
        else:
            msg = ", ".join(f"{k} {_txt(c.get(k))}" for k in ("cpu_pct", "mem_mb", "vram_mb") if c.get(k) is not None)
            out.append((name, 0, msg or "ok", kv))
    return out


def _txt(v) -> str:
    if isinstance(v, float):
        return f"{v:.2f}" if math.isfinite(v) else "nan"
    return str(v)


class HostCost:
    """CPU (100 = one core, over all cores), memory, temperature of the machine this runs on, and this process."""

    def __init__(self):
        self.prev = None
        self.prev_self = None

    def sample(self) -> dict:
        out = {"cores": os.cpu_count() or 1}
        try:
            v = [int(x) for x in open("/proc/stat").readline().split()[1:]]
            tot, idle = sum(v), v[3] + (v[4] if len(v) > 4 else 0)
            if self.prev is not None and tot > self.prev[0]:
                out["cpu_pct"] = 100.0 * (1.0 - (idle - self.prev[1]) / (tot - self.prev[0])) * out["cores"]
            self.prev = (tot, idle)
        except (OSError, ValueError):
            pass
        try:
            kv = {}
            for line in open("/proc/meminfo"):
                k, _, val = line.partition(":")
                kv[k] = int(val.split()[0])
            out["mem_mb"] = (kv["MemTotal"] - kv["MemAvailable"]) / 1024.0
            out["mem_total_mb"] = kv["MemTotal"] / 1024.0
        except (OSError, ValueError, KeyError):
            pass
        try:
            out["temp_c"] = int(open("/sys/class/thermal/thermal_zone0/temp").read()) / 1000.0
        except (OSError, ValueError):
            pass
        t = os.times()
        now, used = time.monotonic(), t.user + t.system
        if self.prev_self is not None and now > self.prev_self[0]:
            out["monitor_cpu_pct"] = 100.0 * (used - self.prev_self[1]) / (now - self.prev_self[0])
        self.prev_self = (now, used)
        return out


def uwmetrics(component: str, sample: dict, seq: int) -> bytes:
    """The ``uwmetrics/1`` datagram (uw/metrics.py's format, written out here: this package imports nothing of the
    simulator) that tells the probe this machine's cost."""
    msg = {"proto": "uwmetrics/1", "component": component, "host": socket.gethostname(), "pid": os.getpid(),
           "seq": seq, "t": round(time.time(), 3), "cpu_pct": sample.get("cpu_pct"), "rss_mb": sample.get("mem_mb"),
           "metrics": {k: v for k, v in sample.items() if k not in ("cpu_pct", "mem_mb")}}
    return json.dumps(msg, separators=(",", ":")).encode()
