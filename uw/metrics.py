"""Cost metrics of the simulator's own processes, as UDP datagrams at 1 Hz (M12 P7). Standard library only.

    from uw.metrics import Emitter
    em = Emitter("physics", collect=lambda: {"packets_hz": 400.0, "step_p95_ms": 0.41}).start()
    ...
    em.close()

Every second a thread of its own (never the caller's: the physics thread and the render loop are not touched) calls
``collect()`` and sends one JSON datagram, protocol ``uwmetrics/1``, about 1 kB, to ``UW_METRICS`` (``host:port``,
default ``127.0.0.1:9021``; ``off`` disables it). sim/tools/costprobe.py receives them.

    {"proto": "uwmetrics/1", "component": "physics", "host": "linus", "pid": 123, "seq": 7, "t": 1796035088.2,
     "cpu_pct": 4.1, "rss_mb": 85.2, "metrics": {"packets_hz": 400.0, ...}}

``cpu_pct`` is this process's CPU over the last interval (user + system, 100 = one core) and ``rss_mb`` its resident
memory, both read from the process itself (``os.times``, ``/proc/self/statm``; on Windows only the CPU). A failing
``collect`` sends the rest and an ``error`` field; a send error is dropped: metrics never stop the simulator.
"""
from __future__ import annotations

import json
import os
import socket
import threading
import time

PROTO = "uwmetrics/1"
DEFAULT_ADDR = "127.0.0.1:9021"
#: a datagram is kept under one Ethernet frame's payload, so it is never IP-fragmented
MAX_BYTES = 1400


def address(value: str | None = None):
    """``host:port`` from the argument or ``UW_METRICS``; None when metrics are off."""
    v = (value if value is not None else os.environ.get("UW_METRICS", DEFAULT_ADDR)).strip()
    if not v or v.lower() in ("off", "0", "none", "false"):
        return None
    host, _, port = v.rpartition(":")
    return (host or "127.0.0.1", int(port))


def rss_mb() -> float | None:
    try:
        with open("/proc/self/statm") as f:
            pages = int(f.read().split()[1])
        return pages * os.sysconf("SC_PAGE_SIZE") / 1e6
    except (OSError, ValueError, AttributeError, IndexError):
        return None


class Emitter:
    def __init__(self, component: str, collect=None, addr: str | None = None, period_s: float = 1.0):
        self.component = str(component)
        self.collect = collect or (lambda: {})
        self.addr = address(addr)
        self.period_s = float(period_s)
        self.seq = 0
        self.sent = 0
        self._stop = threading.Event()
        self._thread = None
        self._sock = None
        self._host = socket.gethostname()
        self._cpu = None                                # (wall, user + system) at the last sample

    def cpu_pct(self) -> float | None:
        t = os.times()
        now, used = time.monotonic(), t.user + t.system
        prev, self._cpu = self._cpu, (now, used)
        if prev is None or now <= prev[0]:
            return None
        return 100.0 * (used - prev[1]) / (now - prev[0])

    def packet(self) -> bytes:
        self.seq += 1
        msg = {"proto": PROTO, "component": self.component, "host": self._host, "pid": os.getpid(), "seq": self.seq,
               "t": round(time.time(), 3), "cpu_pct": self.cpu_pct(), "rss_mb": rss_mb()}
        try:
            m = self.collect() or {}
            msg["metrics"] = {str(k): (round(v, 4) if isinstance(v, float) else v) for k, v in m.items()}
        except Exception as exc:                        # noqa: BLE001 - a metric must never stop the simulator
            msg["metrics"] = {}
            msg["error"] = repr(exc)[:200]
        data = json.dumps(msg, separators=(",", ":")).encode()
        if len(data) > MAX_BYTES:                       # keep the header, say what was cut
            msg["metrics"] = {"truncated": len(data)}
            data = json.dumps(msg, separators=(",", ":")).encode()
        return data

    def send_once(self) -> None:
        if self.addr is None:
            return
        if self._sock is None:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._sock.sendto(self.packet(), self.addr)
            self.sent += 1
        except OSError:
            pass

    def _run(self) -> None:
        self.cpu_pct()                                  # the first interval's reference
        next_t = time.monotonic() + self.period_s
        while not self._stop.wait(max(0.0, next_t - time.monotonic())):
            self.send_once()
            next_t += self.period_s
            if next_t < time.monotonic():               # fell behind (suspended): no burst
                next_t = time.monotonic() + self.period_s

    def start(self) -> "Emitter":
        if self.addr is not None and self._thread is None:
            self._thread = threading.Thread(target=self._run, name=f"uwmetrics-{self.component}", daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._sock is not None:
            self._sock.close()
