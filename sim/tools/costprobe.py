"""M12 P7: what the pool stack costs, measured on the sim host and served at 1 Hz.

    python3 sim/tools/costprobe.py [--http 0.0.0.0:9022] [--listen 0.0.0.0:9021] [--blueos http://127.0.0.1:28080]

Sources, each a component of the table:
- **the simulator's own processes** (`uw pool`'s render loop, the physics): their 1 Hz `uwmetrics/1` datagrams on
  UDP 9021 (uw/metrics.py), with their CPU and RSS;
- **every docker container of the stack** (names starting with `uw-` or `extension-`; `--containers`): CPU from the
  cgroup v2 `cpu.stat` (`usage_usec` deltas) and memory from `memory.current`, under
  `/sys/fs/cgroup/system.slice/docker-<id>.scope` (the systemd cgroup driver); names from `docker ps` every 10 s. No
  docker socket at 1 Hz, no `docker stats`;
- **the GPU**: utilisation, memory, and the memory of each process attributed to its container (NVML through
  `nvidia-ml-py`, installed on first use by uw/deps.py; the PID's `/proc/<pid>/cgroup` names the container);
- **the host**: CPU over all cores (100 = one core, as for the rest), memory used, load;
- **this probe** itself.

Served on HTTP: `/` a table with an SVG sparkline per component (no JavaScript, no external file, refreshed by the
browser every 2 s: for Cockpit's IFrame widget), `/json` the same as data (ros/src/cost_monitor reads it).
With `--blueos`, about ten values go to Cockpit as NAMED_VALUE_FLOAT through BlueOS's mavlink2rest (POST, header
system 1, component 98): they enter mavlink2rest's state, which is what Cockpit reads. Whether Cockpit 1.19 shows
them is for its "MAVLink data" widgets to say (docs/pool.md); the IFrame page is the fallback.
"""
from __future__ import annotations

import argparse
import html
import json
import math
import os
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

CGROUP = Path("/sys/fs/cgroup")
HISTORY = 120                                       # samples kept per component (2 min at 1 Hz)
#: the values sent to Cockpit: (NAMED_VALUE_FLOAT name, <= 10 chars) -> (component, field)
COCKPIT = {"cpu_host": ("host", "cpu_pct"), "ram_host": ("host", "mem_mb"), "gpu_util": ("gpu", "util_pct"),
           "vram_mb": ("gpu", "mem_mb"), "fps": ("pool", "fps"), "render_ms": ("pool", "render_ms"),
           "phys_hz": ("physics", "packets_hz"), "phys_p95": ("physics", "step_p95_ms"),
           "cpu_sitl": ("uw-pool-sitl", "cpu_pct"), "cpu_blueos": ("uw-pool-blueos-local", "cpu_pct"),
           "cpu_ros": ("ros_host", "cpu_pct")}


# ----------------------------------------------------------------------------------------------- readers
def read_int(path: Path) -> int | None:
    try:
        return int(path.read_text().split()[0])
    except (OSError, ValueError, IndexError):
        return None


def cpu_usage_usec(scope: Path) -> int | None:
    try:
        for line in (scope / "cpu.stat").read_text().splitlines():
            k, _, v = line.partition(" ")
            if k == "usage_usec":
                return int(v)
    except (OSError, ValueError):
        pass
    return None


def container_scope(cid: str, root: Path = CGROUP) -> Path | None:
    """The cgroup v2 folder of a container: systemd driver (system.slice/docker-<id>.scope) or cgroupfs (docker/<id>)."""
    for p in (root / "system.slice" / f"docker-{cid}.scope", root / "docker" / cid):
        if p.is_dir():
            return p
    return None


def list_containers(prefixes: tuple[str, ...]) -> dict:
    """name -> full id of the running containers whose name starts with one of ``prefixes``."""
    try:
        out = subprocess.run(["docker", "ps", "--no-trunc", "--format", "{{.ID}} {{.Names}}"], capture_output=True,
                             text=True, timeout=10).stdout
    except (OSError, subprocess.TimeoutExpired):
        return {}
    got = {}
    for line in out.splitlines():
        cid, _, name = line.partition(" ")
        if name.startswith(prefixes):
            got[name] = cid
    return got


def container_of_pid(pid: int, ids: dict) -> str | None:
    """The container (name) a host PID belongs to, from its cgroup path."""
    try:
        text = Path(f"/proc/{pid}/cgroup").read_text()
    except OSError:
        return None
    for name, cid in ids.items():
        if cid in text:
            return name
    return None


def host_cpu_times() -> tuple[int, int] | None:
    """(total, idle + iowait) jiffies over all cores, /proc/stat's first line."""
    try:
        v = [int(x) for x in Path("/proc/stat").read_text().splitlines()[0].split()[1:]]
        return sum(v), v[3] + (v[4] if len(v) > 4 else 0)
    except (OSError, ValueError, IndexError):
        return None


def host_mem_mb() -> tuple[float, float] | None:
    try:
        kv = {}
        for line in Path("/proc/meminfo").read_text().splitlines():
            k, _, v = line.partition(":")
            kv[k] = int(v.split()[0])
        return (kv["MemTotal"] - kv["MemAvailable"]) / 1024.0, kv["MemTotal"] / 1024.0
    except (OSError, ValueError, KeyError):
        return None


# ----------------------------------------------------------------------------------------------- the probe
class Probe:
    def __init__(self, prefixes=("uw-", "extension-"), nvml: bool = True):
        self.prefixes = tuple(prefixes)
        self.lock = threading.Lock()
        self.components: dict = {}                  # name -> latest dict
        self.history: dict = {}                     # name -> deque of (t, cpu_pct)
        self.ids: dict = {}
        self.ids_t = 0.0
        self.prev_cpu: dict = {}                    # name -> (t, usage_usec)
        self.prev_host = None
        self.ncpu = os.cpu_count() or 1
        self.nvml = None
        self.nvml_error = None
        if nvml:
            try:
                from uw.deps import require
                self.nvml = require("pynvml", "nvidia-ml-py", "12.575.51")
                self.nvml.nvmlInit()
            except Exception as exc:                # noqa: BLE001 - no GPU, or no network for the first install
                self.nvml, self.nvml_error = None, repr(exc)[:200]
        self.self_cpu = None

    # ---- emitters (UDP)
    def on_datagram(self, data: bytes, addr) -> None:
        try:
            m = json.loads(data)
        except ValueError:
            return
        if m.get("proto") != "uwmetrics/1" or "component" not in m:
            return
        comp = {"kind": "process", "host": m.get("host"), "pid": m.get("pid"), "cpu_pct": m.get("cpu_pct"),
                "mem_mb": m.get("rss_mb"), "metrics": m.get("metrics", {}), "t": time.time(), "from": addr[0]}
        if m.get("error"):
            comp["error"] = m["error"]
        self._set(str(m["component"]), comp)

    # ---- sampling (1 Hz)
    def _set(self, name: str, comp: dict) -> None:
        comp.setdefault("t", time.time())
        with self.lock:
            self.components[name] = comp
            h = self.history.setdefault(name, deque(maxlen=HISTORY))
            h.append((comp["t"], comp.get("cpu_pct")))

    def sample(self) -> None:
        now = time.monotonic()
        if now - self.ids_t > 10.0 or not self.ids:
            self.ids = list_containers(self.prefixes)
            self.ids_t = now
        for name, cid in self.ids.items():
            scope = container_scope(cid)
            if scope is None:
                continue
            use, mem = cpu_usage_usec(scope), read_int(scope / "memory.current")
            prev = self.prev_cpu.get(cid)                # by id: a recreated container starts from zero again
            self.prev_cpu[cid] = (now, use)
            cpu = None
            if prev and use is not None and prev[1] is not None and now > prev[0] and use >= prev[1]:
                cpu = 100.0 * (use - prev[1]) / 1e6 / (now - prev[0])
            self._set(name, {"kind": "container", "id": cid[:12], "cpu_pct": cpu,
                             "mem_mb": None if mem is None else mem / 1e6, "metrics": {}})
        ht = host_cpu_times()
        if ht is not None:
            if self.prev_host is not None and ht[0] > self.prev_host[0]:
                busy = 1.0 - (ht[1] - self.prev_host[1]) / (ht[0] - self.prev_host[0])
                hm = host_mem_mb()
                load = os.getloadavg()[0] if hasattr(os, "getloadavg") else None
                self._set("host", {"kind": "host", "cpu_pct": 100.0 * busy * self.ncpu,
                                   "mem_mb": hm[0] if hm else None,
                                   "metrics": {"cores": self.ncpu, "load1": load,
                                               "mem_total_mb": hm[1] if hm else None}})
            self.prev_host = ht
        if self.nvml is not None:
            self._gpu()
        t = os.times()
        used = t.user + t.system
        if self.self_cpu is not None and now > self.self_cpu[0]:
            from uw.metrics import rss_mb
            self._set("costprobe", {"kind": "probe", "cpu_pct": 100.0 * (used - self.self_cpu[1]) / (now - self.self_cpu[0]),
                                    "mem_mb": rss_mb(), "metrics": {"containers": len(self.ids)}})
        self.self_cpu = (now, used)

    def _gpu(self) -> None:
        nv = self.nvml
        try:
            h = nv.nvmlDeviceGetHandleByIndex(0)
            util = nv.nvmlDeviceGetUtilizationRates(h)
            try:                                    # v2: "used" without the driver's reservation, as nvidia-smi shows
                mem = nv.nvmlDeviceGetMemoryInfo(h, version=nv.nvmlMemory_v2)
            except (AttributeError, TypeError, nv.NVMLError):
                mem = nv.nvmlDeviceGetMemoryInfo(h)
            procs = {}
            for getter in ("nvmlDeviceGetComputeRunningProcesses", "nvmlDeviceGetGraphicsRunningProcesses"):
                for p in getattr(nv, getter)(h) or []:
                    used = getattr(p, "usedGpuMemory", None)
                    if used is not None:
                        procs[p.pid] = max(procs.get(p.pid, 0), used)
            per = {}
            for pid, used in procs.items():
                owner = container_of_pid(pid, self.ids) or f"pid {pid}"
                per[owner] = per.get(owner, 0.0) + used / 1e6
            self._set("gpu", {"kind": "gpu", "cpu_pct": None, "util_pct": util.gpu, "mem_mb": mem.used / 1e6,
                              "metrics": {"name": nv.nvmlDeviceGetName(h) if hasattr(nv, "nvmlDeviceGetName") else "",
                                          "mem_total_mb": mem.total / 1e6, "util_pct": util.gpu,
                                          "mem_util_pct": util.memory, "processes": len(procs)}})
            with self.lock:
                for name, comp in self.components.items():
                    if comp.get("kind") == "container":
                        comp["vram_mb"] = per.get(name)
                self.components["gpu"]["vram_by_owner"] = per
        except Exception as exc:                    # noqa: BLE001
            self._set("gpu", {"kind": "gpu", "error": repr(exc)[:200], "metrics": {}})

    # ---- outputs
    def snapshot(self) -> dict:
        now = time.time()
        with self.lock:
            comps = {k: dict(v, age_s=round(now - v.get("t", now), 2)) for k, v in self.components.items()}
            spark = {k: [c for _, c in h] for k, h in self.history.items()}
        return {"proto": "uwcost/1", "t": now, "host": socket.gethostname(), "components": comps, "cpu_history": spark,
                "nvml_error": self.nvml_error}

    def cockpit_values(self, snap: dict) -> dict:
        out = {}
        for name, (comp, field) in COCKPIT.items():
            c = snap["components"].get(comp)
            if c is None or c.get("age_s", 99) > 5:
                continue
            v = c.get(field, c.get("metrics", {}).get(field))
            if isinstance(v, (int, float)) and math.isfinite(v):
                out[name] = float(v)
        return out


# ----------------------------------------------------------------------------------------------- the page
def sparkline(values, w: int = 160, h: int = 28, vmax: float | None = None) -> str:
    v = [x for x in values if isinstance(x, (int, float)) and math.isfinite(x)]
    if len(v) < 2:
        return f'<svg width="{w}" height="{h}"></svg>'
    top = vmax or max(max(v), 1e-9)
    n = len(values)
    pts = []
    for i, x in enumerate(values):
        if isinstance(x, (int, float)) and math.isfinite(x):
            pts.append(f"{w * i / max(n - 1, 1):.1f},{h - 2 - (h - 4) * min(x / top, 1.0):.1f}")
    return (f'<svg width="{w}" height="{h}" viewBox="0 0 {w} {h}"><polyline fill="none" stroke="currentColor" '
            f'stroke-width="1.5" points="{" ".join(pts)}"/></svg>')


def fmt(x, nd=1) -> str:
    return "" if not isinstance(x, (int, float)) or not math.isfinite(x) else f"{x:.{nd}f}"


def page(snap: dict) -> str:
    rows = []
    order = sorted(snap["components"].items(), key=lambda kv: ({"host": 0, "gpu": 1, "process": 2, "container": 3,
                                                               "probe": 5}.get(kv[1].get("kind"), 4), kv[0]))
    for name, c in order:
        m = c.get("metrics", {})
        key = ", ".join(f"{k} {fmt(v, 2) if isinstance(v, float) else v}" for k, v in list(m.items())[:6]
                        if isinstance(v, (int, float, str)))
        stale = c.get("age_s", 0) > 5
        rows.append(f"<tr class='{'stale' if stale else ''}'><td>{html.escape(name)}</td><td>{c.get('kind', '')}</td>"
                    f"<td class=n>{fmt(c.get('cpu_pct'))}</td><td class=n>{fmt(c.get('mem_mb'), 0)}</td>"
                    f"<td class=n>{fmt(c.get('vram_mb'), 0)}</td>"
                    f"<td>{sparkline(snap['cpu_history'].get(name, []))}</td>"
                    f"<td class=k>{html.escape(key)}</td></tr>")
    return f"""<!doctype html><html><head><meta charset="utf-8"><meta http-equiv="refresh" content="2">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Pool cost</title>
<style>
:root {{ --bg:#fff; --fg:#1d2733; --mut:#6b7785; --line:#e3e7ec; }}
@media (prefers-color-scheme: dark) {{ :root {{ --bg:#11161c; --fg:#dde3ea; --mut:#8b96a3; --line:#26303a; }} }}
body {{ background:var(--bg); color:var(--fg); font:13px/1.35 system-ui,sans-serif; margin:12px; }}
table {{ border-collapse:collapse; width:100%; }} td,th {{ padding:3px 8px; border-bottom:1px solid var(--line);
text-align:left; white-space:nowrap; }} th {{ color:var(--mut); font-weight:500; }} .n {{ text-align:right;
font-variant-numeric:tabular-nums; }} .k {{ color:var(--mut); font-size:12px; white-space:normal; }}
.stale {{ opacity:.45; }} svg {{ color:#3b82c4; vertical-align:middle; }}
</style></head><body>
<div style="color:var(--mut)">{html.escape(snap['host'])} · {time.strftime('%H:%M:%S', time.localtime(snap['t']))} ·
CPU in % of one core · memory in MB</div>
<table><tr><th>component</th><th>kind</th><th class=n>CPU %</th><th class=n>RAM</th><th class=n>VRAM</th>
<th>CPU, 2 min</th><th>metrics</th></tr>{''.join(rows)}</table></body></html>"""


def serve_http(probe: Probe, bind: tuple):
    class H(BaseHTTPRequestHandler):
        def do_GET(self):  # noqa: N802
            snap = probe.snapshot()
            if self.path.startswith("/json"):
                body, ctype = json.dumps(snap, default=str).encode(), "application/json"
            elif self.path in ("/", "/index.html"):
                body, ctype = page(snap).encode(), "text/html; charset=utf-8"
            else:
                self.send_response(404)
                self.end_headers()
                return
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_):
            pass

    srv = ThreadingHTTPServer(bind, H)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def listen_udp(probe: Probe, bind: tuple):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(bind)

    def loop():
        while True:
            try:
                data, addr = sock.recvfrom(65536)
            except OSError:
                return
            probe.on_datagram(data, addr)
    threading.Thread(target=loop, daemon=True).start()
    return sock


def named_value_float(name: str, value: float, boot_ms: int, sysid: int = 1, compid: int = 98) -> dict:
    """mavlink2rest's JSON for one NAMED_VALUE_FLOAT (the name as 10 characters, NUL padded)."""
    chars = list(name[:10]) + ["\u0000"] * (10 - len(name[:10]))
    return {"header": {"system_id": sysid, "component_id": compid, "sequence": 0},
            "message": {"type": "NAMED_VALUE_FLOAT", "time_boot_ms": int(boot_ms) & 0xFFFFFFFF, "name": chars,
                        "value": float(value)}}


def hostport(s: str) -> tuple:
    host, _, port = s.rpartition(":")
    return (host or "0.0.0.0", int(port))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--http", default="0.0.0.0:9022", help="the page and /json (default %(default)s)")
    ap.add_argument("--listen", default="0.0.0.0:9021", help="uwmetrics/1 datagrams (default %(default)s)")
    ap.add_argument("--containers", default="uw-,extension-", help="name prefixes of the containers to measure")
    ap.add_argument("--blueos", default="", help="BlueOS base URL: send NAMED_VALUE_FLOAT to Cockpit via mavlink2rest")
    ap.add_argument("--period", type=float, default=1.0)
    ap.add_argument("--no-nvml", action="store_true")
    args = ap.parse_args(argv)
    probe = Probe(tuple(p for p in args.containers.split(",") if p), nvml=not args.no_nvml)
    listen_udp(probe, hostport(args.listen))
    serve_http(probe, hostport(args.http))
    print(f"costprobe: datagrams on UDP {args.listen}, page on http://{args.http}/ and /json"
          + (f", NAMED_VALUE_FLOAT via {args.blueos}" if args.blueos else "")
          + ("" if probe.nvml else f" (no NVML: {probe.nvml_error})"), flush=True)
    t0 = time.monotonic()
    next_t = t0
    try:
        while True:
            probe.sample()
            if args.blueos:
                snap = probe.snapshot()
                for name, v in probe.cockpit_values(snap).items():
                    body = json.dumps(named_value_float(name, v, int(1000 * (time.monotonic() - t0)))).encode()
                    req = urllib.request.Request(f"{args.blueos.rstrip('/')}/mavlink2rest/mavlink", data=body,
                                                 method="POST", headers={"Content-Type": "application/json"})
                    try:
                        urllib.request.urlopen(req, timeout=0.5).read()
                    except OSError:
                        break
            next_t += args.period
            time.sleep(max(0.0, next_t - time.monotonic()))
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
