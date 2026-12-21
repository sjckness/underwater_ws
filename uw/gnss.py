"""`uw gnss`: the RTK GNSS receiver on this machine (imported from gnss_lab's live.py).

    python -m uw gnss live [--sim] [--ntrip]     read the receiver, dashboard on http://127.0.0.1:18080, log
    python -m uw gnss live --target hil-pi       the receiver plugged into that machine, read through SSH
    python -m uw gnss analyze SESSION [...]      precision (and accuracy, with --ref) of a logged session
    python -m uw gnss mounts                     the caster's mountpoints
    python -m uw gnss check doctor|static|...    precision and accuracy tests (./gnss_check.sh, docs/GNSS_CHECK.md)

Settings: deploy/hil/gnss/gnss.example with gnss.local (not in git) merged over it; the command line wins.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import logging
import signal
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import yaml

from .config import merge
from .deps import require

WS = Path(__file__).resolve().parents[1]
CONFIG_DIR = WS / "deploy" / "hil" / "gnss"
WEB = WS / "vehicles" / "common" / "gnss" / "web"
SECRETS = ("user", "password")               # of the ntrip section: never logged, never written to a session

log = logging.getLogger("gnss")


def load_config(local: str | Path | None = None) -> dict:
    cfg = yaml.safe_load((CONFIG_DIR / "gnss.example").read_text(encoding="utf-8"))
    path = Path(local) if local else CONFIG_DIR / "gnss.local"
    if path.is_file():
        cfg = merge(cfg, yaml.safe_load(path.read_text(encoding="utf-8")) or {})
    elif local:
        sys.exit(f"uw gnss: {path} not found")
    return cfg


class App:
    def __init__(self):
        from vehicles.common.gnss.stats import StatsWindow, Timeline
        self.lock = threading.Lock()
        self.track = deque(maxlen=20000)      # (seq, lat, lon, carr)
        self.seq = 0
        self.last = None
        self.sats = []
        self.rtcm_status = deque(maxlen=50)
        self.stats = StatsWindow()
        self.stats_cache = (0.0, {})
        self.timeline = Timeline(t0=time.time())
        self.base = None
        self.rf = []
        self.receiver = None
        self.ntrip = None
        self.meta = {}

    def on_epoch(self, ep):
        with self.lock:
            self.last = ep
            if ep.get("fix_ok") and ep.get("lat") is not None:
                self.seq += 1
                self.track.append((self.seq, round(ep["lat"], 9), round(ep["lon"], 9), ep.get("carr", 0)))
        self.stats.add(ep)
        self.timeline.add(ep["t"], ep.get("fix_ok"), ep.get("fix"), ep.get("carr"))

    def on_base(self, base):
        with self.lock:
            self.base = base

    def on_rf(self, blocks):
        with self.lock:
            self.rf = blocks

    def on_sats(self, sats):
        with self.lock:
            self.sats = sats

    def on_rtcm_status(self, m):
        m["t"] = time.time()
        with self.lock:
            self.rtcm_status.append(m)

    def state(self, since=0):
        now = time.time()
        if now - self.stats_cache[0] > 1.0:
            self.stats_cache = (now, self.stats.compute())
        with self.lock:
            last = dict(self.last) if self.last else None
            track = [t for t in self.track if t[0] > since]
            if len(track) > 5000:
                track = track[-5000:]
            recent = [m for m in self.rtcm_status if now - m["t"] < 10]
            used_types = sorted({m["type"] for m in recent})
            return {
                "now": now, "meta": self.meta, "epoch": last, "seq": self.seq,
                "track": track, "sats": self.sats, "stats": self.stats_cache[1],
                "base": self.base, "rf": self.rf, "timeline": self.timeline.summary(),
                "ntrip": self.ntrip.info() if self.ntrip else None,
                "rx_rtcm": {"types_10s": used_types, "count_10s": len(recent),
                            "crc_failed_10s": sum(m["crc_failed"] for m in recent)},
                "epochs": self.receiver.n_epochs if self.receiver else 0,
            }


def make_handler(app):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            u = urlparse(self.path)
            q = parse_qs(u.query)
            if u.path in ("/", "/index.html"):
                return self._send(200, (WEB / "index.html").read_bytes(), "text/html; charset=utf-8")
            if u.path == "/api/state":
                return self._send(200, app.state(int(q.get("since", ["0"])[0])))
            if u.path.startswith("/vendor/"):          # leaflet, served here: the dashboard works offline
                web = WEB.resolve()
                f = (web / u.path.lstrip("/")).resolve()
                if f.is_file() and web in f.parents:
                    ctype = {".js": "application/javascript", ".css": "text/css",
                             ".png": "image/png", ".svg": "image/svg+xml"}.get(f.suffix, "application/octet-stream")
                    return self._send(200, f.read_bytes(), ctype)
            self._send(404, {"error": "not found"})

        def do_POST(self):
            u = urlparse(self.path)
            q = parse_qs(u.query)
            if u.path == "/api/reset":
                app.stats.reset()
            elif u.path == "/api/ref":
                if q.get("mode", ["mean"])[0] == "clear":
                    app.stats.ref = None
                else:
                    app.stats.set_ref_to_mean()
            elif u.path == "/api/filter":
                app.stats.filter = q.get("f", ["all"])[0]
            else:
                return self._send(404, {"error": "not found"})
            app.stats_cache = (0.0, {})
            self._send(200, {"ok": True, "ref": app.stats.ref, "filter": app.stats.filter})
    return H


def mounts(cfg: dict) -> int:
    from vehicles.common.gnss.ntrip import sourcetable
    nc = cfg["ntrip"]
    if not nc.get("host"):
        sys.exit("uw gnss: ntrip.host is missing in deploy/hil/gnss/gnss.local")
    port = nc.get("port", 2101)
    try:
        lines = sourcetable(nc["host"], port, nc.get("user"), nc.get("password"))
    except OSError as exc:
        sys.exit(f"uw gnss: cannot reach the NTRIP caster {nc['host']}:{port}: {exc}")
    if not lines:
        sys.exit(f"uw gnss: no mountpoint from {nc['host']}:{port}: check the caster, the port and your access")
    for line in lines:
        f = line.split(";")
        # STR;mount;id;format;format-details;carrier;nav-system;network;country;lat;lon;nmea;...
        print(f"{f[1]:<20} {f[3]:<10} sys={f[6]:<28} lat={f[9]:>8} lon={f[10]:>8} nmea={f[11]}  {f[4][:60]}")
    return 0


def live(args, cfg: dict) -> int:
    require("pyubx2", "pyubx2", "1.4.2")
    from vehicles.common.gnss.ntrip import NtripClient
    from vehicles.common.gnss.receiver import Receiver, configure_f9p, find_port

    nc = cfg["ntrip"]
    if args.ntrip and not (nc.get("host") and nc.get("mount")):
        sys.exit("uw gnss: --ntrip needs ntrip.host and ntrip.mount in deploy/hil/gnss/gnss.local")

    # The HTTP port first, then the receiver, then the session folder: a start that fails leaves nothing behind
    # (a busy port used to end in a folder with an empty raw.ubx).
    app = App()
    host, hport = cfg["http"]["host"], cfg["http"]["port"]
    try:
        srv = ThreadingHTTPServer((host, hport), make_handler(app))
    except OSError as exc:
        sys.exit(f"uw gnss: cannot open the dashboard on {host}:{hport} ({exc.strerror}): is another `uw gnss live` "
                 "running? (--http-port)")

    if args.target:                      # the receiver is on another machine: the SSH channel is its serial port
        from vehicles.common.gnss.remote import RemoteSerialError, SshSerial

        from . import targets
        from .remote import Remote
        try:
            stream = SshSerial(Remote(targets.load(args.target)).ssh_argv(), args.port)
        except (RemoteSerialError, targets.TargetError) as exc:
            sys.exit(f"uw gnss: {args.target}: {exc}")
        port_name = f"{args.target}:{stream.device}"
    elif args.sim:
        from vehicles.common.gnss.sim import SimReceiver
        stream = SimReceiver(rate_hz=cfg["rate_hz"], move=args.sim_move)
        port_name = "SIM"
    else:
        serial = require("serial", "pyserial", "3.5")
        port_name = cfg["port"] or find_port()
        if not port_name:
            sys.exit("uw gnss: no receiver found. Plug it in or pass --port /dev/ttyACM0 "
                     "(and check you are in the 'dialout' group).")
        try:                             # exclusive: two readers of one port each get half of the messages
            stream = serial.Serial(port_name, cfg["baud"], timeout=1, exclusive=True)
        except serial.SerialException as exc:
            sys.exit(f"uw gnss: cannot open {port_name}: {exc}")

    sess = dt.datetime.now().strftime("%Y%m%d_%H%M%S") + ("_sim" if args.sim else "")
    log_dir = Path(args.logdir or cfg["log_dir"]).expanduser() / sess
    log_dir.mkdir(parents=True, exist_ok=True)
    if not args.no_config:
        configure_f9p(stream, cfg["iface"], cfg["rate_hz"], raw=cfg["raw"])

    app.meta = {"port": port_name, "session": sess, "log_dir": str(log_dir), "rate": cfg["rate_hz"],
                "sim": args.sim, "ntrip_enabled": args.ntrip}
    app.timeline.t0 = time.time()
    rx = Receiver(stream, str(log_dir), app.on_epoch, app.on_sats, app.on_rtcm_status, app.on_base, app.on_rf)
    app.receiver = rx
    rx.start()

    if args.ntrip:
        app.ntrip = NtripClient(nc["host"], nc.get("port", 2101), nc["mount"], nc.get("user"),
                                nc.get("password"), write=rx.write, get_position=lambda: rx.last_epoch,
                                gga_interval=nc.get("gga_interval", 10), v2=nc.get("v2", False))
        app.ntrip.start()

    with open(log_dir / "session.json", "w") as f:
        json.dump({**app.meta, "args": vars(args),
                   "ntrip": {k: v for k, v in nc.items() if k not in SECRETS} if args.ntrip else None}, f, indent=2)

    log.info("port %s | log in %s | map: http://%s:%d", port_name, log_dir,
             "localhost" if host in ("127.0.0.1", "0.0.0.0") else host, hport)
    threading.Thread(target=srv.serve_forever, daemon=True).start()

    def _term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _term)
    try:
        while True:
            time.sleep(5)
            if args.target and not stream.alive():
                log.error("the SSH connection to %s is gone: stopping", args.target)
                break
            ep = rx.last_epoch
            if ep:
                hacc = "-" if ep["hacc"] is None or not ep["fix_ok"] else f"{ep['hacc'] / 1000:.3f} m"
                nt = app.ntrip.info() if app.ntrip else None
                extra = f" | NTRIP {nt['status']} {nt['bytes'] // 1024} kB" if nt else ""
                log.info("%-9s sat=%s hAcc=%s epochs=%d%s", ep["label"], ep["nsv"], hacc, rx.n_epochs, extra)
            else:
                log.info("waiting for the receiver ... (epochs: %d)", rx.n_epochs)
    except KeyboardInterrupt:
        pass
    finally:
        if app.ntrip:
            app.ntrip.stop()
        if args.target:
            stream.close()
        rx.stop()
        srv.shutdown()
        log.info("log saved in %s", log_dir)
    return 0


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv[:1] == ["analyze"]:                  # its own parser, and matplotlib only when asked for
        from vehicles.common.gnss.analyze import main as analyze
        analyze(argv[1:])
        return 0
    if argv[:1] == ["check"]:
        from vehicles.common.gnss.check.cli import main as check
        return check(argv[1:])
    ap = argparse.ArgumentParser(prog="uw gnss", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["live", "analyze", "mounts"])
    ap.add_argument("--config", help="settings merged over gnss.example (default: deploy/hil/gnss/gnss.local)")
    ap.add_argument("--port", help="serial port (default: the first u-blox)")
    ap.add_argument("--target", help="read the receiver of this deploy target (deploy/targets) through SSH")
    ap.add_argument("--baud", type=int)
    ap.add_argument("--iface", choices=["usb", "uart1", "uart2"], help="the receiver's port we are on")
    ap.add_argument("--rate", type=int, help="navigation rate [Hz]")
    ap.add_argument("--no-config", action="store_true", help="do not touch the receiver's configuration")
    ap.add_argument("--no-raw", action="store_true", help="no RAWX/SFRBX (no PPK)")
    ap.add_argument("--sim", action="store_true", help="simulated receiver")
    ap.add_argument("--sim-move", action="store_true", help="simulated receiver on a 5 m circle")
    ap.add_argument("--ntrip", action="store_true", help="RTK corrections from the ntrip section")
    ap.add_argument("--logdir")
    ap.add_argument("--host", help="0.0.0.0 to see the map from another machine")
    ap.add_argument("--http-port", type=int)
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(name)s: %(message)s", datefmt="%H:%M:%S")

    cfg = load_config(args.config)
    for key, val in (("port", args.port), ("baud", args.baud), ("iface", args.iface), ("rate_hz", args.rate)):
        if val is not None:
            cfg[key] = val
    if args.no_raw:
        cfg["raw"] = False
    for key, val in (("host", args.host), ("port", args.http_port)):
        if val is not None:
            cfg["http"][key] = val
    return mounts(cfg) if args.command == "mounts" else live(args, cfg)
