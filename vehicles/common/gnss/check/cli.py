"""`uw gnss check`: the commands (the settings come from uw/gnss.py: gnss.example with gnss.local over it)."""
from __future__ import annotations

import argparse
import datetime as dt
import json
import logging
import signal
import socket
import sys
import threading
from pathlib import Path

import yaml

from uw.config import merge
from uw.deps import require

from . import campaign, reference
from .doctor import Doctor
from .live import Live, TestError, open_port
from .session import Session, git_commit

WS = Path(__file__).resolve().parents[4]
CONFIG_DIR = WS / "deploy" / "hil" / "gnss"
USAGE = """uw gnss check doctor                          only the checks, about a minute
uw gnss check static --point P1               S2, S3, S4 and the report
uw gnss check static --point P1 --quick       the 5 minute version
uw gnss check analyze SESSION                 the report again, no receiver needed
uw gnss check compare SESSION SESSION [...]   one report over sessions and points
uw gnss check dynamic D1|D2|D3|D4             not implemented yet
"""


def load_check(extra: str | None = None) -> dict:
    cfg = yaml.safe_load((CONFIG_DIR / "check.yaml").read_text(encoding="utf-8"))
    if extra:
        cfg = merge(cfg, yaml.safe_load(Path(extra).read_text(encoding="utf-8")) or {})
    return cfg


def fake_corrections() -> int:
    """For --sim: the repo's fake caster on a free port of this machine."""
    from sim.tools import fake_caster
    srv = socket.socket()
    srv.bind(("127.0.0.1", 0))
    srv.listen()

    def serve():
        while True:
            conn, addr = srv.accept()
            threading.Thread(target=fake_caster.handle, args=(conn, addr, False, lambda *_: None), daemon=True).start()

    threading.Thread(target=serve, daemon=True).start()
    return srv.getsockname()[1]


def antenna_height(value: float | None, sim: bool) -> float | None:
    """Asked at every session, never carried over in silence."""
    if value is not None:
        return value
    if sim:
        return None
    if not sys.stdin.isatty():
        raise SystemExit("uw gnss check: --height M is needed (the antenna's height over the mark, in metres)")
    while True:
        text = input("Altezza dell'antenna sul punto [m] (vuoto = ignota): ").strip().replace(",", ".")
        if not text:
            return None
        try:
            return float(text)
        except ValueError:
            print("un numero in metri, per esempio 0.125")


def open_live(args, cfg, check, session, stream=None) -> Live:
    if args.sim:
        from ..sim import SimReceiver
        stream = stream or SimReceiver(rate_hz=cfg["rate_hz"])
        return Live(stream, session, cfg, check, "SIM")
    stream, device = open_port(args.port or cfg.get("port"), cfg["baud"])
    return Live(stream, session, cfg, check, device)


def record(args, cfg: dict, kind: str, stream=None) -> int:
    """``doctor`` and ``static``: the checks, then (static) the tests, then the report."""
    require("pyubx2", "pyubx2", "1.4.2")
    check = load_check(args.check_config)
    quick = getattr(args, "quick", False)
    point = args.point or ("SIM" if args.sim else None)
    if kind == "static" and not point:
        raise SystemExit("uw gnss check static: --point NAME is needed")
    points = reference.load_points(args.points or CONFIG_DIR / "points.yaml")
    if args.sim:
        cfg["ntrip"] = {**cfg["ntrip"], "host": "127.0.0.1", "port": fake_corrections(), "mount": "TEST",
                        "user": None, "password": None}
    mount = args.mount or cfg["ntrip"].get("mount")
    nc = cfg["ntrip"]
    record_ = points["points"].get(point)
    height = antenna_height(args.height, args.sim) if kind == "static" else None
    log_root = args.logdir or cfg["log_dir"]
    Path(log_root).expanduser().mkdir(parents=True, exist_ok=True)

    session = Session(log_root, f"{point or 'doctor'}{'_sim' if args.sim else ''}",
                      {"kind": kind, "point": point, "sim": args.sim, "quick": quick, "mount": mount,
                       "antenna_height_m": height, "antenna_azimuth_deg": args.antenna_azimuth, "note": args.note,
                       "reference": record_, "git": git_commit(WS), "rate_hz": cfg["rate_hz"]},
                      secrets=[nc.get("user"), nc.get("password")])

    def stop(*_):
        raise KeyboardInterrupt

    previous = signal.signal(signal.SIGTERM, stop)
    live, outcome, error, recorded = None, "failed", None, False
    try:
        live = open_live(args, cfg, check, session, stream)
        doctor = Doctor(live, check)
        doctor.computer(session.dir)
        session.event("doctor_start")
        got = doctor.receiver()
        if doctor.ok:
            got.update(doctor.corrections(mount))
        session.manifest.update(got, doctor=doctor.results)
        session.save()
        session.event("doctor_end", ok=doctor.ok)
        if not doctor.ok:
            error = "doctor: " + ", ".join(r["name"] for r in doctor.results if r["status"] == "fail")
            print("\nLa prova non parte: risolvi i punti segnati NO.", file=sys.stderr)
        elif kind == "doctor":
            outcome = "complete"
        else:
            recorded = True
            campaign.Campaign(live, campaign.plan(check, quick), mount).run(args.with_autonomous)
            outcome = "complete"
    except KeyboardInterrupt:
        outcome, error = "incomplete", "interrotta dall'utente"
    except TestError as exc:
        outcome, error = "incomplete" if recorded else "failed", str(exc)
        print(f"\n{exc}", file=sys.stderr)
    except Exception as exc:
        outcome, error = "incomplete" if recorded else "failed", f"{type(exc).__name__}: {exc}"
        raise
    finally:
        signal.signal(signal.SIGTERM, previous)
        if live:
            live.close()
        session.finish(outcome, error)
        print(f"\nSessione ({outcome}): {session.dir}", file=sys.stderr)

    if recorded:
        analyze(session.dir, check, points)
        if not args.sim:
            left = campaign.missing(log_root, check["campaign"])
            print("\nPer la campagna manca:\n  " + "\n  ".join(left) if left else "\nCampagna completa.")
    return 0 if outcome == "complete" else 1


def analyze(folder, check: dict, points: dict) -> None:
    from .report import report
    met = report(folder, check, points)
    print()
    for v in met["verdicts"]:
        print(f"{v['what']:<13} {v['status']:<15} {v['text']}")
    print(f"\nReport: {Path(folder) / 'report.html'}")


def main(argv: list[str], cfg: dict | None = None, stream=None) -> int:
    from uw.gnss import load_config
    ap = argparse.ArgumentParser(prog="uw gnss check", usage=USAGE, description=__doc__)
    ap.add_argument("command", choices=["doctor", "static", "analyze", "compare", "dynamic"])
    ap.add_argument("sessions", nargs="*")
    ap.add_argument("--point")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--with-autonomous", action="store_true", help="S1 too: 30 minutes without corrections")
    ap.add_argument("--height", type=float, help="antenna height over the mark [m]")
    ap.add_argument("--antenna-azimuth", type=float, help="where the antenna's cable exit points [deg] (S6)")
    ap.add_argument("--note")
    ap.add_argument("--mount", help="NTRIP mountpoint (default: ntrip.mount of gnss.local)")
    ap.add_argument("--sim", action="store_true", help="simulated receiver and caster")
    ap.add_argument("--port")
    ap.add_argument("--logdir")
    ap.add_argument("--points", help="default: deploy/hil/gnss/points.yaml")
    ap.add_argument("--config", help="settings merged over gnss.example (default: deploy/hil/gnss/gnss.local)")
    ap.add_argument("--check-config", help="durations and thresholds merged over check.yaml")
    ap.add_argument("--out", help="compare: where to write compare.html")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.WARNING,
                        format="%(asctime)s %(name)s: %(message)s", datefmt="%H:%M:%S")
    cfg = cfg or load_config(args.config)

    if args.command == "dynamic":
        print("uw gnss check dynamic: D1 braccio rotante, D2 linea dritta, D3 stop and go, D4 giro chiuso. Non ancora "
              "implementate: si fanno dopo le statiche (docs/GNSS_CHECK.md).", file=sys.stderr)
        return 2
    if args.command in ("doctor", "static"):
        return record(args, cfg, args.command, stream)

    check = load_check(args.check_config)
    points = reference.load_points(args.points or CONFIG_DIR / "points.yaml")
    if not args.sessions:
        ap.error(f"{args.command}: give the session folder(s)")
    folders = [Path(s).expanduser() for s in args.sessions]
    for f in folders:
        if not (f / "raw.ubx").is_file():
            raise SystemExit(f"uw gnss check: {f} is not a session folder (no raw.ubx)")
    if args.command == "analyze":
        for f in folders:
            analyze(f, check, points)
        return 0
    from .report import compare
    out = Path(args.out).expanduser() if args.out else \
        Path(cfg["log_dir"]).expanduser() / f"compare_{dt.datetime.now():%Y%m%d_%H%M%S}"
    print(f"Report: {compare(folders, check, points, out)}")
    return 0
