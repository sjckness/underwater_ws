"""The static tests S1-S4 on one point. Every phase is marked in events.jsonl; the numbers come later, from the
logs (``analysis``), so a session can be analysed again without a receiver."""
from __future__ import annotations

import datetime as dt
import json
import time
from pathlib import Path

from uw.config import merge
from .live import Live, TestError


def plan(check: dict, quick: bool) -> dict:
    return merge(check["static"], check["quick"]) if quick else check["static"]


class Campaign:
    def __init__(self, live: Live, static: dict, mount: str):
        self.live, self.p, self.mount = live, static, mount
        self.event = live.session.event

    def phase(self, name: str, seconds: float):
        self.live.phase = name
        self.event("phase_start", phase=name)
        self.live.wait(seconds)
        self.event("phase_end", phase=name)

    def _restart(self) -> None:
        """A GNSS restart, proven by the solution dropping out of RTK, and the configuration still there.

        u-blox ZED-F9P Interface Description UBX-18010854 (R06), UBX-CFG-RST: resetMode 0x02 restarts the GNSS
        part only, and RAM settings are lost only on a power cycle, a hardware reset or a complete software
        reset. That the ambiguities go too is not written there: hence the check below, at every restart."""
        live = self.live
        n0 = live.rx.n_epochs
        live.rx.reset_gnss()
        dropped = live.wait(self.p["s3"]["drop_timeout_s"],
                            until=lambda: live.rx.n_epochs > n0 + 2 and live.carr() in (None, 0))
        if not dropped:
            raise TestError("dopo CFG-RST la soluzione è rimasta RTK: il riavvio non ha azzerato le ambiguità, "
                            "S3 non sarebbe valida")
        live.verify_config()

    def s1(self):
        """Autonomous: no corrections, and a restart so that none is left in the receiver."""
        self.live.ntrip_stop()
        self.live.phase = "S1 senza correzioni"
        self._restart()
        self.live.wait(120, until=lambda: self.live.carr() == 0)
        self.phase("S1", self.p["s1_s"])

    def s2(self):
        if self.live.ntrip is None:
            self.live.ntrip_start(self.mount)
        self.phase("S2", self.p["s2_s"])

    def s3(self):
        live, p = self.live, self.p["s3"]
        start = time.monotonic()
        for i in range(1, p["restarts"] + 1):
            if time.monotonic() - start + p["fix_timeout_s"] + p["record_s"] > p["budget_s"]:
                self.event("s3_out_of_time", phase="S3", done=i - 1, planned=p["restarts"])
                print(f"\nS3: tempo finito, {i - 1} riavvii su {p['restarts']}", file=live.out)
                break
            live.phase = f"S3 {i}/{p['restarts']}"
            self.event("restart_start", phase="S3", index=i)
            self._restart()
            t0 = dt.datetime.now().timestamp()
            fixed = live.wait(p["fix_timeout_s"], until=lambda: live.carr() == 2)
            self.event("restart_fixed" if fixed else "restart_no_fix", phase="S3", index=i,
                       waited_s=round(dt.datetime.now().timestamp() - t0, 1))
            if fixed:
                self.event("record_start", phase="S3", index=i)
                live.wait(p["record_s"])
                self.event("record_end", phase="S3", index=i)
            self.event("restart_end", phase="S3", index=i)

    def s4(self):
        live, p = self.live, self.p["s4"]
        live.phase = "S4 attesa fixed"
        live.wait(self.p["s3"]["fix_timeout_s"], until=lambda: live.carr() == 2)
        live.phase = "S4"
        self.event("phase_start", phase="S4")
        live.wait(p["before_s"])
        live.ntrip_stop()
        self.event("ntrip_off", phase="S4")
        live.phase = "S4 NTRIP spento"
        live.wait(p["off_s"])
        live.ntrip_start(self.mount)
        self.event("ntrip_on", phase="S4")
        live.phase = "S4 NTRIP riacceso"
        live.wait(max(0.0, p["total_s"] - p["before_s"] - p["off_s"]))
        self.event("phase_end", phase="S4")

    def run(self, with_autonomous: bool):
        if with_autonomous:
            self.s1()
        self.s2()
        self.s3()
        self.s4()


def missing(log_dir: str | Path, rules: dict) -> list[str]:
    """What the recorded sessions still lack for a complete campaign (simulated sessions do not count)."""
    done: dict[str, list[dt.datetime]] = {}
    for f in sorted(Path(log_dir).expanduser().glob("*/manifest.json")):
        try:
            m = json.loads(f.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if m.get("kind") == "static" and m.get("outcome") == "complete" and not m.get("sim") and not m.get("quick"):
            done.setdefault(m.get("point"), []).append(dt.datetime.fromisoformat(m["created"]))
    out = []
    if len(done) < rules["points"]:
        out.append(f"punti provati {len(done)} su {rules['points']}")
    for point, times in done.items():
        kept = []
        for t in sorted(times):
            if not kept or (t - kept[-1]).total_seconds() >= rules["apart_h"] * 3600:
                kept.append(t)
        if len(kept) < rules["sessions_per_point"]:
            next_t = kept[-1] + dt.timedelta(hours=rules["apart_h"])
            out.append(f"{point}: {len(kept)} sessioni valide su {rules['sessions_per_point']} (la prossima dopo le "
                       f"{next_t:%H:%M del %d/%m})")
        days = len({t.date() for t in kept})
        if days < rules["distinct_days"]:
            out.append(f"{point}: tutte le sessioni nello stesso giorno: ne serve una in un altro")
    return out
