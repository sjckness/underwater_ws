"""A session folder read back: everything is recomputed from raw.ubx and events.jsonl, so a report can be made
again later, without a receiver, also for sessions logged by ``uw gnss live`` (no events: one segment)."""
from __future__ import annotations

import calendar
import json
from pathlib import Path

import numpy as np

from .signals import dual_band


def _json(path: Path) -> dict:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def _lines(path: Path) -> list[dict]:
    """A JSON-lines file; a last line cut by a crash is left out."""
    out = []
    if path.is_file():
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            try:
                out.append(json.loads(line))
            except ValueError:
                continue
    return out


class Log:
    def __init__(self, folder: str | Path):
        from uw.deps import require
        require("pyubx2", "pyubx2", "1.4.2")
        self.dir = Path(folder).expanduser()
        raw = self.dir / "raw.ubx"
        if not raw.is_file():
            raise FileNotFoundError(f"{raw}: non è una cartella di sessione")
        self.manifest = _json(self.dir / "manifest.json") or _json(self.dir / "session.json")
        self.events = _lines(self.dir / "events.jsonl")
        self.rtcm = _lines(self.dir / "rtcm.jsonl")
        self.sats, self.sigs, self.rtcm_used = [], [], []
        self.firmware = None
        self.truncated = False
        self._read(raw)

    def _read(self, path: Path):
        from pyubx2 import UBX_PROTOCOL, UBXReader
        rows, base, utc0 = {}, np.nan, None
        size, parsed = path.stat().st_size, 0
        with open(path, "rb") as f:
            rdr = UBXReader(f, protfilter=UBX_PROTOCOL, quitonerror=0)
            while True:
                try:
                    data, m = rdr.read()
                except (EOFError, StopIteration):
                    break
                except Exception:
                    if f.tell() >= size:
                        break
                    continue
                if data is None:
                    break
                if m is None:
                    continue
                ident, offset = m.identity, f.tell()
                parsed = offset
                if ident == "NAV-PVT":
                    r = rows.setdefault(m.iTOW, {})
                    r.update(offset=offset, fix=m.fixType, carr=m.carrSoln, ok=bool(m.gnssFixOk), nsv=m.numSV,
                             pdop=m.pDOP, age=getattr(m, "lastCorrectionAge", 0), speed=m.gSpeed / 1000, base=base)
                    r.setdefault("lat", m.lat)
                    r.setdefault("lon", m.lon)
                    r.setdefault("h", m.height / 1000)
                    r.setdefault("hacc", m.hAcc / 1000)
                    r.setdefault("vacc", m.vAcc / 1000)
                    if utc0 is None and getattr(m, "validDate", 0) and getattr(m, "validTime", 0):
                        utc0 = (calendar.timegm((m.year, m.month, m.day, m.hour, m.min, m.second)), m.iTOW)
                elif ident == "NAV-HPPOSLLH" and not getattr(m, "invalidLlh", 0):
                    rows.setdefault(m.iTOW, {}).update(lat=m.lat, lon=m.lon, h=m.height / 1000,
                                                       hacc=m.hAcc / 1000, vacc=m.vAcc / 1000)
                elif ident == "NAV-RELPOSNED":
                    base = m.relPosLength / 100 if m.relPosValid else np.nan
                elif ident == "NAV-SAT":
                    self.sats.append((offset, [(getattr(m, f"gnssId_{k:02d}"), getattr(m, f"svId_{k:02d}"),
                                                getattr(m, f"elev_{k:02d}"), getattr(m, f"azim_{k:02d}"),
                                                getattr(m, f"cno_{k:02d}"), bool(getattr(m, f"svUsed_{k:02d}", 0)))
                                               for k in range(1, m.numSvs + 1)]))
                elif ident == "NAV-SIG":
                    sigs = {}
                    for k in range(1, m.numSigs + 1):
                        cno = getattr(m, f"cno_{k:02d}")
                        if cno > 0:
                            sigs.setdefault((getattr(m, f"gnssId_{k:02d}"), getattr(m, f"svId_{k:02d}")),
                                            {})[getattr(m, f"sigId_{k:02d}")] = cno
                    total, both, _ = dual_band(sigs)
                    self.sigs.append((offset, total, both))
                elif ident == "RXM-RTCM":
                    self.rtcm_used.append((offset, m.msgType, getattr(m, "msgUsed", 0), bool(m.crcFailed)))
                elif ident == "MON-VER" and self.firmware is None:
                    ext = [getattr(m, k) for k in sorted(vars(m)) if k.startswith("extension")]
                    self.firmware = " | ".join(x.decode(errors="replace").rstrip("\x00")
                                               for x in [m.swVersion, *ext] if isinstance(x, bytes))
            self.truncated = parsed < size

        itows = [k for k, r in rows.items() if "offset" in r]
        itows.sort(key=lambda k: rows[k]["offset"])
        col = lambda name, default=np.nan: np.array([rows[k].get(name, default) for k in itows], float)
        self.lat, self.lon, self.h = col("lat"), col("lon"), col("h")
        self.hacc, self.vacc = col("hacc"), col("vacc")
        self.fix, self.carr = col("fix", 0).astype(int), col("carr", 0).astype(int)
        self.ok = col("ok", 0).astype(bool) & (self.fix >= 2)
        self.nsv, self.pdop, self.speed, self.base = col("nsv"), col("pdop"), col("speed"), col("base")
        self.age = col("age", 0).astype(int)
        self.offset = col("offset").astype(np.int64)
        tow = np.array(itows, float) / 1000
        if len(tow):
            tow = tow + 604800 * np.concatenate([[0], np.cumsum(np.diff(tow) < -302400)])
        self.t = tow - tow[0] if len(tow) else tow
        self.t_unix = None
        if utc0 and len(tow):
            self.t_unix = utc0[0] + tow - utc0[1] / 1000
        elif len(tow) and self.events:
            ev = next((e for e in self.events if e.get("itow") is not None), None)
            if ev:
                self.t_unix = ev["t"] + tow - ev["itow"] / 1000
        steps = np.diff(self.t)
        self.dt = float(np.median(steps[steps > 0])) if (steps > 0).any() else 0.2

    def between(self, start: int, end: int) -> np.ndarray:
        return (self.offset > start) & (self.offset <= end)

    def segments(self) -> list[dict]:
        """[{"phase", "index", "start", "end", "events"}] from the markers; a phase cut short ends with the log."""
        if not self.events:
            return [{"phase": "S2", "index": None, "start": 0, "end": 2**62, "marked": False}]
        out, open_ = [], {}
        pairs = {"phase_start": "phase_end", "record_start": "record_end"}
        for ev in self.events:
            kind = ev["event"]
            key = (ev.get("phase"), ev.get("index"))
            if kind in pairs:
                open_[(pairs[kind], *key)] = ev["offset"]
            elif (kind, *key) in open_:
                out.append({"phase": ev["phase"], "index": ev.get("index"), "start": open_.pop((kind, *key)),
                            "end": ev["offset"], "marked": True})
        out += [{"phase": k[1], "index": k[2], "start": v, "end": 2**62, "marked": True} for k, v in open_.items()]
        return sorted(out, key=lambda s: s["start"])
