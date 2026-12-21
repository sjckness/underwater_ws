"""The reference points (deploy/hil/gnss/points.yaml, not in git) and what can be compared with them.

Frames: the caster's corrections set the frame of an RTK position (SPIN3: ETRF2000). A position without
corrections is in WGS84 at today's epoch, taken as ITRF2014 (they agree to a few centimetres, far below what an
autonomous fix can show); it is brought to ETRF2000 with the 14 parameters of EUREF Technical Note 1 (Z. Altamimi,
version of June 28, 2018), Table 3, https://etrs89.ign.fr/pub/EUREF-TN-1.pdf. No other transformation is made:
a point given in another frame is not compared.
"""
from __future__ import annotations

import datetime as dt
from pathlib import Path

import numpy as np
import yaml

from ..geo import A, E2

KINDS = ("certificato", "rilevato", "approssimato")
SOURCE_ETRF = "EUREF Technical Note 1 (Altamimi, 28/06/2018), tabella 3, ITRF2014 -> ETRF2000"
_T = np.array([54.7, 52.2, -74.1]) * 1e-3          # m, at 2010.0
_T_RATE = np.array([0.1, 0.1, -1.9]) * 1e-3        # m/yr
_D, _D_RATE = 2.12e-9, 0.11e-9
_MAS = np.pi / 180 / 3600 / 1000
_R = np.array([1.701, 10.290, -16.632]) * _MAS
_R_RATE = np.array([0.081, 0.490, -0.792]) * _MAS


def decimal_year(t: float) -> float:
    d = dt.datetime.fromtimestamp(t, dt.timezone.utc)
    start = dt.datetime(d.year, 1, 1, tzinfo=dt.timezone.utc)
    return d.year + (d - start).total_seconds() / (dt.datetime(d.year + 1, 1, 1, tzinfo=dt.timezone.utc)
                                                   - start).total_seconds()


def itrf2014_to_etrf2000(xyz, epoch: float) -> np.ndarray:
    """ECEF [m] (..., 3) at ``epoch`` (decimal year)."""
    xyz = np.asarray(xyz, float)
    k = epoch - 2010.0
    t, d, (r1, r2, r3) = _T + _T_RATE * k, _D + _D_RATE * k, _R + _R_RATE * k
    rot = np.array([[0, -r3, r2], [r3, 0, -r1], [-r2, r1, 0]])
    return xyz + t + d * xyz + xyz @ rot.T


def llh_to_ecef_np(lat, lon, h) -> np.ndarray:
    la, lo = np.radians(lat), np.radians(lon)
    n = A / np.sqrt(1 - E2 * np.sin(la) ** 2)
    return np.stack([(n + h) * np.cos(la) * np.cos(lo), (n + h) * np.cos(la) * np.sin(lo),
                     (n * (1 - E2) + h) * np.sin(la)], axis=-1)


def ecef_to_llh_np(xyz):
    x, y, z = np.moveaxis(np.asarray(xyz, float), -1, 0)
    p = np.hypot(x, y)
    la = np.arctan2(z, p * (1 - E2))
    for _ in range(6):
        n = A / np.sqrt(1 - E2 * np.sin(la) ** 2)
        h = p / np.cos(la) - n
        la = np.arctan2(z, p * (1 - E2 * n / (n + h)))
    return np.degrees(la), np.degrees(np.arctan2(y, x)), h


def load_points(path: str | Path) -> dict:
    """{"points": {name: record}, "distances": [...]}; an absent file is an empty one."""
    path = Path(path)
    data = (yaml.safe_load(path.read_text(encoding="utf-8")) or {}) if path.is_file() else {}
    return {"points": {k: v for k, v in data.items() if k != "distances"}, "distances": data.get("distances") or []}


def evaluate(record: dict | None, corrections_frame: str) -> dict:
    """What this point allows: ``horizontal`` / ``vertical`` say whether accuracy can be computed, ``reasons`` why
    not."""
    out = {"horizontal": False, "vertical": False, "reasons": [], "record": record}
    say = out["reasons"].append
    if not record:
        say("il punto non è in points.yaml")
        return out
    if record.get("lat") is None or record.get("lon") is None:
        say("il punto non ha coordinate")
        return out
    kind = record.get("tipo")
    if kind not in KINDS:
        say(f"tipo del punto mancante o sconosciuto ({kind!r}): serve uno di {', '.join(KINDS)}")
        return out
    if kind == "approssimato":
        say("coordinate approssimate: solo precisione e ripetibilità")
        return out
    frame = str(record.get("sistema") or "").upper().replace(" ", "")
    if frame != corrections_frame.upper():
        say(f"il punto è in {record.get('sistema')!r}, le correzioni in {corrections_frame}: nessuna trasformazione "
            "dichiarata tra i due, confronto rifiutato")
        return out
    if record.get("sigma_oriz_m") is None:
        say("manca sigma_oriz_m, l'incertezza della coordinata")
        return out
    out["horizontal"] = True
    if record.get("h_ellissoidica") is None:
        say("manca la quota ellissoidica (la quota sul livello del mare richiederebbe un modello di geoide, che qui "
            "non c'è): niente confronto verticale")
    elif record.get("sigma_vert_m") is None:
        say("manca sigma_vert_m: niente confronto verticale")
    else:
        out["vertical"] = True
    return out
