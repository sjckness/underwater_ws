"""Statistiche di precisione su una finestra di posizioni (test statico)."""
import math
import threading
from collections import deque

import numpy as np

from .geo import llh_to_enu_np

# carrSoln u-blox: 0 = nessuna, 1 = float, 2 = fixed
SOL_NAMES = {0: "none", 1: "float", 2: "fixed"}


def sol_label(fix_type, carr_soln, diff_soln=0):
    if carr_soln == 2:
        return "RTK fixed"
    if carr_soln == 1:
        return "RTK float"
    if fix_type in (0, 1) or fix_type is None:
        return "no fix"
    if diff_soln:
        return "DGNSS"
    return {2: "2D", 3: "3D", 4: "GNSS+DR", 5: "time only"}.get(fix_type, str(fix_type))


def precision_stats(e, n, u):
    """Metriche classiche. e/n/u in metri, rispetto al riferimento scelto."""
    r = np.hypot(e, n)
    se, sn, su = (float(np.std(x)) if len(x) > 1 else 0.0 for x in (e, n, u))
    return {
        "count": int(len(e)),
        "mean_e": float(np.mean(e)), "mean_n": float(np.mean(n)), "mean_u": float(np.mean(u)),
        "std_e": se, "std_n": sn, "std_u": su,
        "cep50": float(np.percentile(r, 50)),          # 50% dei punti entro questo raggio
        "r95": float(np.percentile(r, 95)),            # 95% dei punti entro questo raggio
        "drms2": 2 * math.sqrt(se * se + sn * sn),     # 2DRMS (~95-98%)
        "u95": float(np.percentile(np.abs(u - np.mean(u)), 95)),
        "r_max": float(np.max(r)),
    }


class StatsWindow:
    """Tiene le epoche e calcola le statistiche su richiesta (thread-safe)."""

    def __init__(self, maxlen=36000):
        self.lock = threading.Lock()
        self.buf = deque(maxlen=maxlen)     # (t, lat, lon, h, carr, fix, hacc)
        self.ref = None                     # (lat, lon, h) fisso, oppure None = media
        self.filter = "all"                 # all | fix3d | rtk | fixed

    def add(self, ep):
        if ep.get("lat") is None or not ep.get("fix_ok", True):
            return
        with self.lock:
            self.buf.append((ep["t"], ep["lat"], ep["lon"], ep["h"],
                             ep.get("carr", 0) or 0, ep.get("fix", 0) or 0,
                             ep.get("hacc")))

    def reset(self):
        with self.lock:
            self.buf.clear()

    def _arrays(self):
        with self.lock:
            if not self.buf:
                return None
            a = np.array([(b[0], b[1], b[2], b[3], b[4], b[5],
                           np.nan if b[6] is None else b[6]) for b in self.buf], dtype=float)
        carr, fix = a[:, 4], a[:, 5]
        mask = {
            "all": np.ones(len(a), bool),
            "fix3d": fix >= 3,
            "rtk": carr >= 1,
            "fixed": carr == 2,
        }.get(self.filter, np.ones(len(a), bool))
        return a[mask]

    def set_ref_to_mean(self):
        a = self._arrays()
        if a is None or len(a) == 0:
            return None
        self.ref = (float(a[:, 1].mean()), float(a[:, 2].mean()), float(a[:, 3].mean()))
        return self.ref

    def compute(self, max_points=1500):
        a = self._arrays()
        if a is None or len(a) < 2:
            return {"count": 0 if a is None else len(a), "filter": self.filter}
        lat0, lon0, h0 = self.ref or (a[:, 1].mean(), a[:, 2].mean(), a[:, 3].mean())
        e, n, u = llh_to_enu_np(a[:, 1], a[:, 2], a[:, 3], lat0, lon0, h0)
        st = precision_stats(e, n, u)
        st.update({
            "filter": self.filter,
            "ref_fixed": self.ref is not None,
            "ref": [float(lat0), float(lon0), float(h0)],
            "duration_s": float(a[-1, 0] - a[0, 0]),
            "hacc_mean": float(np.nanmean(a[:, 6])) / 1000 if np.any(~np.isnan(a[:, 6])) else None,
            "fixed_pct": float(np.mean(a[:, 4] == 2) * 100),
        })
        step = max(1, len(e) // max_points)
        st["scatter"] = [[round(float(x), 4), round(float(y), 4), int(c)]
                         for x, y, c in zip(e[::step], n[::step], a[::step, 4])]
        return st
