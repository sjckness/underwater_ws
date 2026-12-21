"""Post-analysis of one session. All positions are East/North/Up from the high-precision solution; precision,
repeatability and accuracy are three separate results. No sample is ever thrown away: what is not used in a
number (no fix, another solution type) is counted in ``used``."""
from __future__ import annotations

import math

import numpy as np

from ..geo import llh_to_ecef, llh_to_enu_np
from . import reference as ref_mod
from .logfile import Log
from .stat import (averaging_curve, block_bootstrap, clopper_pearson, correlation_time, drift_and_period,
                   effective_n, mean_ci, t95)

STATES = {"fixed": 2, "float": 1, "autonomo": 0}
AGE_S = ["n/d", "0-1", "1-2", "2-5", "5-10", "10-15", "15-20", "20-30", "30-45", "45-60", "60-90", "90-120", ">120"]


def _f(x):
    return None if x is None or not np.isfinite(x) else float(x)


def dispersion(e, n, u, dt: float, boot: int = 500) -> dict:
    """Precision: the spread around the own mean. Percentiles are empirical (no Gaussian assumed)."""
    ec, nc, uc = e - e.mean(), n - n.mean(), u - u.mean()
    r = np.hypot(ec, nc)
    tau = max(correlation_time(x, dt) for x in (e, n, u))
    cov = np.cov(np.stack([ec, nc]))
    val, vec = np.linalg.eigh(cov)
    major = vec[:, 1]
    std = lambda x: float(x.std(ddof=1))
    out = {
        "n": int(len(e)), "duration_s": float(len(e) * dt), "tau_s": float(tau), "n_eff": float(len(e) * dt / tau),
        "std_e": std(e), "std_n": std(n), "std_u": std(u),
        "drms": math.hypot(std(e), std(n)), "drms2": 2 * math.hypot(std(e), std(n)),
        "cep50": float(np.percentile(r, 50)), "r95": float(np.percentile(r, 95)), "max_h": float(r.max()),
        "v50": float(np.percentile(np.abs(uc), 50)), "v95": float(np.percentile(np.abs(uc), 95)),
        "max_v": float(np.abs(uc).max()),
        "ellipse": {"major_m": float(math.sqrt(max(val[1], 0))), "minor_m": float(math.sqrt(max(val[0], 0))),
                    "azimuth_deg": float(math.degrees(math.atan2(major[0], major[1])) % 180)},
    }
    if len(e) >= 30:
        def stat(c):
            c = c - c.mean(axis=0)
            radius = np.hypot(c[:, 0], c[:, 1])
            return [np.percentile(radius, 50), np.percentile(radius, 95), np.percentile(np.abs(c[:, 2]), 50)]
        lo, hi = block_bootstrap(np.stack([e, n, u], 1), stat, int(math.ceil(2 * tau / dt)), boot)
        out["ci95"] = {k: [float(lo[i]), float(hi[i])] for i, k in enumerate(("cep50", "r95", "v50"))}
        out["ci_reliable"] = out["n_eff"] >= 20
    return out


class Analysis:
    def __init__(self, folder, check: dict, points: dict | None = None):
        self.log = log = Log(folder)
        self.check, self.c = check, check["analysis"]
        m = log.manifest
        self.point = m.get("point")
        record = ((points or {}).get("points") or {}).get(self.point) or m.get("reference")
        self.ref = ref_mod.evaluate(record, check["corrections_frame"])
        self.height = m.get("antenna_height_m")
        if self.ref["horizontal"] and self.height is None:
            self.ref["vertical"] = False
            self.ref["reasons"].append("manca l'altezza dell'antenna: niente confronto verticale")
        self.segs = log.segments()
        for s in self.segs:
            s["mask"] = log.between(s["start"], s["end"]) & log.ok
        self.marked = bool(log.events)
        self.e = self.n = self.u = np.zeros(len(log.t))
        self.origin = None
        ok = log.ok
        if not ok.any():
            return
        main = self.phase_mask("S2") & (log.carr == 2)
        pick = main if main.any() else (ok & (log.carr == 2)) if (ok & (log.carr == 2)).any() else ok
        self.origin = (float(np.median(log.lat[pick])), float(np.median(log.lon[pick])), float(np.median(log.h[pick])))
        self.e, self.n, self.u = llh_to_enu_np(log.lat, log.lon, log.h, *self.origin)

    def phase_mask(self, phase: str) -> np.ndarray:
        out = np.zeros(len(self.log.t), bool)
        for s in self.segs:
            if s["phase"] == phase:
                out |= s["mask"]
        return out

    def static_mask(self) -> np.ndarray:
        """The long static recording: S2, or everything when S2 is not there."""
        m = self.phase_mask("S2")
        return m if m.any() else self.log.ok.copy()

    # 1, 2 ---------------------------------------------------------------------------------------------------------
    def precision(self) -> dict:
        log, out = self.log, {}
        for phase in ("S1", "S2"):
            pm = self.phase_mask(phase)
            for name, code in STATES.items():
                m = pm & (log.carr == code)
                if m.sum() >= 10:
                    out.setdefault(phase, {})[name] = dispersion(self.e[m], self.n[m], self.u[m], log.dt,
                                                                self.c["bootstrap"])
        return out

    def time_behaviour(self) -> dict:
        m = self.static_mask() & (self.log.carr == 2)
        if m.sum() < 64:
            m = self.static_mask()
        if m.sum() < 64:
            return {}
        t = self.log.t[m]
        return {axis: {"curve": averaging_curve(x[m], self.log.dt), **drift_and_period(x[m], t)}
                for axis, x in (("E", self.e), ("N", self.n), ("U", self.u))}

    # 3 ------------------------------------------------------------------------------------------------------------
    def repeatability(self) -> dict | None:
        log = self.log
        restarts = [ev for ev in log.events if ev["event"] == "restart_start"]
        if not restarts:
            return None
        rows = []
        for ev in restarts:
            i = ev["index"]
            done = next((x for x in log.events if x["event"] in ("restart_fixed", "restart_no_fix")
                         and x.get("index") == i), None)
            row = {"index": i, "fixed": bool(done and done["event"] == "restart_fixed"),
                   "to_fixed_s": done["waited_s"] if done and done["event"] == "restart_fixed" else None,
                   "to_float_s": None, "n": 0}
            if done:
                span = log.between(ev["offset"], done["offset"]) & log.ok & (log.carr >= 1)
                if span.any():
                    start = log.t[log.offset > ev["offset"]]
                    row["to_float_s"] = float(log.t[span][0] - start[0])
            seg = next((s for s in self.segs if s["phase"] == "S3" and s["index"] == i), None)
            m = seg["mask"] & (log.carr == 2) if seg else None
            if m is not None and m.sum() >= 3:
                row.update(n=int(m.sum()), e=float(self.e[m].mean()), north=float(self.n[m].mean()),
                           u=float(self.u[m].mean()), std_h=float(math.hypot(self.e[m].std(), self.n[m].std())),
                           std_u=float(self.u[m].std()), hacc_m=float(np.median(log.hacc[m])),
                           vacc_m=float(np.median(log.vacc[m])), sats=float(np.median(log.nsv[m])))
            rows.append(row)
        got = [r for r in rows if r["n"]]
        out = {"restarts": rows, "attempted": len(rows), "fixed": sum(r["fixed"] for r in rows)}
        if len(got) < 2:
            return out
        fc = self.c["false_fix"]
        record_s = float(np.median([r["n"] for r in got]) * log.dt)
        main = self.static_mask() & (log.carr == 2)
        sig_h = sig_v = None
        if main.sum() * log.dt >= 4 * record_s:                 # what a mean over record_s scatters, from S2
            m_block = max(1, int(record_s / log.dt))
            means = lambda x: x[main][: main.sum() // m_block * m_block].reshape(-1, m_block).mean(1)
            sig_h = float(math.hypot(means(self.e).std(ddof=1), means(self.n).std(ddof=1)))
            sig_v = float(means(self.u).std(ddof=1))
        if sig_h is None:
            sig_h = float(np.median([r["hacc_m"] for r in got]))
            sig_v = float(np.median([r["vacc_m"] for r in got]))
        thr_h = fc["k"] * math.hypot(sig_h, fc["floor_h_m"])
        thr_v = fc["k"] * math.hypot(sig_v, fc["floor_v_m"])
        pool = {k: [r[k] for r in got] for k in ("e", "north", "u")}
        if main.sum() >= 10:                                    # S2 counts as one more initialisation
            for k, x in (("e", self.e), ("north", self.n), ("u", self.u)):
                pool[k].append(float(x[main].mean()))
        center = {k: float(np.median(v)) for k, v in pool.items()}
        for r in got:
            r["dist_h"] = math.hypot(r["e"] - center["e"], r["north"] - center["north"])
            r["dist_v"] = abs(r["u"] - center["u"])
            r["suspect"] = bool(r["dist_h"] > thr_h or r["dist_v"] > thr_v)
        suspects = sum(r["suspect"] for r in got)
        between = {k: float(np.std([r[k] for r in got], ddof=1)) for k in ("e", "north", "u")}
        out.update({
            "between_std_h": math.hypot(between["e"], between["north"]), "between_std_u": between["u"],
            "within_std_h": float(math.sqrt(np.mean([r["std_h"] ** 2 for r in got]))),
            "within_std_u": float(math.sqrt(np.mean([r["std_u"] ** 2 for r in got]))),
            "max_dist_h": max(r["dist_h"] for r in got), "max_dist_v": max(r["dist_v"] for r in got),
            "threshold_h_m": thr_h, "threshold_v_m": thr_v, "suspects": suspects, "judged": len(got),
            "false_fix_rate": suspects / len(got), "false_fix_ci95": list(clopper_pearson(suspects, len(got))),
        })
        return out

    # 4 ------------------------------------------------------------------------------------------------------------
    def mark_enu(self):
        """The antenna over the reference mark, in the session's local frame."""
        r = self.ref["record"]
        h = r["h_ellissoidica"] + self.height if self.ref["vertical"] else self.origin[2]
        e, n, u = llh_to_enu_np(np.array([float(r["lat"])]), np.array([float(r["lon"])]), np.array([h]), *self.origin)
        return float(e[0]), float(n[0]), float(u[0])

    def _accuracy_of(self, e, n, u) -> dict:
        r, setup = self.ref["record"], self.c["setup"]
        me, mn, mu = self.mark_enu()
        dt = self.log.dt
        (de, ce), (dn, cn), (du, cu) = (mean_ci(e - me, dt), mean_ci(n - mn, dt), mean_ci(u - mu, dt))
        horiz = math.hypot(de, dn)
        sig_meas_h = math.hypot(ce, cn) / 1.96
        pco = setup.get("antenna_pco_sigma_m") or 0.0
        sig_h = math.sqrt(float(r["sigma_oriz_m"]) ** 2 + setup["centering_sigma_m"] ** 2 + pco**2 + sig_meas_h**2)
        out = {"d_e": de, "d_n": dn, "ci95_e": ce, "ci95_n": cn, "horizontal_m": horiz,
               "u95_h_m": 1.96 * sig_h, "compatible_h": bool(horiz <= 1.96 * sig_h),
               "warning": horiz > self.c["wrong_reference_m"]}
        if self.ref["vertical"]:
            sig_v = math.sqrt(float(r["sigma_vert_m"]) ** 2 + setup["height_sigma_m"] ** 2 + pco**2 + (cu / 1.96) ** 2)
            out.update(d_u=du, ci95_u=cu, u95_v_m=1.96 * sig_v, compatible_v=bool(abs(du) <= 1.96 * sig_v))
        out["sentence"] = (f"scarto orizzontale di {horiz * 100:.1f} ± {1.96 * sig_h * 100:.1f} cm; con questo "
                           f"riferimento non si può verificare niente sotto {1.96 * float(r['sigma_oriz_m']) * 100:.1f} cm")
        return out

    def accuracy(self) -> dict:
        out = {"reasons": list(self.ref["reasons"])}
        r = self.ref["record"]
        if not self.ref["horizontal"] or self.origin is None:
            return out
        out["reference"] = {k: r.get(k) for k in ("tipo", "sistema", "epoca", "sigma_oriz_m", "sigma_vert_m", "fonte")}
        out["antenna_height_m"] = self.height
        if self.c["setup"].get("antenna_pco_sigma_m") is None:
            out["reasons"].append("centro di fase dell'antenna ignoto: non compreso nell'incertezza")
        m = self.static_mask() & (self.log.carr == 2)
        if m.sum() >= 10:
            out["fixed"] = self._accuracy_of(self.e[m], self.n[m], self.u[m])
        s1 = self.phase_mask("S1") & (self.log.carr == 0)
        if s1.sum() >= 10 and self.log.t_unix is not None and self.check["corrections_frame"] == "ETRF2000":
            epoch = ref_mod.decimal_year(float(np.median(self.log.t_unix[s1])))
            lat, lon, h = self.log.lat[s1], self.log.lon[s1], self.log.h[s1]
            moved = ref_mod.itrf2014_to_etrf2000(ref_mod.llh_to_ecef_np(lat, lon, h), epoch)
            e, n, u = llh_to_enu_np(*ref_mod.ecef_to_llh_np(moved), *self.origin)
            e0, n0, _ = llh_to_enu_np(lat, lon, h, *self.origin)
            out["autonomous"] = self._accuracy_of(e, n, u)
            out["autonomous"]["transformation"] = (f"{ref_mod.SOURCE_ETRF}, epoca {epoch:.2f}: spostamento di "
                                                   f"{math.hypot((e - e0).mean(), (n - n0).mean()):.2f} m in pianta")
        return out

    # 5 ------------------------------------------------------------------------------------------------------------
    def honesty(self) -> dict:
        """Is the declared hAcc / vAcc true? It is what ArduRover's EKF takes."""
        log = self.log
        against_ref = self.ref["horizontal"] and self.origin is not None and \
            self.ref["record"].get("tipo") in ("certificato", "rilevato")
        out = {"against": "riferimento" if against_ref else
               "media della stessa sessione (stima ottimistica: lo scarto comune non si vede)"}
        static = self.static_mask() | self.phase_mask("S3")
        for name, code in STATES.items():
            m = (static if code else static | self.phase_mask("S1")) & (log.carr == code)
            if m.sum() < 10:
                continue
            if against_ref and code == 2:
                e0, n0, u0 = self.mark_enu()
                vertical = self.ref["vertical"]
            else:
                e0, n0, u0 = self.e[m].mean(), self.n[m].mean(), self.u[m].mean()
                vertical = True
            row = {}
            for key, err, decl in (("h", np.hypot(self.e[m] - e0, self.n[m] - n0), log.hacc[m]),
                                   ("v", np.abs(self.u[m] - u0), log.vacc[m])):
                if key == "v" and not vertical:
                    continue
                good = decl > 0
                ratio = err[good] / decl[good]
                if len(ratio):
                    row[key] = {"declared_median_m": float(np.median(decl[good])),
                                "inside_pct": float(np.mean(ratio <= 1) * 100),
                                **{f"scale{p}": float(np.percentile(ratio, p)) for p in (50, 68, 95)}}
            out[name] = row
        return out

    # 6 ------------------------------------------------------------------------------------------------------------
    def corrections(self) -> dict:
        log = self.log
        n = len(log.t)
        if not n:
            return {}
        state = np.where(~log.ok, "nessun fix", np.where(log.carr == 2, "fixed", np.where(log.carr == 1, "float",
                                                                                         "autonomo")))
        out = {"state_pct": {s: float(np.mean(state == s) * 100) for s in ("fixed", "float", "autonomo", "nessun fix")}}
        # losses of the fixed, only inside the recordings (a restart or NTRIP switched off on purpose is not one)
        losses = []
        for seg in (s for s in self.segs if s["phase"] in ("S2",)):
            idx = np.flatnonzero(log.between(seg["start"], seg["end"]))
            start = None
            for a, b in zip(idx[:-1], idx[1:]):
                if start is None and state[a] == "fixed" and state[b] != "fixed":
                    start = log.t[b]
                elif start is not None and state[b] == "fixed":
                    losses.append(float(log.t[b] - start))
                    start = None
            if start is not None:
                losses.append(float(log.t[idx[-1]] - start))
        out["fixed_losses"] = {"count": len(losses), "total_s": float(sum(losses)), "longest_s": max(losses, default=0.0)}
        rows = (self.repeatability() or {}).get("restarts", [])
        for key in ("to_float_s", "to_fixed_s"):
            w = [r[key] for r in rows if r[key] is not None]
            if w:
                out[key] = {"median": float(np.median(w)), "worst": float(max(w))}
        codes, counts = np.unique(log.age, return_counts=True)
        out["correction_age_pct"] = {AGE_S[min(int(c), 12)]: float(k / n * 100) for c, k in zip(codes, counts)}
        if log.rtcm:
            t = np.array([r["t"] for r in log.rtcm])
            off = [(a["t"], b["t"]) for a, b in zip([e for e in log.events if e["event"] == "ntrip_off"],
                                                    [e for e in log.events if e["event"] == "ntrip_on"])]
            gaps = [float(b - a) for a, b in zip(t[:-1], t[1:])
                    if b - a > 5 and not any(a <= t_on and b >= t_off for t_off, t_on in off)]
            out["rtcm"] = {"bytes": int(sum(r["len"] for r in log.rtcm)), "gaps_over_5s": len(gaps),
                           "longest_gap_s": max(gaps, default=0.0),
                           "types": sorted({ty for r in log.rtcm for ty in r.get("types", [])})}
        if log.rtcm_used:
            used = [u for u in log.rtcm_used if u[2] == 2 and not u[3]]
            out["rtcm_used_pct"] = 100 * len(used) / len(log.rtcm_used)
        base = log.base[np.isfinite(log.base)]
        out["base_m"] = float(np.median(base)) if len(base) else None
        if log.sigs:
            out["dual_band_satellites"] = float(np.median([s[2] for s in log.sigs]))
        out["error_against"] = self._error_against()
        return out

    def _error_against(self) -> dict:
        """Median horizontal error of the fixed epochs, binned by what could explain it."""
        log = self.log
        m = (self.static_mask() | self.phase_mask("S3")) & (log.carr == 2)
        if m.sum() < 50:
            return {}
        err = np.hypot(self.e[m] - self.e[m].mean(), self.n[m] - self.n[m].mean())
        cno = np.full(len(log.t), np.nan)
        if log.sats:
            offs = np.array([o for o, _ in log.sats])
            med = np.array([np.median([s[4] for s in sats if s[5]] or [np.nan]) for _, sats in log.sats])
            cno = med[np.clip(np.searchsorted(offs, log.offset), 0, len(med) - 1)]
        out = {}
        for name, x in (("satelliti", log.nsv[m]), ("pdop", log.pdop[m]), ("cno_dbhz", cno[m]),
                        ("eta_correzioni", log.age[m].astype(float))):
            good = np.isfinite(x)
            if not good.any():
                continue
            edges = np.unique(np.quantile(x[good], [0, .25, .5, .75, 1]))
            bins = []
            for k in range(max(1, len(edges) - 1)):
                lo, hi = edges[k], edges[min(k + 1, len(edges) - 1)]
                sel = good & (x >= lo) & ((x < hi) if k < len(edges) - 2 else (x <= hi))
                if sel.any():
                    bins.append({"da": float(lo), "a": float(hi), "n": int(sel.sum()),
                                 "errore_mediano_m": float(np.median(err[sel]))})
            out[name] = bins
        return out

    def outage(self) -> dict | None:
        """S4: how long the fixed lasts without corrections and how long it takes to come back."""
        log = self.log
        off = next((e for e in log.events if e["event"] == "ntrip_off"), None)
        on = next((e for e in log.events if e["event"] == "ntrip_on"), None)
        seg = next((s for s in self.segs if s["phase"] == "S4"), None)
        if not (off and on and seg):
            return None
        during = log.between(off["offset"], on["offset"])
        after = log.between(on["offset"], seg["end"])
        before = seg["mask"] & (log.offset <= off["offset"]) & (log.carr == 2)
        if not during.any() or not before.any():
            return {"note": "nessun fixed prima dello spegnimento: prova non valutabile"}
        t_off = log.t[during][0]
        lost = during & (~log.ok | (log.carr != 2))
        e0, n0 = self.e[before].mean(), self.n[before].mean()
        err = np.hypot(self.e[during & log.ok] - e0, self.n[during & log.ok] - n0)
        back = after & log.ok & (log.carr == 2)
        never_lost = not lost.any()
        regain = 0.0 if never_lost else (float(log.t[back][0] - log.t[after][0]) if back.any() else None)
        return {"off_s": float(log.t[during][-1] - t_off),
                "fixed_held_s": float(log.t[lost][0] - t_off) if lost.any() else None,
                "max_error_h_m": float(err.max()) if len(err) else None, "fixed_again_s": regain}

    # 7 ------------------------------------------------------------------------------------------------------------
    def spec(self, precision: dict, base_m) -> dict | None:
        fixed = (precision.get("S2") or {}).get("fixed")
        if not fixed or base_m is None:
            return None
        s = self.c["spec"]
        extra = s["ppm"] * 1e-6 * base_m
        h, v = s["horizontal_cep_m"] + extra, s["vertical_r50_m"] + extra
        return {"base_km": base_m / 1000, "limit_cep50_m": h, "cep50_m": fixed["cep50"], "within_h": fixed["cep50"] <= h,
                "limit_v50_m": v, "v50_m": fixed["v50"], "within_v": fixed["v50"] <= v, "conditions": s["conditions"]}

    # verdicts -----------------------------------------------------------------------------------------------------
    def verdicts(self, precision, repeat, accuracy) -> list[dict]:
        t = self.check["verdict"]
        cm = lambda x: f"{x * 100:.1f} cm"
        out = []
        fixed = (precision.get("S2") or {}).get("fixed")
        if fixed:
            ci = fixed.get("ci95", {}).get("r95")
            enough = fixed.get("ci_reliable", False)
            status = "ATTENZIONE" if fixed["r95"] > t["precision_r95_h_m"] else "OK" if enough else "NON VALUTABILE"
            out.append({"what": "Precisione", "status": status,
                        "text": f"R95 orizzontale in fixed {cm(fixed['r95'])}"
                                + (f" (95 %: {cm(ci[0])} - {cm(ci[1])})" if ci else "")
                                + f", soglia {cm(t['precision_r95_h_m'])}"
                                + ("" if enough else f"; troppo pochi campioni indipendenti ({fixed['n_eff']:.0f})")})
        else:
            out.append({"what": "Precisione", "status": "NON VALUTABILE", "text": "nessun dato in RTK fixed in S2"})
        if repeat and "max_dist_h" in repeat:
            lo, hi = repeat["false_fix_ci95"]
            good = repeat["suspects"] == 0 and repeat["max_dist_h"] <= t["repeat_max_h_m"] \
                and repeat["fixed"] == repeat["attempted"]
            few = repeat["judged"] < t["min_restarts"]
            status = "ATTENZIONE" if not good else "NON VALUTABILE" if few else "OK"
            out.append({"what": "Ripetibilità", "status": status,
                        "text": ("troppo poche riinizializzazioni per un giudizio; " if few else "") + f"riavvio più lontano {cm(repeat['max_dist_h'])}; fixed falsi sospetti "
                                f"{repeat['suspects']} su {repeat['judged']} (tasso al 95 %: {lo * 100:.0f} - "
                                f"{hi * 100:.0f} %); fixed ottenuto {repeat['fixed']} volte su {repeat['attempted']}"})
        else:
            out.append({"what": "Ripetibilità", "status": "NON VALUTABILE",
                        "text": "servono almeno due riinizializzazioni con fixed (S3)"})
        acc = accuracy.get("fixed")
        if acc:
            good = acc["horizontal_m"] <= t["accuracy_h_m"] and not acc["warning"]
            text = acc["sentence"] + ("; compatibile con zero" if acc["compatible_h"] else "; NON compatibile con zero")
            if acc["warning"]:
                text += ". Oltre 1 m in fixed: probabile punto sbagliato, coordinate scambiate o sistema diverso"
            out.append({"what": "Accuratezza", "status": "OK" if good else "ATTENZIONE", "text": text})
        else:
            why = "; ".join(accuracy["reasons"]) or "nessun dato in RTK fixed"
            out.append({"what": "Accuratezza", "status": "NON VALUTABILE", "text": f"accuratezza non valutabile: {why}"})
        return out

    def metrics(self) -> dict:
        log, m = self.log, self.log.manifest
        used = {"epochs": int(len(log.t)), "without_fix": int((~log.ok).sum()) if len(log.t) else 0,
                "raw_truncated": log.truncated}
        head = {"session": log.dir.name, "point": self.point, "created": m.get("created"), "outcome": m.get("outcome"),
                "sim": bool(m.get("sim")), "quick": bool(m.get("quick")), "mount": m.get("mount"),
                "firmware": log.firmware, "antenna_height_m": self.height,
                "antenna_azimuth_deg": m.get("antenna_azimuth_deg"), "note": m.get("note"), "used": used}
        if self.origin is None:
            none = [{"what": w, "status": "NON VALUTABILE", "text": "nessun fix in tutta la sessione"}
                    for w in ("Precisione", "Ripetibilità", "Accuratezza")]
            return {**head, "verdicts": none, "corrections": self.corrections()}
        precision, repeat, accuracy = self.precision(), self.repeatability(), self.accuracy()
        corrections = self.corrections()
        static = self.static_mask() & (log.carr == 2)
        mean = None
        if static.sum() >= 10:
            mean = {"lat": float(log.lat[static].mean()), "lon": float(log.lon[static].mean()),
                    "h": float(log.h[static].mean()),
                    "std_of_mean_m": float(math.hypot(mean_ci(self.e[static], log.dt)[1],
                                                      mean_ci(self.n[static], log.dt)[1]) / 1.96)}
        gain = None
        s1, s2 = (precision.get("S1") or {}).get("autonomo"), (precision.get("S2") or {}).get("fixed")
        if s1 and s2 and s2["cep50"] > 0:
            gain = {"cep50_autonomo_m": s1["cep50"], "cep50_fixed_m": s2["cep50"], "factor": s1["cep50"] / s2["cep50"]}
        return {**head, "verdicts": self.verdicts(precision, repeat, accuracy), "precision": precision,
                "time": self.time_behaviour(), "repeatability": repeat, "accuracy": accuracy, "hacc": self.honesty(),
                "corrections": corrections, "outage": self.outage(),
                "spec": self.spec(precision, corrections.get("base_m")), "rtk_gain": gain, "mean_fixed": mean}
