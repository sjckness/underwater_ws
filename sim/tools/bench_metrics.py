"""M12 P9: the station-keeping metrics of one bench trial, from its time series. numpy only, no I/O.

A trial is: hold engaged at ``t = 0`` (the reference point is the true position then), ``base_s`` of still water, the
current ramped in over ``ramp_s``, held for ``hold_s``, switched off (ramped out over ``ramp_s``) and ``recovery_s``
of still water. The windows:

- ``base``:     [0, base_s)
- ``transient``: [base_s, base_s + ramp_s + hold_s), the whole current-on phase
- ``steady``:   the last ``steady_s`` of the current-on phase
- ``recovery``: [base_s + ramp_s + hold_s + ramp_s, end)

Positions are tank ENU [m] (x, y), headings ENU [deg], depths [m] positive down; ``thrust_n`` the eight delivered
thrusts [N], ``cmd`` the eight normalised commands in [-1, 1]. The estimate (ArduSub's EKF, LOCAL_POSITION_NED turned
to tank ENU) is compared after removing its offset at ``t = 0``: the EKF origin is not the tank's.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Timing:
    base_s: float = 15.0
    ramp_s: float = 3.0
    hold_s: float = 60.0
    recovery_s: float = 20.0
    steady_s: float = 30.0

    @property
    def on_s(self) -> float:
        return self.base_s

    @property
    def off_s(self) -> float:
        return self.base_s + self.ramp_s + self.hold_s

    @property
    def total_s(self) -> float:
        return self.off_s + self.ramp_s + self.recovery_s

    def windows(self) -> dict:
        return {"base": (0.0, self.base_s), "transient": (self.on_s, self.off_s),
                "steady": (self.off_s - self.steady_s, self.off_s),
                "recovery": (self.off_s + self.ramp_s, self.total_s)}


def horizontal_error(xy: np.ndarray, ref) -> np.ndarray:
    xy = np.asarray(xy, float)
    return np.hypot(xy[:, 0] - ref[0], xy[:, 1] - ref[1])


def window_stats(t: np.ndarray, e: np.ndarray, lo: float, hi: float) -> dict:
    m = (t >= lo) & (t < hi)
    if not m.any():
        return {"n": 0, "rms": float("nan"), "max": float("nan"), "p95": float("nan"), "mean": float("nan")}
    x = e[m]
    return {"n": int(m.sum()), "rms": float(np.sqrt(np.mean(x * x))), "max": float(x.max()),
            "p95": float(np.percentile(x, 95)), "mean": float(x.mean())}


def along_across(xy: np.ndarray, ref, current_dir_enu_deg: float) -> tuple[np.ndarray, np.ndarray]:
    """The offset from ``ref`` along the current (positive downstream) and across it (positive to its left)."""
    a = np.radians(current_dir_enu_deg)
    d = np.asarray(xy, float) - np.asarray(ref, float)[None, :2]
    return d[:, 0] * np.cos(a) + d[:, 1] * np.sin(a), -d[:, 0] * np.sin(a) + d[:, 1] * np.cos(a)


def settling_time(t: np.ndarray, e: np.ndarray, start: float, end: float, band: float) -> float:
    """Seconds after ``start`` from which the error stays within ``band`` until ``end``; NaN if it never settles."""
    m = (t >= start) & (t < end)
    tt, ee = t[m], e[m]
    if tt.size == 0:
        return float("nan")
    out = np.nonzero(ee > band)[0]
    if out.size == 0:
        return 0.0
    last = out[-1]
    if last == tt.size - 1:
        return float("nan")
    return float(tt[last + 1] - start)


def angle_error_deg(a, b) -> np.ndarray:
    return (np.asarray(a, float) - np.asarray(b, float) + 180.0) % 360.0 - 180.0


def integrate(t: np.ndarray, y: np.ndarray) -> float:
    """Trapezoid over time; 0 for fewer than two samples."""
    t, y = np.asarray(t, float), np.asarray(y, float)
    if t.size < 2:
        return 0.0
    return float(np.sum(0.5 * (y[1:] + y[:-1]) * np.diff(t)))


def trial_metrics(t, xy, heading_deg, depth_m, thrust_n, cmd, timing: Timing, current_dir_enu_deg: float = 0.0,
                  est_t=None, est_xy=None, dvl_locked=None, settle_band_m: float | None = None) -> dict:
    """Everything a trial reports. ``t`` [s] from the engagement; the reference point, heading and depth are the
    first sample's. ``est_*``: the estimate's own time base. ``dvl_locked``: booleans on ``t``."""
    t = np.asarray(t, float)
    xy = np.asarray(xy, float)
    ref = xy[0]
    e = horizontal_error(xy, ref)
    out = {f"err_{k}": window_stats(t, e, lo, hi) for k, (lo, hi) in timing.windows().items()}
    along, across = along_across(xy, ref, current_dir_enu_deg)
    w = timing.windows()["steady"]
    m = (t >= w[0]) & (t < w[1])
    out["steady_offset_along_m"] = float(along[m].mean()) if m.any() else float("nan")
    out["steady_offset_across_m"] = float(across[m].mean()) if m.any() else float("nan")
    band = settle_band_m if settle_band_m is not None else max(0.05, 1.5 * out["err_steady"]["p95"])
    out["settle_band_m"] = float(band)
    out["settling_s"] = settling_time(t, e, timing.on_s, timing.off_s, band)
    out["recovery_settling_s"] = settling_time(t, e, timing.off_s, timing.total_s, max(0.05, band))
    he = angle_error_deg(heading_deg, np.asarray(heading_deg, float)[0])
    de = np.asarray(depth_m, float) - float(np.asarray(depth_m, float)[0])
    out["heading_rms_deg"] = float(np.sqrt(np.mean(he * he)))
    out["heading_max_deg"] = float(np.max(np.abs(he)))
    out["depth_rms_m"] = float(np.sqrt(np.mean(de * de)))
    out["depth_max_m"] = float(np.max(np.abs(de)))
    T = np.abs(np.asarray(thrust_n, float))
    out["effort_ns"] = integrate(t, T.sum(axis=1))                       # sum |T| dt [N s]
    out["power_index"] = integrate(t, (T ** 1.5).sum(axis=1))            # sum |T|^1.5 dt: ~ electrical energy
    c = np.abs(np.asarray(cmd, float))
    sat = (c >= 0.99).any(axis=1)
    out["saturation_frac"] = float(sat.mean()) if sat.size else 0.0
    out["saturation_frac_steady"] = float(sat[m].mean()) if m.any() else float("nan")
    if est_t is not None and est_xy is not None and len(est_t) > 1:
        et, exy = np.asarray(est_t, float), np.asarray(est_xy, float)
        ex = np.interp(t, et, exy[:, 0])
        ey = np.interp(t, et, exy[:, 1])
        ok = (t >= et[0]) & (t <= et[-1])
        if ok.any():
            i0 = int(np.argmax(ok))
            dx, dy = (ex - ex[i0]) - (xy[:, 0] - xy[i0, 0]), (ey - ey[i0]) - (xy[:, 1] - xy[i0, 1])
            drift = np.hypot(dx, dy)[ok]
            out["estimate_drift_end_m"] = float(drift[-1])
            out["estimate_drift_max_m"] = float(drift.max())
            out["estimate_drift_rms_m"] = float(np.sqrt(np.mean(drift * drift)))
    if dvl_locked is not None:
        dl = np.asarray(dvl_locked, bool)
        out["dvl_lock_frac"] = float(dl.mean()) if dl.size else float("nan")
    return out


def repeatability(values) -> float:
    """The largest relative deviation from the mean of a set of repeats (0.1 = all within +-10 %)."""
    v = np.asarray([x for x in values if np.isfinite(x)], float)
    if v.size < 2 or v.mean() == 0:
        return float("nan")
    return float(np.max(np.abs(v - v.mean())) / abs(v.mean()))
