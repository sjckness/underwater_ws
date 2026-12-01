"""sim/tools/bench_metrics.py (M12 P9): the trial metrics on synthetic signals whose answers are known. numpy only."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim" / "tools"))
import bench_metrics as BM  # noqa: E402

TIMING = BM.Timing(base_s=10.0, ramp_s=2.0, hold_s=40.0, recovery_s=20.0, steady_s=20.0)


def series(fn, rate=50.0):
    t = np.arange(0.0, TIMING.total_s, 1.0 / rate)
    return t, np.array([fn(x) for x in t])


def test_windows_tile_the_trial():
    w = TIMING.windows()
    assert w["base"] == (0.0, 10.0) and w["transient"] == (10.0, 52.0)
    assert w["steady"] == (32.0, 52.0) and w["recovery"] == (54.0, 74.0) and TIMING.total_s == 74.0


def test_rms_max_p95_of_a_known_signal():
    t, _ = series(lambda x: 0.0)
    e = np.where(t < 10.0, 0.0, 0.1)                    # a constant 10 cm from the current on
    s = BM.window_stats(t, e, 32.0, 52.0)
    assert s["rms"] == pytest.approx(0.1) and s["max"] == pytest.approx(0.1) and s["p95"] == pytest.approx(0.1)
    rng = np.random.default_rng(0)
    x = rng.uniform(0.0, 1.0, 200_000)
    s = BM.window_stats(np.arange(x.size, dtype=float), x, 0.0, x.size)
    assert s["rms"] == pytest.approx(np.sqrt(1 / 3), rel=1e-2) and s["p95"] == pytest.approx(0.95, abs=5e-3)


def test_settling_time_of_an_exponential():
    tau = 3.0

    def err(x):
        return 0.0 if x < TIMING.on_s else 0.5 * np.exp(-(x - TIMING.on_s) / tau)
    t, e = series(err, rate=100.0)
    st = BM.settling_time(t, e, TIMING.on_s, TIMING.off_s, 0.05)
    assert st == pytest.approx(tau * np.log(10.0), abs=0.02)            # 0.5 e^(-t/tau) = 0.05
    assert np.isnan(BM.settling_time(t, np.full_like(t, 1.0), TIMING.on_s, TIMING.off_s, 0.05)), "never settles"
    assert BM.settling_time(t, np.zeros_like(t), TIMING.on_s, TIMING.off_s, 0.05) == 0.0


def test_offset_along_and_across_the_current():
    t, _ = series(lambda x: 0.0)
    ref = np.array([25.0, 12.5])
    xy = np.tile(ref, (t.size, 1))
    xy[t >= 20.0] += [0.1, 0.03]                        # 10 cm east, 3 cm north
    along, across = BM.along_across(xy, ref, 0.0)       # the water flows east
    assert along[-1] == pytest.approx(0.1) and across[-1] == pytest.approx(0.03)
    along, across = BM.along_across(xy, ref, 90.0)      # flows north: east is to its right
    assert along[-1] == pytest.approx(0.03) and across[-1] == pytest.approx(-0.1)


def test_trial_metrics_end_to_end():
    t, _ = series(lambda x: 0.0)
    n = t.size
    ref = np.array([25.0, 12.5])
    off = np.where(t < TIMING.on_s, 0.0, np.where(t < TIMING.off_s, 0.2, 0.0))
    xy = np.stack([ref[0] + off, np.full(n, ref[1])], axis=1)
    heading = 90.0 + np.where(t > 30, 2.0, 0.0)
    depth = 2.0 + 0.01 * np.sin(t)
    thrust = np.zeros((n, 8))
    thrust[:, 0] = 10.0
    cmd = np.zeros((n, 8))
    cmd[(t > 40) & (t < 41), 3] = 1.0
    est_t = t[::5]
    est_xy = xy[::5] + np.stack([0.001 * est_t, np.zeros_like(est_t)], axis=1) - 30.0   # an EKF origin elsewhere
    m = BM.trial_metrics(t, xy, heading, depth, thrust, cmd, TIMING, current_dir_enu_deg=0.0,
                         est_t=est_t, est_xy=est_xy, dvl_locked=t < 70.0)
    assert m["err_steady"]["rms"] == pytest.approx(0.2) and m["err_base"]["max"] == 0.0
    assert m["err_recovery"]["max"] == 0.0
    assert m["steady_offset_along_m"] == pytest.approx(0.2) and m["steady_offset_across_m"] == pytest.approx(0.0)
    assert m["heading_max_deg"] == pytest.approx(2.0)
    assert m["depth_max_m"] == pytest.approx(0.01, abs=1e-3)
    assert m["effort_ns"] == pytest.approx(10.0 * (t[-1] - t[0]))
    assert m["power_index"] == pytest.approx(10.0 ** 1.5 * (t[-1] - t[0]))
    assert m["saturation_frac"] == pytest.approx(1.0 / TIMING.total_s, abs=0.002)
    assert m["estimate_drift_end_m"] == pytest.approx(0.001 * est_t[-1], abs=2e-3), "1 mm/s of drift"
    assert m["dvl_lock_frac"] == pytest.approx(70.0 / 74.0, abs=1e-3)


def test_heading_error_wraps():
    assert BM.angle_error_deg([359.0, 1.0], [1.0, 359.0]).tolist() == pytest.approx([-2.0, 2.0])


def test_repeatability():
    assert BM.repeatability([0.10, 0.11, 0.09]) == pytest.approx(0.1)
    assert np.isnan(BM.repeatability([0.1]))
