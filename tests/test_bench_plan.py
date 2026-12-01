"""sim/tools/bench.py (M12 P9): the grid's expansion, resuming a session, and the report from a fake session. Host
only: no simulator, no MAVLink, no ROS."""
import csv
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "sim" / "tools"))

import bench  # noqa: E402
import bench_report  # noqa: E402


def test_the_full_grid():
    g = bench.load_grid("station_keeping")
    trials = bench.expand(g)
    per_cell = (len(g["speeds_mps"]) - 1) * len(g["directions_deg"]) + 1      # still water once
    assert len(trials) == per_cell * len(g["controllers"]) * len(g["dvls"]) * g["repeats"]
    assert len({t.id for t in trials}) == len(trials), "ids are unique"
    assert [t.dvl for t in trials] == sorted([t.dvl for t in trials], key=g["dvls"].index), "one block per DVL"
    for a, b in zip(trials[::2], trials[1::2]):         # each condition runs every controller back to back
        assert (a.dvl, a.speed_mps, a.direction_deg, a.repeat) == (b.dvl, b.speed_mps, b.direction_deg, b.repeat)
        assert (a.controller, b.controller) == ("poshold", "keeper")


def test_the_smoke_grid_is_short():
    g = bench.load_grid("smoke")
    trials = bench.expand(g)
    t = bench.BM.Timing(**{k: float(v) for k, v in g["timing"].items()})
    minutes = len(trials) * (t.total_s + 25.0) / 60 + 3 * len(g["dvls"])
    assert {(t.controller, t.dvl) for t in trials} == {(c, d) for c in g["controllers"] for d in g["dvls"]}
    assert minutes < 20, f"{minutes:.0f} min"


def test_water_azimuth():
    assert bench.water_azimuth(90.0, 0.0) == 90.0      # heading north, from astern: flows north
    assert bench.water_azimuth(90.0, 90.0) == 0.0      # from port: flows east, to starboard
    assert bench.water_azimuth(90.0, 180.0) == 270.0   # head-on
    assert bench.water_azimuth(0.0, 45.0) == 315.0


def test_resume_skips_finished_trials(tmp_path):
    g = bench.load_grid("smoke")
    trials = bench.expand(g)
    bench.append_row(tmp_path, {"id": trials[0].id, "status": "ok"})
    bench.append_row(tmp_path, {"id": trials[1].id, "status": "aborted", "reason": "2.6 m"})
    bench.append_row(tmp_path, {"id": trials[2].id, "status": "error", "reason": "boom"})
    done = bench.done_ids(tmp_path)
    assert done == {trials[0].id, trials[1].id}, "errors run again"
    with (tmp_path / "trials.csv").open() as fh:
        assert next(csv.reader(fh)) == bench.TRIAL_COLUMNS


def test_unknown_names_are_refused(tmp_path):
    p = tmp_path / "bad.yaml"
    p.write_text("controllers: [poshold, lqr]\ndvls: [a50]\nspeeds_mps: [0]\ndirections_deg: [0]\nrepeats: 1\n"
                 "timing: {base_s: 1, ramp_s: 1, hold_s: 1, recovery_s: 1, steady_s: 1}\n")
    with pytest.raises(SystemExit, match="lqr"):
        bench.load_grid(str(p))


def test_the_report_from_a_fake_session(tmp_path):
    g = bench.load_grid("station_keeping")
    for i, t in enumerate(bench.expand(g)[:40]):
        bench.append_row(tmp_path, {"id": t.id, "dvl": t.dvl, "controller": t.controller, "speed_mps": t.speed_mps,
                                    "direction_deg": t.direction_deg, "repeat": t.repeat,
                                    "status": "ok" if i != 3 else "aborted", "reason": "" if i != 3 else "2.6 m",
                                    "err_steady_rms": 0.01 + 0.1 * t.speed_mps, "err_transient_max": 0.3 * t.speed_mps,
                                    "estimate_drift_end_m": 0.02, "effort_ns": 100.0, "saturation_frac_steady": 0.0,
                                    "settling_s": 5.0})
    md = bench_report.make(tmp_path).read_text()
    assert "40 trials: 39 ok, 1 aborted" in md
    assert "| POSHOLD | A50 | 0.10 |" in md and "## Not ok" in md
    assert (tmp_path / "plots" / "heatmaps.png").is_file()


def test_a_trials_rows_become_metrics_and_a_series(tmp_path):
    """Bench.metrics and write_series on the shape simctl streams (without a vehicle)."""
    import gzip
    import math
    b = object.__new__(bench.Bench)
    b.timing = bench.BM.Timing(base_s=2.0, ramp_s=1.0, hold_s=6.0, recovery_s=2.0, steady_s=3.0)
    t0 = 100.0
    rows = []
    for k in range(int(b.timing.total_s * 50)):
        t = k / 50
        off = 0.1 if b.timing.on_s <= t < b.timing.off_s else 0.0
        rows.append((t0 + t, {"p_tank": [25.0 + off, 12.5, 3.0], "depth_m": 2.0, "heading_enu_deg": 90.0,
                              "v_ground_enu": [0.0, 0.0, 0.0], "v_water_enu": [0.3 if off else 0.0, 0.0, 0.0],
                              "thrust_n": [5.0] * 8, "cmd": [0.1] * 8, "bound_activations": 0}))
    ekf = [(k / 10, 0.0 + (0.1 if b.timing.on_s <= k / 10 < b.timing.off_s else 0.0), 0.0) for k in range(110)]
    m = b.metrics(rows, ekf, t0, 0.0, (100, 95))
    assert m["err_steady_rms"] == 0.1 and m["steady_offset_along_m"] == 0.1 and m["dvl_lock_frac"] == 0.95
    assert m["estimate_drift_max_m"] < 0.11 and all(not isinstance(v, float) or math.isfinite(v) for v in m.values()
                                                    if v is not None)
    tr = bench.Trial("a50", "keeper", 0.3, 90.0, 1)
    bench.write_series(tmp_path, tr, [(r[0] - t0, r[1]) for r in rows] + [("ekf", e) for e in ekf])
    with gzip.open(tmp_path / "series" / f"{tr.id}.csv.gz", "rt") as f:
        lines = f.read().splitlines()
    assert lines[0].startswith("t,source,x,y") and len(lines) == 1 + len(rows) + len(ekf)
    assert len(lines[1].split(",")) == len(lines[0].split(",")) == len(lines[-1].split(","))
