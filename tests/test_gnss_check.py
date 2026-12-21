"""`uw gnss check`: statistics, reference points, the analysis against synthetic logs of known truth, the errors,
and the whole run with the simulated receiver. No hardware, no internet. The UBX tests need pyubx2."""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

import numpy as np
import pytest

from uw.deps import require
from vehicles.common.gnss import geo
from vehicles.common.gnss.check import campaign, cli, reference, stat
from vehicles.common.gnss.check.live import TestError as CheckError
from vehicles.common.gnss.check.live import holders, open_port
from vehicles.common.gnss.check.session import Session

DATA = Path(__file__).parent / "data" / "gnss"
CHECK = cli.load_check()
LAT, LON, H = 45.0, 7.0, 300.0                 # a made-up mark
M_LAT, M_LON = 111_132.0, 111_320.0 * math.cos(math.radians(LAT))


def pyubx2():
    try:
        return require("pyubx2", "pyubx2", "1.4.2", install=False)
    except ImportError as exc:
        pytest.skip(f"pyubx2 not installed here: {exc}")


def ar1(rng, n, sigma, phi):
    x = np.empty(n)
    x[0] = rng.normal(0, sigma)
    q = sigma * math.sqrt(1 - phi**2)
    for i in range(1, n):
        x[i] = phi * x[i - 1] + rng.normal(0, q)
    return x


# statistics -----------------------------------------------------------------------------------------------------
def test_zero_false_fixes_out_of_ten_is_not_zero_percent():
    lo, hi = stat.clopper_pearson(0, 10)
    assert lo == 0 and hi == pytest.approx(0.3085, abs=1e-3)


def test_correlated_samples_count_for_less():
    rng = np.random.default_rng(3)
    x = ar1(rng, 40000, 1.0, 0.9)
    assert stat.correlation_time(x, 0.2) == pytest.approx(0.2 * 1.9 / 0.1, rel=0.2)
    assert stat.effective_n(x, 0.2) < 40000 / 10


def test_the_95_percent_interval_of_a_correlated_mean_holds_the_truth():
    rng = np.random.default_rng(7)
    inside = 0
    for _ in range(300):
        mean, half = stat.mean_ci(5.0 + ar1(rng, 3000, 0.01, 0.95), 0.2)
        inside += abs(mean - 5.0) <= half
    assert 0.90 <= inside / 300 <= 0.99


# reference points -----------------------------------------------------------------------------------------------
def test_the_transformation_reproduces_the_examples_of_euref_tn1():
    for xyz, epoch, want in (([4027893.6719, 307045.9064, 4919475.1704], 2010.0,
                              [4027894.0053, 307045.5939, 4919474.9083]),
                             ([4027893.5358, 307046.0740, 4919475.2748], 2020.0,
                              [4027894.0033, 307045.5889, 4919474.9047])):
        assert reference.itrf2014_to_etrf2000(xyz, epoch) == pytest.approx(want, abs=2e-4)


def record(**over):
    return {"lat": LAT, "lon": LON, "h_ellissoidica": H, "sistema": "ETRF2000", "epoca": 2008.0,
            "sigma_oriz_m": 0.01, "sigma_vert_m": 0.02, "fonte": "test", "tipo": "certificato", **over}


@pytest.mark.parametrize("rec, horizontal, vertical, reason", [
    (None, False, False, "non è in points.yaml"),
    (record(lat=None), False, False, "non ha coordinate"),
    (record(tipo="approssimato"), False, False, "solo precisione"),
    (record(sistema="WGS84"), False, False, "confronto rifiutato"),
    (record(sigma_oriz_m=None), False, False, "sigma_oriz_m"),
    (record(h_ellissoidica=None, h_ortometrica=250.0), True, False, "geoide"),
    (record(), True, True, None),
])
def test_what_a_point_allows(rec, horizontal, vertical, reason):
    got = reference.evaluate(rec, "ETRF2000")
    assert (got["horizontal"], got["vertical"]) == (horizontal, vertical)
    assert reason is None or reason in got["reasons"][0]


def test_the_example_points_file_carries_no_coordinates():
    pts = reference.load_points(cli.CONFIG_DIR / "points.example.yaml")
    assert all(pts["points"]["P1"][k] is None for k in ("lat", "lon", "h_ellissoidica", "tipo"))


# synthetic logs of known truth ----------------------------------------------------------------------------------
class Writer:
    """A session folder written byte by byte, with its markers."""

    def __init__(self, folder: Path, manifest: dict):
        from pyubx2 import UBXMessage
        self.U = UBXMessage
        folder.mkdir(parents=True)
        self.dir, self.raw, self.events, self.itow = folder, bytearray(), [], 100_000_000
        (folder / "manifest.json").write_text(json.dumps(manifest))

    def mark(self, event, **kw):
        self.events.append({"t": 1.8e9 + self.itow / 1000, "event": event, "offset": len(self.raw),
                            "itow": self.itow, **kw})

    def epoch(self, e, n, u, carr=2, hacc_mm=14):
        lat, lon, h = LAT + n / M_LAT, LON + e / M_LON, H + u
        self.itow += 200
        lat7, lon7, mm = round(lat, 7), round(lon, 7), h * 1000
        pvt = self.U("NAV", "NAV-PVT", 0, iTOW=self.itow, fixType=3, gnssFixOk=1, carrSoln=carr, numSV=30,
                     lat=lat7, lon=lon7, height=int(mm), hAcc=hacc_mm, vAcc=hacc_mm * 2, pDOP=1.2)
        hp = self.U("NAV", "NAV-HPPOSLLH", 0, iTOW=self.itow, lat=lat7, lon=lon7, height=int(mm), hMSL=int(mm),
                    _HPlat=round(lat - lat7, 9), _HPlon=round(lon - lon7, 9), _HPheight=round(mm - int(mm), 1),
                    hAcc=hacc_mm, vAcc=hacc_mm * 2)
        self.raw += pvt.serialize() + hp.serialize()

    def close(self):
        (self.dir / "raw.ubx").write_bytes(self.raw)
        (self.dir / "events.jsonl").write_text("".join(json.dumps(e) + "\n" for e in self.events))
        return self.dir


SIGMA, BIAS_E, FALSE_AT, FALSE_M = 0.006, 0.05, 4, 0.20


def synthetic(folder: Path, seed=1) -> Path:
    """5 minutes of S2 with 6 mm of correlated noise and 5 cm of bias east, then ten restarts, one of which has a
    fixed wrong by 20 cm; the corrections stop for 20 s once."""
    rng = np.random.default_rng(seed)
    w = Writer(folder, {"point": "P1", "antenna_height_m": 0.10, "outcome": "complete", "kind": "static"})
    noise = lambda n: (ar1(rng, n, SIGMA, 0.9), ar1(rng, n, SIGMA, 0.9), ar1(rng, n, 2 * SIGMA, 0.9))
    w.mark("phase_start", phase="S2")
    for e, n, u in zip(*noise(1500)):
        w.epoch(BIAS_E + e, n, 0.10 + u)
    w.mark("phase_end", phase="S2")
    for i in range(1, 11):
        w.mark("restart_start", phase="S3", index=i)
        for _ in range(20):
            w.epoch(1.0, 1.0, 1.0, carr=0, hacc_mm=1500)
        w.mark("restart_fixed", phase="S3", index=i, waited_s=4.0)
        w.mark("record_start", phase="S3", index=i)
        off = FALSE_M if i == FALSE_AT else 0.0
        for e, n, u in zip(*noise(300)):
            w.epoch(BIAS_E + off + e, n, 0.10 + u)
        w.mark("record_end", phase="S3", index=i)
        w.mark("restart_end", phase="S3", index=i)
    times = [1.8e9 + k for k in range(100)] + [1.8e9 + 120 + k for k in range(100)]
    (w.dir / "rtcm.jsonl").write_text("".join(json.dumps({"t": t, "offset": 0, "len": 100, "types": [1077]}) + "\n"
                                              for t in times))
    return w.close()


def analyse(folder, **ref):
    from vehicles.common.gnss.check.report import report
    return report(folder, CHECK, {"points": {"P1": record(**ref)}, "distances": []})


def test_the_analysis_finds_what_was_put_in(tmp_path):
    pyubx2()
    met = analyse(synthetic(tmp_path / "s"))
    fixed = met["precision"]["S2"]["fixed"]
    assert fixed["std_e"] == pytest.approx(SIGMA, rel=0.2) and fixed["std_u"] == pytest.approx(2 * SIGMA, rel=0.2)
    assert fixed["cep50"] == pytest.approx(SIGMA * 1.1774, rel=0.2)
    assert fixed["n_eff"] < fixed["n"] / 5 and fixed["ci95"]["cep50"][0] <= fixed["cep50"] <= fixed["ci95"]["cep50"][1]

    rep = met["repeatability"]
    assert [r["index"] for r in rep["restarts"] if r["suspect"]] == [FALSE_AT]
    assert rep["max_dist_h"] == pytest.approx(FALSE_M, abs=0.01)
    assert rep["false_fix_ci95"][1] > 0.4

    acc = met["accuracy"]["fixed"]
    assert abs(acc["d_e"] - BIAS_E) <= acc["ci95_e"] and abs(acc["d_n"]) <= 2 * acc["ci95_n"]
    assert abs(acc["d_u"]) < 0.005 and not acc["compatible_h"] and not acc["warning"]
    assert "non si può verificare niente sotto 2.0 cm" in acc["sentence"]

    assert (met["corrections"]["rtcm"]["gaps_over_5s"], met["corrections"]["rtcm"]["longest_gap_s"]) == (1, 21.0)
    assert [v["status"] for v in met["verdicts"]] == ["OK", "ATTENZIONE", "ATTENZIONE"]
    html = (tmp_path / "s" / "report.html").read_text()
    assert "data:image/png" in html and "http://" not in html


def test_a_reference_more_than_a_metre_away_warns_and_an_approximate_one_gives_no_accuracy(tmp_path):
    pyubx2()
    folder = synthetic(tmp_path / "s")
    far = analyse(folder, lat=LAT + 3 / M_LAT)
    assert far["accuracy"]["fixed"]["warning"] and "Oltre 1 m" in far["verdicts"][2]["text"]
    rough = analyse(folder, tipo="approssimato")
    assert rough["verdicts"][2]["status"] == "NON VALUTABILE" and "fixed" not in rough["accuracy"]
    assert rough["verdicts"][0]["status"] == "OK"


def test_a_truncated_log_and_a_log_without_markers_are_still_read(tmp_path):
    pyubx2()
    folder = synthetic(tmp_path / "s")
    for name in ("events.jsonl", "manifest.json", "rtcm.jsonl"):
        (folder / name).unlink()
    data = (folder / "raw.ubx").read_bytes()
    (folder / "raw.ubx").write_bytes(data[: len(data) // 4 - 11])
    met = analyse(folder)
    assert met["used"]["raw_truncated"] and met["precision"]["S2"]["fixed"]["n"] > 100


def test_a_real_log_without_a_fix(tmp_path):
    """Recorded indoors on 2026-12-21 (gnss_lab): satellites seen, never a fix, no position in it."""
    pyubx2()
    import shutil
    shutil.copy(DATA / "indoor_no_fix" / "raw.ubx", tmp_path)
    met = analyse(tmp_path)
    assert met["used"]["epochs"] > 20 and met["used"]["without_fix"] == met["used"]["epochs"]
    assert {v["status"] for v in met["verdicts"]} == {"NON VALUTABILE"}


def test_compare_distance_and_turned_antenna():
    from vehicles.common.gnss.check.report import compare_metrics

    def met(name, point, e, azimuth):
        return {"session": name, "point": point, "antenna_height_m": 0.1, "antenna_azimuth_deg": azimuth,
                "mean_fixed": {"lat": LAT, "lon": LON + e / M_LON, "h": H, "std_of_mean_m": 0.002}}

    got = compare_metrics([met("a", "P1", 0.0, 0), met("b", "P1", 0.008, 180), met("c", "P2", 10.0, None)],
                          {"distances": [{"a": "P1", "b": "P2", "distanza_m": 10.0, "sigma_m": 0.003}]})
    assert got["rotations"][0]["half_difference_m"] == pytest.approx(0.004, abs=1e-4)
    between_marks = geo.llh_to_enu(LAT, LON + 10.0 / M_LON, H, LAT, LON + 0.004 / M_LON, H)[0]
    assert got["distances"][0]["gnss_m"] == pytest.approx(between_marks, abs=1e-4)
    assert got["distances"][0]["difference_m"] == pytest.approx(between_marks - 10.0, abs=1e-4)
    assert not got["distances"][0]["compatible"]              # 13 mm off a tape good to 3 mm
    assert got["points"]["P1"]["between_std_h_m"] == pytest.approx(0.008 / math.sqrt(2), rel=0.01)


def test_the_campaign_says_what_is_missing(tmp_path):
    for i, (created, extra) in enumerate((("2026-12-01T09:00:00+01:00", {}), ("2026-12-01T10:00:00+01:00", {}),
                                          ("2026-12-01T15:00:00+01:00", {}), ("2026-12-02T09:00:00+01:00", {"sim": True}))):
        d = tmp_path / str(i)
        d.mkdir()
        (d / "manifest.json").write_text(json.dumps({"kind": "static", "outcome": "complete", "point": "P1",
                                                     "created": created, **extra}))
    left = " | ".join(campaign.missing(tmp_path, CHECK["campaign"]))
    assert "punti provati 1 su 2" in left and "2 sessioni valide su 3" in left and "stesso giorno" in left


# errors ---------------------------------------------------------------------------------------------------------
def test_a_port_already_open_names_who_has_it():
    try:
        require("serial", "pyserial", "3.5", install=False)
    except ImportError as exc:
        pytest.skip(f"pyserial not installed here: {exc}")
    import subprocess
    master, slave = os.openpty()
    name = os.ttyname(slave)
    other = subprocess.Popen(["sleep", "30"], stdin=slave)
    try:
        assert [pid for pid, _ in holders(name)] == [other.pid]
        with pytest.raises(CheckError, match=f"PID {other.pid}: sleep 30"):
            open_port(name, 38400)
        assert other.poll() is None
    finally:
        other.kill()
        other.wait()
        os.close(master)
        os.close(slave)


def test_no_password_reaches_the_session_folder(tmp_path):
    s = Session(tmp_path, "x", {"note": "n"}, secrets=["mario", "segretissimo"])
    s.manifest["error"] = "401 for mario:segretissimo"
    s.event("x", detail="segretissimo")
    s.finish("failed", "segretissimo")
    for f in s.dir.iterdir():
        assert b"segretissimo" not in f.read_bytes() and b"mario" not in f.read_bytes()


SHORT = """
no_data_s: 3
doctor: {fix_timeout_s: 15, rtcm_timeout_s: 10, dual_band_min: 6}
static:
  s2_s: 14
  s3: {restarts: 3, drop_timeout_s: 10, fix_timeout_s: 15, record_s: 2}
  s4: {total_s: 10, before_s: 2, off_s: 6}
"""


def run(tmp_path, *args, **sim):
    pyubx2()
    from vehicles.common.gnss.sim import SimReceiver
    (tmp_path / "short.yaml").write_text(SHORT)
    stream = SimReceiver(rate_hz=5, float_s=1, fixed_s=2, **sim)
    rc = cli.main([*args, "--sim", "--logdir", str(tmp_path / "logs"), "--points", str(tmp_path / "none.yaml"),
                   "--check-config", str(tmp_path / "short.yaml")], stream=stream)
    stream.close()
    (folder,) = (tmp_path / "logs").iterdir()
    return rc, folder, json.loads((folder / "manifest.json").read_text())


def test_the_whole_static_run_on_the_simulator_finds_the_false_fix(tmp_path):
    rc, folder, manifest = run(tmp_path, "static", false_fix=(2, 0.3))
    assert rc == 0 and manifest["outcome"] == "complete" and "SIM" in manifest["firmware"]["sw"]
    met = json.loads((folder / "metrics.json").read_text())
    assert [r["index"] for r in met["repeatability"]["restarts"] if r["suspect"]] == [2]
    assert met["outage"]["off_s"] == pytest.approx(6, abs=1.5)
    assert (folder / "report.html").stat().st_size > 10_000 and (folder / "rtcm.bin").stat().st_size > 0
    kinds = [json.loads(x)["event"] for x in (folder / "events.jsonl").read_text().splitlines()]
    assert kinds.count("restart_fixed") == 3 and kinds[-1] == "end"


@pytest.mark.parametrize("sim, words", [({"silent_after_s": 12}, "nessun dato"),
                                        ({"unplug_after_s": 12}, "scollegato")])
def test_data_stopping_ends_the_test_and_leaves_a_readable_session(tmp_path, sim, words):
    rc, folder, manifest = run(tmp_path, "static", **sim)
    assert rc == 1 and manifest["outcome"] == "incomplete" and words in manifest["error"]
    assert (folder / "raw.ubx").stat().st_size > 0 and (folder / "report.html").is_file()


def test_the_default_session_fits_in_half_an_hour():
    s = CHECK["static"]
    assert s["s2_s"] + s["s3"]["budget_s"] + s["s4"]["total_s"] <= 28 * 60        # about 2 minutes for the doctor


def test_no_restart_starts_that_would_overrun_the_budget(tmp_path):
    (tmp_path / "budget.yaml").write_text("static: {s3: {budget_s: 0}}")
    events = []

    class Live:
        session = type("S", (), {"event": lambda self, kind, **kw: events.append((kind, kw))})()
        out = None

    plan = campaign.plan(cli.load_check(str(tmp_path / "budget.yaml")), quick=False)
    campaign.Campaign(Live(), plan, "NRT").s3()
    assert events == [("s3_out_of_time", {"phase": "S3", "done": 0, "planned": 10})]


def test_a_receiver_that_says_nothing_fails_the_doctor(tmp_path):
    rc, folder, manifest = run(tmp_path, "doctor", silent_after_s=0)
    assert rc == 1 and manifest["outcome"] == "failed"
