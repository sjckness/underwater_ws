"""deploy/hil/windows/pool/pool_bench.py: the verdicts of `pool.bat --bench`, on made-up and on recorded numbers."""
import importlib.util
import json
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("pool_bench", ROOT / "deploy/hil/windows/pool/pool_bench.py")
pb = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pb)

FACTS = {"cpu": "A CPU", "cores": 8, "threads": 16, "ram_gb": 31.9, "windows": "Windows 11", "on_battery": False, "gpus": ["iGPU"]}
LIVE = {"speed": 1.0, "worst": 0.999, "stalls_min": 0.0, "seconds": 40.0}


def samples(speeds, stalls=0, resets=(0, 0)):
    out, t = [{"wall": 0.0, "t": 5.0, "stalls": 3, "resets": resets[0], "step_ms": None}], 5.0
    for i, v in enumerate(speeds, 1):
        t += 2.0 * v
        out.append({"wall": 2.0 * i, "t": t, "stalls": 3 + (stalls if i == len(speeds) else 0), "resets": resets[1],
                    "step_ms": {"p50": 0.7, "p95": 1.1}})
    return out


def test_speed_is_over_the_whole_time_and_the_worst_interval_shows():
    s = pb.speed(samples([1.0, 0.5, 1.0, 1.0], stalls=2))
    assert s["speed"] == pytest.approx(0.875) and s["worst"] == pytest.approx(0.5) and s["seconds"] == 8.0
    assert s["stalls_min"] == pytest.approx(15.0) and s["step_p95_ms"] == 1.1


def test_no_speed_without_ardusub_or_across_its_restart():
    assert pb.speed([]) is None and pb.speed(samples([1.0])) is None
    assert pb.speed(samples([0.0, 0.0, 0.0])) is None
    assert pb.speed(samples([1.0, 1.0, 1.0], resets=(0, 1))) is None


@pytest.mark.parametrize("live, reserve, isaac, name", [
    ({}, 4.0, None, "EXCELLENT"),
    ({}, 2.0, None, "GOOD"),
    ({"stalls_min": 3.0}, 4.0, None, "AT THE LIMIT"),
    ({}, 1.2, None, "AT THE LIMIT"),
    ({}, 1.0, None, "TOO SLOW"),
    ({"speed": 0.9}, 4.0, None, "TOO SLOW"),
    ({"worst": 0.5}, 4.0, None, "TOO SLOW"),
    ({}, 4.0, 29.9, "EXCELLENT"),
    ({}, 4.0, 25.0, "AT THE LIMIT"),
    ({}, 4.0, 12.0, "TOO SLOW"),
])
def test_the_level_is_the_worst_of_the_measurements(live, reserve, isaac, name):
    frames = None if isaac is None else {"fps": isaac, "fps_min": isaac, "nominal": 30.0}
    got, why = pb.level({**LIVE, **live}, {"speed": reserve}, frames)
    assert got == name and bool(why) == (name != "EXCELLENT")


def test_the_report_fails_only_below_the_minimum_and_the_reminder_follows_it(tmp_path):
    f = tmp_path / "result.json"
    assert pb.last_warning(f) is None
    for reserve, passed in ((1.2, True), (0.9, False)):
        ok, lines, data = pb.report(FACTS, None, LIVE, {"speed": reserve}, None)
        assert ok is passed and any(data["level"] in ln for ln in lines)
        f.write_text(json.dumps(data))
        assert (pb.last_warning(f) is None) is passed


def test_the_graphics_card_is_only_judged_for_isaac():
    assert pb.parse_smi("NVIDIA GeForce RTX 3080, 10240\n") == ("NVIDIA GeForce RTX 3080", 10.0)
    assert pb.parse_smi("") is None and pb.parse_smi("NVIDIA-SMI has failed because ...") is None
    assert "enough" in pb.gpu_line(("NVIDIA GeForce RTX 5050", 7.96), [])
    assert "little memory" in pb.gpu_line(("NVIDIA GeForce RTX 3050", 6.0), [])
    assert "no Isaac" in pb.gpu_line(("NVIDIA GeForce GTX 1080 Ti", 11.0), []) and "no Isaac" in pb.gpu_line(None, ["Intel"])


def test_isaac_frames_come_from_the_second_half_of_its_lines():
    line = "x INFO %.1f fps (render 6.9, water 1.6, loop %.1f ms); physics 400 packets/s, sim t 12.0 s, 0 stalls"
    got = pb.isaac_fps("\n".join(line % v for v in ((2.0, 400.0), (20.0, 50.0), (29.9, 10.0), (30.1, 10.2))))
    assert got["fps"] == pytest.approx(30.0) and got["fps_min"] == 29.9 and pb.isaac_fps("Traceback") is None


def test_isaac_line_is_the_one_the_pool_logs():
    src = (ROOT / "sim/pool.py").read_text()
    assert '"%.1f fps (render %.1f, water %.1f, loop %.1f ms); physics %.0f packets/s' in src
