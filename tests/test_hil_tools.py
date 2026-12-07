"""The host side of the HIL on the bench Pi (docs/HIL_PI.md): uw/blueos.py, uw/hil.py, the image deploy and smoke
helpers, the targets. Host test, standard library + pyyaml; nothing here talks to a Pi or to Docker.
"""
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from uw import blueos, image, targets  # noqa: E402
from uw import smoke  # noqa: E402
from uw.remote import Remote, RemoteError  # noqa: E402


def test_sitl_parm_is_what_the_physics_and_the_pool_scene_assume():
    p = blueos.read_params_file(ROOT / "deploy" / "hil" / "pi" / "sitl.parm")
    assert p["FRAME_CONFIG"] == 2 and p["SIM_RATE_HZ"] == 400
    assert p["SERVO9_FUNCTION"] == 7 and p["SERVO10_FUNCTION"] == 181          # pool.yaml tilt_servo 9, lights 10
    assert "SYSID_THISMAV" not in p                                             # gone in ArduSub 4.7 (MAV_SYSID)
    assert all(len(n) <= 16 for n in p)


def test_param_ids_are_mavlink_char16():
    assert blueos._param_id("FRAME_CONFIG") == list("FRAME_CONFIG") + ["\u0000"] * 4
    assert blueos._param_id("SERVO10_FUNCTION") == list("SERVO10_FUNCTION")
    assert blueos._param_name(list("SERVO10_FUNCTION")) == "SERVO10_FUNCTION"
    assert blueos._param_name(blueos._param_id("SIM_RATE_HZ")) == "SIM_RATE_HZ"
    with pytest.raises(ValueError):
        blueos._param_id("A_NAME_LONGER_THAN_16")


def test_kraken_container_names():
    """core/services/kraken/settings.py: "extension-" + docker + tag without non-alphanumerics."""
    assert blueos.extension_container("uw-rov", "pi") == "extension-uwrovpi"
    assert blueos.extension_container("itskalvik/blueos-ros2", "0.1.0") == "extension-itskalvikblueosros2010"


def test_sitl_board_recognised():
    assert blueos.is_sitl({"name": "SITL", "platform": "SITL_x86_64_linux_gnu"})
    assert blueos.is_sitl({"name": "x", "platform": "SITL_arm_linux_gnueabihf"})
    assert not blueos.is_sitl({"name": "Navigator", "platform": "navigator"})
    assert not blueos.is_sitl(None)


def test_changes_are_only_printed_in_a_dry_run(capsys):
    api = blueos.BlueOS("http://192.0.2.1", confirm=lambda q: pytest.fail("a dry run must not ask"), dry_run=True)
    assert api.set_sitl_frame("JSON") is None and api.restart_autopilot() is None
    out = capsys.readouterr().out
    assert "POST http://192.0.2.1/ardupilot-manager/v1.0/sitl_frame?frame=JSON" in out and "[dry-run] not sent" in out


def test_an_unconfirmed_change_is_not_sent():
    api = blueos.BlueOS("http://192.0.2.1", confirm=lambda q: False, echo=lambda *_: None)
    with pytest.raises(blueos.BlueOSError, match="not confirmed"):
        api.restart_autopilot()


def test_the_extension_spec_is_a_kraken_install_body():
    spec = json.loads((ROOT / "robot" / "bluerov2" / "blueos" / "extensions" / "uw_rov.json").read_text())
    assert spec["docker"] == "uw-rov" and spec["tag"] == "pi" and spec["identifier"] == "uw.rov"
    perm = spec["permissions"]
    assert perm["NetworkMode"] == "host" and "Privileged" not in perm["HostConfig"]
    assert "/usr/blueos/extensions/ros2/:/root/persistent_ws/:rw" in perm["HostConfig"]["Binds"]


@pytest.mark.parametrize("name,arch,transport", [("hil-pi", "arm64", "ssh"), ("fakepi", "amd64", "docker")])
def test_the_hil_targets(name, arch, transport):
    t = targets.load(name, quiet=True)
    assert t["kind"] == "rov" and t["deploy"] == "image" and t["arch"] == arch
    assert t.get("transport", "ssh") == transport
    assert t["container"] == blueos.extension_container("uw-rov", "pi")
    assert t["fcu_url"] == "tcp://127.0.0.1:5777" and t["hil"]["physics_port"] == 9002


def test_the_docker_transport_runs_sh_in_the_fake_pi():
    r = Remote({"name": "fakepi", "transport": "docker", "host_container": "uw-hilpi-fakepi"})
    assert r.argv("docker ps") == ["docker", "exec", "-i", "uw-hilpi-fakepi", "sh", "-c", "docker ps"]
    with pytest.raises(RemoteError, match="rsync"):
        r.rsync("a", "b")
    with pytest.raises(RemoteError, match="transport"):
        Remote({"name": "x", "transport": "telnet"})


def test_the_image_copy_pipes_save_into_the_targets_load(capsys):
    r = Remote({"name": "hil-pi", "host": "192.168.2.2", "user": "pi"}, dry_run=True)
    r.load_image("uw-rov:abc1234", "zstd")
    out = capsys.readouterr().out
    assert "docker save uw-rov:abc1234 | zstd -T0 -3 -q | ssh" in out and "pi@192.168.2.2 'zstd -dq | docker load'" in out


def test_image_tags_name_the_non_default_arch(monkeypatch):
    monkeypatch.setattr(image, "git_sha", lambda: "abc1234")
    assert image.tag_for("rov") == "abc1234" and image.tag_for("rov", "linux/arm64") == "abc1234"
    assert image.tag_for("rov", "linux/amd64") == "abc1234-amd64"
    assert image.tag_for("rov", "linux/amd64,linux/arm64") == "abc1234"


@pytest.mark.parametrize("raw,now,ok", [("throttled=0x0", "none", True), ("throttled=0x50000", "none", True),
                                         ("throttled=0x50005", "under-voltage, throttled", False)])
def test_get_throttled_is_decoded(raw, now, ok):
    r = SimpleNamespace(sh=lambda *a, **k: raw)
    bits, text = smoke.throttled(r)
    assert (not bits & 0xF) is ok and f"now {now}" in text
    if bits >> 16:
        assert "since boot under-voltage, throttled" in text


def test_no_vcgencmd_is_not_a_pi():
    assert smoke.throttled(SimpleNamespace(sh=lambda *a, **k: "")) is None


def test_the_rov_image_carries_the_relay_and_the_start_script():
    df = (ROOT / "deploy" / "docker" / "Dockerfile.rov").read_text()
    ignore = (ROOT / "deploy" / "docker" / "Dockerfile.rov.dockerignore").read_text()
    for path in ("deploy/hil/pi/json_relay.py", "deploy/docker/rov_start.sh"):
        assert f"COPY --chmod=755 {path}" in df and f"!{path}" in ignore
    assert 'ENTRYPOINT ["/usr/local/bin/uw_start.sh"]' in df
    start = (ROOT / "deploy" / "docker" / "rov_start.sh").read_text()
    code = [ln for ln in start.splitlines() if ln.strip() and not ln.lstrip().startswith("#")]
    assert code[-1].strip() == 'exec /start.sh "$@"'
    assert not any("uw_json_relay" in ln for ln in code), "the relay must not start with the extension (a vehicle)"


def test_ping_output_is_summarised():
    from uw import hil
    out = ("PING 192.168.2.2 (192.168.2.2) 56(84) bytes of data.\n"
           + "".join(f"64 bytes from 192.168.2.2: icmp_seq={i} ttl=64 time={t} ms\n"
                     for i, t in enumerate([0.2, 0.15, 0.3, 1.9, 0.18], 1))
           + "\n--- 192.168.2.2 ping statistics ---\n6 packets transmitted, 5 received, 16.6667% packet loss, time 1000ms\n")
    p = hil.parse_ping(out)
    assert (p["sent"], p["received"], p["n"]) == (6, 5, 5)
    assert p["min"] == 0.15 and p["p50"] == 0.2 and p["max"] == 1.9 and p["p99"] == 1.9
    assert hil.parse_ping("") == {"sent": None, "received": 0}


def test_the_bench_bag_is_only_printed_in_a_dry_run(capsys, monkeypatch):
    from uw import hil
    args = SimpleNamespace(dry_run=True, yes=False)
    pi = hil.Pi(targets.load("hil-pi", quiet=True), args)
    monkeypatch.setattr(pi, "_bag_pids", lambda: "")
    monkeypatch.setattr(hil, "confirm", lambda *a: pytest.fail("a dry run must not ask"))
    assert pi.record_start() is False
    out = capsys.readouterr().out
    assert "docker exec -d extension-uwrovpi bash -c" in out and "ros2 run rov_bringup record --profile light" in out


def test_hil_logs_never_reach_the_real_vehicles_index():
    from uw import logs
    for name in ("hil-pi", "fakepi"):
        idx = logs.index_path(targets.load(name, quiet=True))
        assert "robot" not in idx.parts, f"{name}: {idx}"


def test_the_hil_physics_runs_a_world_with_the_link_settings_last(capsys, tmp_path, monkeypatch):
    from uw import hil
    monkeypatch.setattr(hil, "STATE", tmp_path)
    hil.Physics("t", "192.168.2.1", 9002, presets=["gate30"]).start(dry=True)
    out = capsys.readouterr().out
    assert "--preset gate30 --preset hil_pi --set physics.bind=192.168.2.1" in out
    hil.Physics("t", "192.168.2.1", 9002).start(dry=True)
    assert "physics_proc --preset hil_pi --set" in capsys.readouterr().out
    assert hil.Physics("t", "192.168.2.1", 9002).world() is None          # not running


def test_gate30_and_hil_pi_compose():
    from uw import config
    cfg = config.load(config.POOL_CONFIG, presets=["gate30", "hil_pi"])
    assert config.get(cfg, "pool.size") == [30.0, 30.0, 30.0] and config.get(cfg, "site.flow.enabled")
    assert config.get(cfg, "physics.bind") == "192.168.2.1" and float(config.get(cfg, "physics.rtf")) == 0.0


def test_sitl_keeps_a_parent_after_uw_hil_returns(tmp_path):
    """ArduSub's SITL exits when the process that started it is gone: the shell of sitl_argv must stay, and its arguments
    must arrive as given. A stand-in for SITL writes its parent's pid and waits."""
    import os
    import signal
    import subprocess
    import time

    from uw.hil import sitl_argv
    out = tmp_path / "ppid"
    fake = [sys.executable, "-c", "import os,sys,time; open(sys.argv[1],'w').write(f'{os.getppid()} {sys.argv[2]}'); "
            "time.sleep(60)", str(out), "JSON:127.0.0.1 with spaces"]
    code = ("import subprocess,sys; sys.path.insert(0, %r); from uw.hil import sitl_argv; "
            "print(subprocess.Popen(sitl_argv(%r), start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).pid)" % (str(ROOT), fake))
    pid = int(subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True).stdout)
    try:
        for _ in range(50):
            if out.is_file() and out.read_text():
                break
            time.sleep(0.1)
        parent, arg = out.read_text().split(" ", 1)
        assert int(parent) == pid and arg == "JSON:127.0.0.1 with spaces"
        os.kill(pid, 0)                                # still there, although the process that started it returned
    finally:
        os.killpg(pid, signal.SIGKILL)
    assert sitl_argv(["x"])[-1] == "x"


def test_the_physics_can_be_someone_elses(capsys):
    """hil.bat starts the physics on Windows: `--external-physics` is `--isaac` by another name."""
    from uw import hil
    with pytest.raises(SystemExit):
        hil.main(["pi", "up", "--help"])
    assert "--external-physics" in capsys.readouterr().out
