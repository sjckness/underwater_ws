"""deploy/hil/windows/hil_up.py: the HIL from a Windows PC. Its Windows actions cannot run here; its decisions can."""
import base64
import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("hil_up", ROOT / "deploy/hil/windows/hil_up.py")
h = importlib.util.module_from_spec(spec)
spec.loader.exec_module(h)


def test_the_addresses_are_the_presets_and_the_targets():
    from uw import config, targets
    cfg = config.load(config.POOL_CONFIG, presets=["hil_pi"])
    assert config.get(cfg, "physics.bind") == h.PC and config.get(cfg, "physics.port") == h.PORT
    assert config.get(cfg, "physics.control.port") == h.CONTROL
    assert targets.load("hil-pi")["host"] == h.PI


def test_the_physics_is_never_uw_hils():
    assert h.uw_args("up", ["--yes"], "hil-pi") == ["hil", "pi", "up", "--target", "hil-pi", "--external-physics",
                                                    "--simctl", "127.0.0.1:9031", "--yes"]
    assert "172.30.96.1:9031" in h.uw_args("fly", [], "hil-pi", "172.30.96.1")          # Windows 10
    assert h.uw_args("smoke", [], "hil-pi") == ["smoke", "hil-pi"]


def test_the_world_goes_to_the_physics_the_rest_to_uw():
    assert h.split_presets(["--preset", "gate30", "--yes", "--preset=strong"]) == (
        ["--preset", "gate30", "--preset", "strong"], ["--yes"])


def test_the_address_is_matched_whole():
    assert h.has_address("   IPv4 Address. . . . : 192.168.2.1\r\n")
    assert not h.has_address("192.168.2.10") and not h.has_address("1192.168.2.1")


def test_adapters_from_powershell():
    assert h.adapters("12|Ethernet|Up\r\n7|Ethernet 2|Disconnected\r\n\r\nnoise\r\n") == [
        (12, "Ethernet", "Up"), (7, "Ethernet 2", "Disconnected")]


def test_powershell_gets_its_script_without_quoting():
    script = "New-NetFirewallRule -DisplayName 'uw HIL: \"x\"'"
    assert base64.b64decode(h.pu.encoded(script)).decode("utf-16-le") == script


def test_it_refuses_to_run_off_windows():
    with pytest.raises(SystemExit, match="Windows"):
        h.main(["check"])
