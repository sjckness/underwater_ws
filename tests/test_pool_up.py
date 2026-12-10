"""deploy/hil/windows/pool/pool_up.py (M12): the Work's one-command pool. Its Windows actions cannot run here; its
decisions are plain functions over the text Windows' tools print, and those are tested with that text."""
import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("pool_up", ROOT / "deploy/hil/windows/pool/pool_up.py")
pu = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pu)


def test_the_repo_root_and_the_files_it_drives_exist():
    assert pu.REPO == ROOT
    for f in ("run_pool.bat", "setup_blueos_wsl.sh", "stack.sh", "wslconfig.example"):
        assert (pu.HERE / f).is_file(), f
    assert (ROOT / "pool.bat").is_file() and (ROOT / "vehicles/bluerov2_heavy/fetch_bluerov2.py").is_file()
    assert (ROOT / "sim/tools/fetch_props.py").is_file()


def test_wsl_output_is_utf16_and_its_own_parsing():
    raw = "WSL version: 2.3.26.0\r\nKernel version: 5.15.167.4-1\r\n".encode("utf-16-le")
    text = pu.decode(raw)
    assert pu.wsl_major_version(text) == 2
    assert pu.wsl_major_version(pu.decode("Versione WSL: 2.0.14.0".encode("utf-16-le"))) == 2   # localised label
    assert pu.wsl_major_version("") is None
    names = pu.decode("Ubuntu-24.04\r\ndocker-desktop\r\n".encode("utf-16-le"))
    assert pu.distros(names) == ["Ubuntu-24.04", "docker-desktop"]
    assert pu.decode(b"DOCKER_OK\nMODE=mirrored\n") == "DOCKER_OK\nMODE=mirrored\n"     # a Linux command: UTF-8


def test_the_wslconfig_gets_only_what_it_lacks():
    example = (pu.HERE / "wslconfig.example").read_text()
    text, added = pu.merge_wslconfig(None, example)
    assert text == example and added
    mine = "[wsl2]\nmemory=16GB\nnetworkingMode=NAT\n\n[interop]\nenabled=true\n"
    text, added = pu.merge_wslconfig(mine, example)
    assert "memory=16GB" in text and "networkingMode=NAT" in text, "the user's values stay"
    assert "wsl2.networkingMode" not in added and "wsl2.dnsTunneling" in added
    assert pu.networking_mode(text) == "NAT", "a different mode is the user's call (check_wsl stops on it)"
    assert "[experimental]\nhostAddressLoopback=true" in text
    assert text.index("dnsTunneling=true") < text.index("[interop]"), "added inside its own section"
    assert pu.networking_mode(example) == "mirrored" and pu.networking_mode("[wsl2]\nmemory=8GB\n") is None
    again, added2 = pu.merge_wslconfig(text, example)
    assert added2 == [] and again.rstrip() == text.rstrip()


def test_crlf_files_and_ports_from_the_tools_text():
    eol = ("i/lf    w/crlf  attr/text eol=lf      \tdeploy/docker/pool/compose.yaml\n"
           "i/lf    w/lf    attr/text eol=lf      \tdeploy/hil/windows/pool/stack.sh\n"
           "i/lf    w/crlf  attr/text eol=crlf    \tdeploy/docker/ardusub_sitl/run.bat\n"
           "i/crlf  w/crlf  attr/text eol=crlf    \tdeploy/hil/windows/pool/run_pool.bat\n")
    assert pu.crlf_files(eol) == ["deploy/docker/pool/compose.yaml"]
    netstat = ("  Proto  Local Address          Foreign Address        State           PID\n"
               "  TCP    0.0.0.0:80             0.0.0.0:0              LISTENING       4\n"
               "  TCP    127.0.0.1:16171        0.0.0.0:0              LISTENING       9876\n"
               "  TCP    192.168.1.5:8000       0.0.0.0:0              LISTENING       55\n"
               "  TCP    127.0.0.1:9020         127.0.0.1:50000        ESTABLISHED     11\n"
               "  UDP    127.0.0.1:9002         *:*                                    4321\n")
    assert pu.listening_ports(netstat) == {80: "4", 16171: "9876", 9002: "4321"}


def test_missing_props(tmp_path):
    (tmp_path / "chair").mkdir()
    (tmp_path / "chair" / "chair.usd").write_text("#usda 1.0\n")
    assert pu.missing_props(["ball", "chair"], tmp_path) == ["ball"]


def test_the_placed_objects_are_the_pool_configs():
    ids = pu.placed_object_ids()
    assert {"diver", "chair", "ball"} <= set(ids)


def test_it_refuses_to_run_off_windows(monkeypatch):
    monkeypatch.setattr(pu.os, "name", "posix")
    with pytest.raises(SystemExit, match="Work machine"):
        pu.main(["--check"])


def test_without_isaac_the_options_of_uw_pool_are_refused():
    assert pu.no_isaac_args(["--gui", "--preset", "strong", "--view=chase"]) == ["--gui", "--view=chase"]
    assert pu.no_isaac_args(["--preset", "strong", "--set", "physics.rtf=1.0"]) == []


def test_status_ignores_only_the_camera():
    text = ("  [ok]   BlueOS (WSL, port 80)\n  [FAIL] camera publishing (mediamtx)   curl: (22) 404\n"
            "  [FAIL] DVL gateway (bridge .3)   curl: (7) refused\n")
    assert len(pu.status_failures(text)) == 1 and "DVL gateway" in pu.status_failures(text)[0]
    assert pu.status_failures(text.replace("[FAIL] DVL", "[ok] DVL")) == []


def test_scripts_go_to_wsl_as_plain_words(monkeypatch):
    """wsl.exe hands what follows `--` to a shell: nothing there may need quoting."""
    seen = []
    monkeypatch.setattr(pu, "run", lambda cmd, **kw: seen.append(cmd) or type(
        "P", (), {"stdout": b"DOCKER_OK\nMODE=mirrored\nHOST=127.0.0.1\nGUEST=192.168.1.5/24\n"})())
    assert pu.docker_ready() == (True, pu.Net("mirrored", "127.0.0.1", "192.168.1.5/24"))
    words = seen[0][seen[0].index("--") + 1:]
    assert words[0] == "bash" and not any(c in w for w in words for c in "$'\"` ;|&()")


def test_the_example_keeps_the_distribution_running():
    example = (pu.HERE / "wslconfig.example").read_text()
    text, added = pu.merge_wslconfig("[wsl2]\nnetworkingMode=mirrored\n", example)
    assert "general.instanceIdleTimeout" in added and "[general]\ninstanceIdleTimeout=-1" in text


def test_the_bat_files_have_crlf_and_no_accents():
    """cmd.exe misreads labels in LF files, and the console's code page is not UTF-8."""
    for f in ("pool.bat", "hil.bat", "install.bat", "deploy/hil/windows/pool/run_pool.bat"):
        raw = (ROOT / f).read_bytes()
        assert raw.count(b"\n") == raw.count(b"\r\n") > 5, f
        raw.decode("ascii")
    (ROOT / "deploy/hil/windows/install.ps1").read_bytes().decode("ascii")      # 5.1 reads a BOM-less file as ANSI


def test_install_bat_and_the_launchers_agree_on_the_environment():
    ps1 = (ROOT / "deploy/hil/windows/install.ps1").read_text()
    assert "Join-Path $env:LOCALAPPDATA 'uw'" in ps1 and "Join-Path $UwHome 'env'" in ps1
    for f in ("pool.bat", "hil.bat"):
        assert r"%LOCALAPPDATA%\uw\env\Scripts\python.exe" in (ROOT / f).read_text()


def test_windows_10_gets_the_nat_wslconfig():
    assert pu.wslconfig_example(19045, None) == "wslconfig.win10.example"
    assert pu.wslconfig_example(22621, None) == pu.wslconfig_example(26100, "[wsl2]\nnetworkingMode=Mirrored\n") == "wslconfig.example"
    assert pu.wslconfig_example(26100, "[wsl2]\nnetworkingMode=nat\n") == "wslconfig.win10.example", "the user's choice stays"
    assert "mirrored" not in pu.merge_wslconfig(None, (pu.HERE / "wslconfig.win10.example").read_text())[0].split("[wsl2]")[1]


def test_the_physics_listens_where_wsl_finds_it():
    from uw import config
    assert pu.Net("mirrored", "127.0.0.1").args() == [] and pu.Net("mirrored", "127.0.0.1").problem() is None
    net = pu.parse_net("NO_DOCKER\r\nMODE=nat\r\nHOST=172.30.96.1\r\nGUEST=172.30.98.229/20\r\n")
    assert net == pu.Net("nat", "172.30.96.1", "172.30.98.229/20") and net.problem() is None
    sets = [a for a in net.args() if a != "--set"]
    cfg = config.load(config.POOL_CONFIG, overrides=sets, profile="workstation")
    assert config.get(cfg, "physics.bind") == config.get(cfg, "dvl.device.bind") == "172.30.96.1"
    assert config.get(cfg, "physics.control.bind") == ["127.0.0.1", "172.30.96.1"]
    assert not any("physics.bind" in a for a in net.args(control_only=True)), "the HIL's packets come from the Pi's cable"


def test_networks_the_pool_cannot_use():
    assert "consomme" in pu.Net("consomme", "", "").problem()[0]
    assert "restart Windows" in pu.Net("nat", "172.31.240.1", "172.31.250.7/20").problem()[1]
    assert "no network" in pu.Net("nat", "", "").problem()[0]


def test_the_firewall_opens_the_ports_of_the_config():
    from uw import config
    cfg = config.load(config.POOL_CONFIG, profile="workstation")
    tcp = {int(p) for p in pu.FIREWALL["uw-pool-wsl-tcp"][1].split(",")}
    assert pu.FIREWALL["uw-pool-wsl-udp"][1] == str(config.get(cfg, "physics.port"))
    assert {config.get(cfg, "physics.control.port"), 9031, 8061, 16171} == tcp


def test_install_bat_is_stored_with_crlf():
    """Downloaded alone from GitHub it arrives as git stores it, and CMD can miss a label in a file with LF."""
    raw = (ROOT / "install.bat").read_bytes()
    assert raw.count(b"\n") == raw.count(b"\r\n") > 0
    assert "\ninstall.bat -text\n" in (ROOT / ".gitattributes").read_text()


def test_firewall_rules_are_read_in_the_registry(monkeypatch):
    """Windows 10 refuses Get-NetFirewallRule without elevation: the check reads the registry, one value per rule."""
    asked = []

    def fake_run(cmd, **kw):
        asked.append(cmd)
        return pu.subprocess.CompletedProcess(cmd, 0 if cmd[-1] == "there" else 1)

    monkeypatch.setattr(pu, "run", fake_run)
    assert pu.rule_ok("there")
    assert not pu.rule_ok("there", "missing")
    assert asked[0] == ["reg", "query", pu.FIREWALL_RULES, "/v", "there"]
    assert pu.FIREWALL_RULES.endswith(r"\FirewallPolicy\FirewallRules")
