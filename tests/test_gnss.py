"""vehicles/common/gnss and `uw gnss`: no receiver, no network. The UBX tests need pyubx2 and skip without it."""
from __future__ import annotations

import math

import numpy as np
import pytest

from uw import gnss as app
from uw.deps import require
from vehicles.common.gnss import geo
from vehicles.common.gnss.ntrip import Dechunker, RtcmCounter
from vehicles.common.gnss.stats import StatsWindow, sol_label


def pyubx2():
    try:
        return require("pyubx2", "pyubx2", "1.4.2", install=False)
    except ImportError as exc:
        pytest.skip(f"pyubx2 not installed here: {exc}")


def test_enu_of_a_point_north_and_up_of_the_origin():
    e, n, u = geo.llh_to_enu(45.0 + 1e-5, 7.0, 101.0, 45.0, 7.0, 100.0)
    assert (e, n, u) == pytest.approx((0.0, 1.111, 1.0), abs=2e-3)
    ev, nv, uv = geo.llh_to_enu_np(np.array([45.00001]), np.array([7.0]), np.array([101.0]), 45.0, 7.0, 100.0)
    assert (ev[0], nv[0], uv[0]) == pytest.approx((e, n, u))


def test_gga_checksum_and_hemispheres():
    s = geo.nmea_gga(-45.5, -7.25, 12.0)
    body, cs = s.strip()[1:].split("*")
    x = 0
    for c in body.encode():
        x ^= c
    assert int(cs, 16) == x and ",4530.000000,S,00715.000000,W," in body


def test_dechunker_takes_any_split():
    stream = b"5\r\nhello\r\n6\r\n world\r\n"
    for cut in range(1, len(stream)):
        d = Dechunker()
        assert d.feed(stream[:cut]) + d.feed(stream[cut:]) == b"hello world"


def test_rtcm_counter_reads_the_type_of_the_fake_casters_frames():
    from sim.tools.fake_caster import rtcm_frame
    c = RtcmCounter()
    data = b"junk" + rtcm_frame(1077) + rtcm_frame(1005, 19)
    c.feed(data[:11])
    c.feed(data[11:])
    assert c.frames == 2 and dict(c.types) == {1077: 1, 1005: 1}


def test_labels_and_precision_window():
    assert (sol_label(3, 2), sol_label(3, 0, 1), sol_label(0, 0)) == ("RTK fixed", "DGNSS", "no fix")
    w = StatsWindow()
    for k in range(100):
        a = 2 * math.pi * k / 100
        lat, lon = 45.0 + math.sin(a) * 1e-7, 7.0 + math.cos(a) * 1e-7 / math.cos(math.radians(45.0))
        w.add({"t": k, "lat": lat, "lon": lon, "h": 100.0, "carr": 2, "fix": 3, "fix_ok": True, "hacc": 14})
    st = w.compute()
    assert st["cep50"] == pytest.approx(0.0111, abs=2e-4) and st["fixed_pct"] == 100.0


def test_the_example_config_has_no_secrets_and_local_wins(tmp_path):
    cfg = app.load_config(None) if not (app.CONFIG_DIR / "gnss.local").is_file() else None
    if cfg:
        assert all(cfg["ntrip"][k] is None for k in ("host", "mount", "user", "password"))
    local = tmp_path / "x.local"
    local.write_text("ntrip: {host: localhost, mount: TEST}\nrate_hz: 10\n")
    cfg = app.load_config(local)
    assert (cfg["ntrip"]["host"], cfg["ntrip"]["port"], cfg["rate_hz"]) == ("localhost", 2101, 10)


def test_simulated_receiver_through_the_parser(tmp_path):
    pyubx2()
    from vehicles.common.gnss.receiver import Receiver
    from vehicles.common.gnss.sim import SimReceiver
    got = []
    stream = SimReceiver(lat=45.0628123, lon=7.6624456, rate_hz=10)
    rx = Receiver(stream, str(tmp_path), got.append)
    rx.start()
    try:
        for _ in range(100):
            if len(got) >= 5:
                break
            __import__("time").sleep(0.05)
    finally:
        stream.close()
        rx.stop()
    ep = got[-1]
    assert ep["source"] == "UBX-HP" and ep["fix_ok"] and ep["label"] == "3D"
    assert geo.llh_to_enu(ep["lat"], ep["lon"], ep["h"], 45.0628123, 7.6624456, ep["h"])[1] == pytest.approx(0, abs=8)
    assert (tmp_path / "raw.ubx").stat().st_size > 0


def test_timeline_times_states_and_losses():
    from vehicles.common.gnss.stats import Timeline
    tl = Timeline(t0=100.0)
    for t, ok, fix, carr in ((101, False, 0, 0), (102, True, 3, 0), (103, True, 3, 1), (104, True, 3, 2),
                             (105, True, 3, 1), (106, True, 3, 2), (166, True, 3, 2)):
        tl.add(t, ok, fix, carr)
    s = tl.summary()
    assert (s["ttff_s"], s["ttfloat_s"], s["ttfixed_s"], s["fixed_losses"]) == (2, 3, 4, 1)
    assert s["state_pct"]["fixed"] == pytest.approx(100 * 3 / 7)        # the 60 s silence counts as 2 s


def test_base_antenna_and_correction_age_reach_the_epoch():
    pyubx2()
    from pyubx2 import UBXReader
    from vehicles.common.gnss.receiver import Receiver
    from vehicles.common.gnss.sim import SimReceiver
    sim = SimReceiver()
    sim.close()
    sim.last_rtcm = __import__("time").time()
    got, rf, base = [], [], []
    rx = Receiver(None, on_epoch=got.append, on_base=base.append, on_rf=rf.append)
    for msg in (sim._relposned(1000), sim._mon_rf()):
        rx._on_msg(UBXReader.parse(msg.serialize()))
    assert base == [{"ref": 1, "length_m": 12345.0}]
    assert rf[0][1] == {"block": 1, "antenna": "OK", "power": "on", "jamming": "ok", "jam_ind": 10}
    rx._emit({"have_pvt": True, "fix": 3, "carr": 2, "diff": 1, "fix_ok": True, "corr_age": 2, "pvt_lat": 45.0,
              "pvt_lon": 7.0, "pvt_h": 1.0, "pvt_hmsl": 1.0, "hacc": 14, "vacc": 20})
    assert (got[0]["corr_age"], got[0]["base_m"]) == ("1-2", 12345.0)


def test_the_receiver_configuration_names_only_known_keys():
    pyubx2()
    import io
    from vehicles.common.gnss.receiver import configure_f9p
    for iface in ("usb", "uart1", "uart2"):
        out = io.BytesIO()
        configure_f9p(out, iface=iface)
        assert out.getvalue()[:2] == b"\xb5b"


def _local(tmp_path, port):
    f = tmp_path / "t.local"
    f.write_text(f"log_dir: {tmp_path / 'logs'}\nhttp: {{port: {port}}}\n")
    return str(f)


def test_a_busy_http_port_leaves_no_session_folder(tmp_path):
    pyubx2()
    import socket
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        s.listen()
        with pytest.raises(SystemExit, match="cannot open the dashboard"):
            app.main(["live", "--sim", "--config", _local(tmp_path, s.getsockname()[1])])
    assert not (tmp_path / "logs").exists()


def test_a_serial_port_already_open_is_refused(tmp_path):
    pyubx2()
    try:
        serial = require("serial", "pyserial", "3.5", install=False)
    except ImportError as exc:
        pytest.skip(f"pyserial not installed here: {exc}")
    import os
    master, slave = os.openpty()
    try:
        with serial.Serial(os.ttyname(slave), exclusive=True):
            with pytest.raises(SystemExit, match="cannot open /dev/"):
                app.main(["live", "--port", os.ttyname(slave), "--config", _local(tmp_path, 0)])
    finally:
        os.close(master)
        os.close(slave)
    assert not (tmp_path / "logs").exists()


def test_a_serial_port_on_another_machine_reads_writes_and_is_locked():
    """`sh -c` in place of ssh, a pty in place of the receiver."""
    import os
    import tty

    from vehicles.common.gnss.remote import RemoteSerialError, SshSerial
    master, slave = os.openpty()
    tty.setraw(slave)
    try:
        s = SshSerial(["sh", "-c"], os.ttyname(slave))
        try:
            os.write(master, b"\xb5b-from-receiver\n")
            assert s.readline() == b"\xb5b-from-receiver\n"
            s.write(b"rtcm")
            assert os.read(master, 4) == b"rtcm"
            with pytest.raises(RemoteSerialError, match="already being read"):
                SshSerial(["sh", "-c"], os.ttyname(slave))
        finally:
            s.close()
        assert not s.alive()
    finally:
        os.close(master)
        os.close(slave)


def test_no_gga_to_the_caster_without_a_fix():
    from vehicles.common.gnss.ntrip import NtripClient
    ep = {"lat": 0.0, "lon": 0.0, "fix_ok": False}
    c = NtripClient("localhost", 2101, "TEST", get_position=lambda: ep)
    assert c._gga() is None
    ep.update(lat=45.0, lon=7.0, fix_ok=True)
    assert c._gga().startswith("$GPGGA,")


def test_the_reconnect_delay_starts_again_after_a_session_that_delivered(monkeypatch):
    from vehicles.common.gnss import ntrip
    c = ntrip.NtripClient("localhost", 2101, "TEST")
    delivered = iter([0, 0, 0, 5, 0])                  # RTCM frames of each session
    waits = []

    def session():
        c.counter.frames += next(delivered)
        raise RuntimeError("closed")

    def sleep(s):
        waits.append(s)
        c.running = len(waits) < 5

    monkeypatch.setattr(c, "_session", session)
    monkeypatch.setattr(ntrip.time, "sleep", sleep)
    c.run()
    assert waits == [2, 4, 8, 2, 4]
