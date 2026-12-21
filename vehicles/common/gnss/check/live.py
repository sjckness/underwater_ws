"""The open receiver of a test: port, configuration, NTRIP, the watchdog and the status line."""
from __future__ import annotations

import logging
import os
import sys
import threading
import time
from pathlib import Path

log = logging.getLogger("gnss.check")


class TestError(RuntimeError):
    """The test cannot go on; the message says what to do."""


def holders(device: str, proc: str = "/proc") -> list[tuple[int, str]]:
    """The processes (other than this one) that have ``device`` open, as (pid, command line). Only those of our
    own user are visible without root."""
    target = os.path.realpath(device)
    found = []
    for d in Path(proc).iterdir():
        if not d.name.isdigit() or int(d.name) == os.getpid():
            continue
        try:
            if any(os.path.realpath(fd) == target for fd in (d / "fd").iterdir()):
                cmd = (d / "cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace").strip()
                found.append((int(d.name), cmd[:200]))
        except OSError:
            continue
    return found


def open_port(port: str | None, baud: int):
    """The receiver's serial port, for us alone. Nobody else's process is ever stopped."""
    from uw.deps import require

    from ..receiver import find_port
    serial = require("serial", "pyserial", "3.5")
    device = port or find_port()
    if not device:
        raise TestError("nessun ricevitore: collega il F9P (USB), controlla il cavo e che l'utente sia nel gruppo "
                        "'dialout'; oppure indica --port")
    busy = holders(device)
    if busy:
        who = "; ".join(f"PID {pid}: {cmd}" for pid, cmd in busy)
        raise TestError(f"{device} è già aperta da {who}. Chiudi quel programma e riprova.")
    try:
        return serial.Serial(device, baud, timeout=1, exclusive=True), device
    except (serial.SerialException, OSError) as exc:
        raise TestError(f"non posso aprire {device}: {exc} (gruppo 'dialout'? porta usata da un altro utente?)")


class Live:
    """One receiver, recording into ``session``. ``wait`` is where all the time of a test passes: it is what
    stops the test when the data stops."""

    def __init__(self, stream, session, cfg: dict, check: dict, port_name: str, out=None):
        from ..receiver import Receiver
        self.cfg, self.check, self.session, self.port_name = cfg, check, session, port_name
        self.out = out or sys.stderr
        self.signals = {}            # (gnssId, svId) -> {sigId: cno}, from the last NAV-SIG
        self.sats, self.rf, self.base = [], [], None
        self.rtcm_used = self.rtcm_seen = 0
        self.last_used = None
        self.utc_error = None
        self.ntrip = None
        self.phase = ""
        self.lock = threading.Lock()
        self.rx = Receiver(stream, str(session.dir), on_sats=lambda s: setattr(self, "sats", s),
                           on_rf=lambda b: setattr(self, "rf", b), on_base=lambda b: setattr(self, "base", b),
                           on_message=self._on_message)
        session.receiver = self.rx
        self.stream = stream
        self.rx.start()
        self._printed = 0.0
        self._started = time.time()

    def _on_message(self, m):
        if m.identity == "NAV-SIG":
            sigs = {}
            for k in range(1, m.numSigs + 1):
                g = lambda name: getattr(m, f"{name}_{k:02d}")
                if g("cno") > 0:
                    sigs.setdefault((g("gnssId"), g("svId")), {})[g("sigId")] = g("cno")
            self.signals = sigs
        elif m.identity == "RXM-RTCM":
            self.rtcm_seen += 1
            if getattr(m, "msgUsed", 0) == 2 and not m.crcFailed:
                self.rtcm_used += 1
                self.last_used = time.time()
        elif m.identity == "NAV-PVT" and getattr(m, "validTime", 0) and getattr(m, "fullyResolved", 0):
            import calendar
            gps = calendar.timegm((m.year, m.month, m.day, m.hour, m.min, m.second))
            self.utc_error = time.time() - gps

    # --- configuration ---
    def settings(self):
        from ..receiver import f9p_settings
        return f9p_settings(self.cfg["iface"], self.cfg["rate_hz"], raw=True)

    def configure(self) -> dict:
        """RAM only, then read back and compared."""
        cfg = self.settings()
        for attempt in range(3):
            if self.rx.valset(cfg):
                break
        else:
            raise TestError("il ricevitore non conferma la configurazione (nessun ACK): è un F9P? porta giusta "
                            f"(iface={self.cfg['iface']})?")
        self.verify_config()
        return dict(cfg)

    def verify_config(self) -> None:
        cfg = self.settings()
        got = self.rx.valget([k for k, _ in cfg]) or self.rx.valget([k for k, _ in cfg])
        if got is None:
            raise TestError("il ricevitore non risponde alla rilettura della configurazione (CFG-VALGET)")
        wrong = {k: got[k] for k, v in cfg if got[k] != v}
        if wrong:
            raise TestError(f"la configurazione riletta non è quella inviata: {wrong}")

    # --- corrections ---
    def ntrip_start(self, mount: str | None = None) -> None:
        from ..ntrip import NtripClient
        nc = self.cfg["ntrip"]
        if not (nc.get("host") and (mount or nc.get("mount"))):
            raise TestError("mancano ntrip.host o ntrip.mount in deploy/hil/gnss/gnss.local")
        self.ntrip = NtripClient(nc["host"], nc.get("port", 2101), mount or nc["mount"], nc.get("user"),
                                 nc.get("password"), write=self.rx.write, get_position=lambda: self.rx.last_epoch,
                                 gga_interval=nc.get("gga_interval", 10), v2=nc.get("v2", False),
                                 on_data=self.session.rtcm)
        self.ntrip.start()

    def ntrip_stop(self) -> None:
        if self.ntrip:
            self.ntrip.stop()
            self.ntrip.join(timeout=3)
            self.ntrip = None

    # --- waiting ---
    @property
    def epoch(self) -> dict | None:
        return self.rx.last_epoch

    def carr(self) -> int | None:
        ep = self.epoch
        return ep["carr"] if ep and ep.get("fix_ok") else None

    def alive(self) -> None:
        if self.rx.error:
            raise TestError(f"ricevitore scollegato o porta in errore: {self.rx.error}")
        silent = self.check["no_data_s"]
        last = self.rx.last_valid or self._started
        if time.time() - last > silent:
            raise TestError(f"nessun dato valido da {silent:.0f} s: cavo, alimentazione, porta {self.port_name} e "
                            "iface del ricevitore")

    def wait(self, seconds: float, until=None, label: str = "") -> bool:
        """Sit for ``seconds``, or until ``until()`` is true (then True). Raises when the receiver goes silent."""
        end = time.time() + seconds
        while True:
            self.alive()
            if until is not None and until():
                return True
            now = time.time()
            if now >= end:
                return False
            if now - self._printed >= 1.0:
                self._printed = now
                self.status(label or self.phase, end - now)
            time.sleep(min(0.1, max(0.0, end - now)))

    def status(self, label: str, left: float) -> None:
        ep = self.epoch or {}
        hacc = ep.get("hacc")
        nt = self.ntrip.info()["status"] if self.ntrip else "spento"
        line = (f"{label} | {int(left) // 60}:{int(left) % 60:02d} | {ep.get('label', 'nessun dato')} | "
                f"sat {ep.get('nsv', '-')} | corr {ep.get('corr_age') or '-'} s | "
                f"hAcc {'-' if hacc is None or not ep.get('fix_ok') else f'{hacc / 1000:.3f} m'} | NTRIP {nt}")
        tty = getattr(self.out, "isatty", lambda: False)()
        print(("\r\033[K" if tty else "") + line, end="" if tty else "\n", file=self.out, flush=True)

    def close(self) -> None:
        self.ntrip_stop()
        self.rx.stop()
        try:
            self.stream.close()
        except OSError:
            pass
