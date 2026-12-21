"""The checks before any test. Each result says what was found and, when it is not fine, what to do."""
from __future__ import annotations

import os
import shutil
import statistics
import subprocess
from pathlib import Path

from ..ntrip import sourcetable
from .live import Live, TestError
from .signals import GNSS, dual_band


class Doctor:
    def __init__(self, live: Live, check: dict, out=None):
        self.live, self.c, self.out = live, check["doctor"], out or live.out
        self.results = []

    def add(self, name, status, detail, fix=""):
        self.results.append({"name": name, "status": status, "detail": detail, "fix": "" if status == "ok" else fix})
        mark = {"ok": " OK ", "warn": "ATT.", "fail": " NO "}[status]
        print(f"\r\033[K" if getattr(self.out, "isatty", lambda: False)() else "", end="", file=self.out)
        print(f"[{mark}] {name}: {detail}" + (f"\n       -> {fix}" if status != "ok" and fix else ""),
              file=self.out, flush=True)

    @property
    def ok(self) -> bool:
        return not any(r["status"] == "fail" for r in self.results)

    # --- this computer ---
    def computer(self, log_dir: Path):
        free = shutil.disk_usage(log_dir).free / 1e9
        self.add("disco", "ok" if free >= self.c["disk_free_gb"] else "fail", f"{free:.0f} GB liberi in {log_dir}",
                 "libera spazio o cambia log_dir")
        try:
            sync = subprocess.run(["timedatectl", "show", "-p", "NTPSynchronized", "--value"], capture_output=True,
                                  text=True, timeout=5).stdout.strip()
        except (OSError, subprocess.TimeoutExpired):
            sync = ""
        self.add("orologio del PC", "ok" if sync == "yes" else "warn",
                 "sincronizzato (NTP)" if sync == "yes" else "non risulta sincronizzato",
                 "collega il PC alla rete; l'ora GNSS viene confrontata più avanti")
        bats = list(Path("/sys/class/power_supply").glob("BAT*"))
        mains = any((p / "online").read_text().strip() == "1"
                    for p in Path("/sys/class/power_supply").glob("A*") if (p / "online").is_file())
        if bats and (bats[0] / "capacity").is_file():
            pct = int((bats[0] / "capacity").read_text())
            good = mains or pct >= self.c["battery_min_pct"]
            self.add("batteria", "ok" if good else "fail", f"{pct} %{', alimentato' if mains else ''}",
                     "attacca l'alimentatore o ricarica")
        else:
            self.add("batteria", "ok", "nessuna batteria: alimentazione di rete")
        inhibited = os.environ.get("UW_GNSS_INHIBIT") == "1"
        self.add("sospensione", "ok" if inhibited else "warn", "bloccata" if inhibited else "non bloccata",
                 "lancia con ./gnss_check.sh (usa systemd-inhibit) o disattiva la sospensione")

    # --- the receiver ---
    def receiver(self) -> dict:
        live = self.live
        got = {}
        try:
            got["config"] = live.configure()
            self.add("porta e F9P", "ok", f"{live.port_name} risponde, configurazione in RAM confermata")
        except TestError as exc:
            self.add("porta e F9P", "fail", str(exc), "controlla cavo, porta e iface")
            return got
        ver = live.rx.mon_ver()
        got["firmware"] = ver
        self.add("firmware", "ok" if ver else "warn",
                 f"{ver['sw']} | {' | '.join(ver['extensions'])}" if ver else "MON-VER senza risposta")
        live.wait(live.check["no_data_s"], until=lambda: live.epoch is not None, label="doctor: dati")
        if not live.epoch:
            self.add("dati UBX", "fail", "nessuna epoca ricevuta", "riavvia il ricevitore (stacca l'USB)")
            return got
        self.add("dati UBX", "ok", "messaggi validi in arrivo")

        live.wait(5, until=lambda: bool(live.rf), label="doctor: antenna")
        status = [b["antenna"] for b in live.rf]
        jam = [b["jamming"] for b in live.rf]
        if not live.rf:
            self.add("antenna", "warn", "nessun MON-RF")
        elif {"SHORT", "OPEN"} & set(status):
            self.add("antenna", "fail", f"stato {status}", "controlla il connettore SMA e il cavo dell'antenna")
        else:
            self.add("antenna", "ok" if set(status) == {"OK"} else "warn",
                     f"stato {status}" + (" (il supervisore non la rileva su ogni scheda)" if "unknown" in status
                                          else ""), "controlla a vista connettore e cavo")
            bad = "critical" if "critical" in jam else "warning" if "warning" in jam else None
            self.add("disturbi", "fail" if bad == "critical" else "warn" if bad else "ok", f"{jam}",
                     "allontanati da radio, hotspot, USB 3 e alimentatori")

        live.wait(self.c["fix_timeout_s"], until=lambda: bool(live.epoch and live.epoch["fix_ok"]),
                  label="doctor: primo fix")
        ep = live.epoch
        if not ep or not ep["fix_ok"]:
            best = max((s["cno"] for s in live.sats), default=0)
            self.add("fix", "fail", f"nessun fix in {self.c['fix_timeout_s']} s ({len(live.sats)} satelliti visti, "
                     f"C/N0 massimo {best} dB-Hz)", "porta l'antenna a cielo aperto, lontano da muri; controlla il cavo")
            return got
        self.add("satelliti", "ok" if ep["nsv"] >= self.c["min_sats"] else "warn", f"{ep['nsv']} usati",
                 "serve più cielo libero")
        live.wait(3, label="doctor: segnali")
        total, both, cno = dual_band(live.signals)
        got["signals"] = {"satellites": total, "dual_band": both,
                          "cno_median": {f"{GNSS.get(g, g)} {b}": statistics.median(v) for (g, b), v in cno.items()}}
        detail = f"{both} satelliti su {total} con due bande; C/N0 mediano: " + ", ".join(
            f"{k} {v:.0f}" for k, v in sorted(got["signals"]["cno_median"].items()))
        status = ("fail" if both < self.c["dual_band_min"] else
                  "warn" if both < self.c["dual_band_warn"] else "ok")
        self.add("doppia banda", status, detail,
                 "il F9P vuole L1 e L2/E5b: controlla che l'antenna copra L2 (non solo L5) e che veda il cielo")
        if live.utc_error is not None:
            err = abs(live.utc_error)
            self.add("ora GNSS", "ok" if err <= self.c["clock_max_error_s"] else "warn", f"PC - GNSS {err:.1f} s",
                     "sincronizza l'orologio del PC")
        return got

    # --- corrections ---
    def corrections(self, mount: str) -> dict:
        live, nc = self.live, self.live.cfg["ntrip"]
        got = {}
        if not (nc.get("host") and mount):
            self.add("caster", "fail", "mancano host o mountpoint", "compila deploy/hil/gnss/gnss.local "
                     "(vedi gnss.example)")
            return got
        try:
            table = sourcetable(nc["host"], nc.get("port", 2101), nc.get("user"), nc.get("password"))
        except OSError as exc:
            self.add("caster", "fail", f"non raggiungibile: {exc}", "controlla la rete (hotspot), host e porta")
            return got
        mounts = [line.split(";")[1] for line in table]
        if mount not in mounts:
            self.add("caster", "fail", f"il mountpoint '{mount}' non c'è; disponibili: {', '.join(mounts) or 'nessuno'}",
                     "correggi ntrip.mount (python -m uw gnss mounts)")
            return got
        self.add("caster", "ok", f"raggiungibile, mountpoint {mount}")
        if live.ntrip is None:
            live.ntrip_start(mount)
        live.wait(self.c["rtcm_timeout_s"], until=lambda: live.ntrip.bytes > 0 or "401" in live.ntrip.status,
                  label="doctor: correzioni")
        if not live.ntrip.bytes:
            self.add("RTCM in arrivo", "fail", live.session.clean(live.ntrip.status),
                     "controlla utente e password in gnss.local; con un mountpoint di rete serve il fix (GGA)")
            return got
        self.add("RTCM in arrivo", "ok", f"{live.ntrip.bytes} byte")
        used0 = live.rtcm_used
        live.wait(self.c["rtcm_timeout_s"], until=lambda: live.rtcm_used > used0, label="doctor: RXM-RTCM")
        self.add("RTCM accettato", "ok" if live.rtcm_used > used0 else "fail",
                 f"{live.rtcm_used} messaggi usati dal ricevitore su {live.rtcm_seen}",
                 "le correzioni non sono compatibili: prova un altro mountpoint")
        live.wait(10, until=lambda: bool(live.base), label="doctor: base")
        if live.base:
            km = live.base["length_m"] / 1000
            got["base"] = {"id": live.base["ref"], "distance_m": live.base["length_m"]}
            virtual = " (mountpoint di rete: può essere la stazione virtuale)" if mount != "NRT" else ""
            self.add("base", "ok" if km <= self.c["base_warn_km"] else "warn", f"a {km:.2f} km{virtual}",
                     "base lontana: il fixed sarà più lento e l'errore cresce di 1 ppm")
        else:
            self.add("base", "warn", "distanza non ancora disponibile")
        return got
