"""Lettura del ricevitore: UBX (u-blox ZED-F9P) con fallback NMEA per moduli generici.

Il thread legge lo stream, salva i byte grezzi (.ubx, utile per RINEX/PPK),
raggruppa i messaggi per epoca e chiama i callback con un dizionario 'epoch'.
"""
import csv
import logging
import threading
import time

from pyubx2 import (NMEA_PROTOCOL, RTCM3_PROTOCOL, SET_LAYER_RAM, TXN_NONE,
                    UBX_PROTOCOL, UBXMessage, UBXReader)

from .stats import sol_label

log = logging.getLogger("receiver")

UBLOX_VID = 0x1546
GNSS_NAMES = {0: "GPS", 1: "SBAS", 2: "Galileo", 3: "BeiDou", 4: "IMES", 5: "QZSS", 6: "GLONASS", 7: "NavIC"}
CSV_FIELDS = ["t_unix", "itow_ms", "lat", "lon", "h_ell_m", "h_msl_m", "hacc_m", "vacc_m",
              "fix_type", "carr_soln", "diff_soln", "num_sv", "pdop", "source", "corr_age", "base_m", "fix_ok"]
# NAV-PVT lastCorrectionAge is a range code, in seconds (0 = not available); 12 and above = over 120 s
CORR_AGE = {1: "0-1", 2: "1-2", 3: "2-5", 4: "5-10", 5: "10-15", 6: "15-20", 7: "20-30", 8: "30-45",
            9: "45-60", 10: "60-90", 11: "90-120", 12: ">120"}
# MON-RF codes (u-blox F9 interface description)
ANTENNA_STATUS = {0: "init", 1: "unknown", 2: "OK", 3: "SHORT", 4: "OPEN"}
ANTENNA_POWER = {0: "off", 1: "on", 2: "unknown"}
JAMMING = {0: "unknown", 1: "ok", 2: "warning", 3: "critical"}


def find_port():
    """Cerca un ricevitore u-blox USB (VID 0x1546), altrimenti la prima ttyACM/ttyUSB."""
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    for p in ports:
        if p.vid == UBLOX_VID:
            return p.device
    for p in ports:
        if "ACM" in p.device or "USB" in p.device:
            return p.device
    return None


def configure_f9p(stream, iface="USB", rate_hz=5, raw=True):
    """Configura lo F9P solo in RAM (al riavvio torna com'era)."""
    i = iface.upper()
    cfg = [
        ("CFG_RATE_MEAS", int(1000 / rate_hz)),
        (f"CFG_MSGOUT_UBX_NAV_PVT_{i}", 1),
        (f"CFG_MSGOUT_UBX_NAV_HPPOSLLH_{i}", 1),
        (f"CFG_MSGOUT_UBX_NAV_SAT_{i}", max(1, rate_hz)),   # ~1 Hz
        (f"CFG_MSGOUT_UBX_RXM_RTCM_{i}", 1),                # stato delle correzioni in ingresso
        (f"CFG_MSGOUT_UBX_NAV_RELPOSNED_{i}", rate_hz),     # base and distance, ~1 Hz
        (f"CFG_MSGOUT_UBX_MON_RF_{i}", rate_hz),            # antenna and interference, ~1 Hz
        (f"CFG_MSGOUT_UBX_RXM_RAWX_{i}", 1 if raw else 0),  # osservabili grezzi (PPK)
        (f"CFG_MSGOUT_UBX_RXM_SFRBX_{i}", 1 if raw else 0), # effemeridi (PPK)
    ]
    port_key = "USB" if i == "USB" else i
    cfg += [(f"CFG_{port_key}INPROT_RTCM3X", 1), (f"CFG_{port_key}OUTPROT_NMEA", 0)]
    msg = UBXMessage.config_set(SET_LAYER_RAM, TXN_NONE, cfg)
    stream.write(msg.serialize())
    log.info("Configurazione F9P inviata (%s, %d Hz, raw=%s)", i, rate_hz, raw)


class Receiver(threading.Thread):
    def __init__(self, stream, log_dir=None, on_epoch=None, on_sats=None, on_rtcm_status=None,
                 on_base=None, on_rf=None):
        super().__init__(daemon=True, name="receiver")
        self.stream = stream
        self.wlock = threading.Lock()
        self.on_epoch = on_epoch or (lambda ep: None)
        self.on_sats = on_sats or (lambda s: None)
        self.on_rtcm_status = on_rtcm_status or (lambda m: None)
        self.on_base = on_base or (lambda b: None)
        self.on_rf = on_rf or (lambda blocks: None)
        self.base = None           # last NAV-RELPOSNED with a valid relative position
        self.running = True
        self.pending = {}          # iTOW -> dict parziale
        self.last_epoch = None
        self.n_epochs = 0
        self.ubx_seen = False
        self.raw_f = self.csv_f = self.csv_w = None
        if log_dir:
            self.raw_f = open(f"{log_dir}/raw.ubx", "wb")
            self.csv_f = open(f"{log_dir}/pos.csv", "w", newline="")
            self.csv_w = csv.DictWriter(self.csv_f, fieldnames=CSV_FIELDS)
            self.csv_w.writeheader()

    # --- scrittura verso il ricevitore (correzioni RTCM) ---
    def write(self, data: bytes):
        with self.wlock:
            self.stream.write(data)

    # --- loop principale ---
    def run(self):
        rdr = UBXReader(self.stream, protfilter=UBX_PROTOCOL | NMEA_PROTOCOL | RTCM3_PROTOCOL,
                        quitonerror=0)
        while self.running:
            try:
                raw, msg = rdr.read()
            except Exception as exc:          # stream rotto, byte spuri...
                log.debug("parse error: %s", exc)
                continue
            if raw is None:
                time.sleep(0.01)
                continue
            if self.raw_f and raw[:1] == b"\xb5":
                self.raw_f.write(raw)
            if msg is None:
                continue
            try:
                self._on_msg(msg)
            except Exception:
                log.exception("errore gestendo %s", getattr(msg, "identity", "?"))

    def stop(self):
        self.running = False
        if threading.current_thread() is not self:
            self.join(timeout=2)
        for f in (self.raw_f, self.csv_f):
            if f:
                f.flush()
                f.close()

    def _on_msg(self, msg):
        ident = msg.identity
        if ident == "NAV-PVT":
            p = self.pending.setdefault(msg.iTOW, {})
            p.update(itow=msg.iTOW, fix=msg.fixType, carr=msg.carrSoln, diff=msg.diffSoln,
                     fix_ok=bool(msg.gnssFixOk), nsv=msg.numSV, pdop=msg.pDOP,
                     pvt_lat=msg.lat, pvt_lon=msg.lon, pvt_h=msg.height / 1000,
                     pvt_hmsl=msg.hMSL / 1000, hacc=msg.hAcc, vacc=msg.vAcc,
                     speed=msg.gSpeed / 1000, corr_age=getattr(msg, "lastCorrectionAge", 0), have_pvt=True)
            self._flush(msg.iTOW)
        elif ident == "NAV-HPPOSLLH":
            if getattr(msg, "invalidLlh", 0):
                return
            lat, lon, h, hmsl = msg.lat, msg.lon, msg.height, msg.hMSL
            # pyubx2 >= 1.2 somma già le parti Hp; versioni vecchie no
            if hasattr(msg, "latHp"):
                lat += msg.latHp
                lon += msg.lonHp
                h += msg.heightHp
                hmsl += msg.hMSLHp
            p = self.pending.setdefault(msg.iTOW, {})
            p.update(hp_lat=lat, hp_lon=lon, hp_h=h / 1000, hp_hmsl=hmsl / 1000,
                     hp_hacc=msg.hAcc, hp_vacc=msg.vAcc, have_hp=True)
            self._flush(msg.iTOW)
        elif ident == "NAV-SAT":
            sats = []
            for k in range(1, msg.numSvs + 1):
                g = getattr(msg, f"gnssId_{k:02d}")
                sats.append({
                    "gnss": GNSS_NAMES.get(g, g) if isinstance(g, int) else str(g),
                    "sv": getattr(msg, f"svId_{k:02d}"),
                    "cno": getattr(msg, f"cno_{k:02d}"),
                    "elev": getattr(msg, f"elev_{k:02d}"),
                    "azim": getattr(msg, f"azim_{k:02d}"),
                    "used": bool(getattr(msg, f"svUsed_{k:02d}", 0)),
                })
            self.on_sats(sats)
        elif ident == "NAV-RELPOSNED":
            # relPosLength is in cm (pyubx2 adds the high precision part)
            self.base = ({"ref": msg.refStationID, "length_m": msg.relPosLength / 100}
                         if msg.relPosValid else None)
            self.on_base(self.base)
        elif ident == "MON-RF":
            blocks = []
            for k in range(1, msg.nBlocks + 1):
                get = lambda name: getattr(msg, f"{name}_{k:02d}")
                blocks.append({"block": get("blockId"),
                               "antenna": ANTENNA_STATUS.get(get("antStatus"), str(get("antStatus"))),
                               "power": ANTENNA_POWER.get(get("antPower"), str(get("antPower"))),
                               "jamming": JAMMING.get(get("jammingState"), str(get("jammingState"))),
                               "jam_ind": get("jamInd")})
            self.on_rf(blocks)
        elif ident == "RXM-RTCM":
            self.on_rtcm_status({"type": msg.msgType, "crc_failed": bool(msg.crcFailed),
                                 "used": getattr(msg, "msgUsed", None), "ref": msg.refStation})
        elif getattr(msg, "msgID", None) == "GGA" and not self.ubx_seen:  # fallback NMEA (es. LC29H)
            self._nmea_gga(msg)
        if ident.startswith("NAV-"):
            self.ubx_seen = True

    def _flush(self, itow):
        p = self.pending.get(itow)
        if p and p.get("have_pvt") and p.get("have_hp"):
            self._emit(self.pending.pop(itow))
        # epoche vecchie rimaste a metà (es. HPPOSLLH disabilitato): emetti con NAV-PVT
        for k in [k for k in self.pending if k < itow]:
            q = self.pending.pop(k)
            if q.get("have_pvt"):
                self._emit(q)

    def _emit(self, p):
        hp = p.get("have_hp")
        ep = {
            "t": time.time(), "itow": p.get("itow"),
            "lat": p["hp_lat"] if hp else p["pvt_lat"],
            "lon": p["hp_lon"] if hp else p["pvt_lon"],
            "h": p["hp_h"] if hp else p["pvt_h"],
            "hmsl": p["hp_hmsl"] if hp else p["pvt_hmsl"],
            "hacc": p["hp_hacc"] if hp else p["hacc"],      # mm
            "vacc": p["hp_vacc"] if hp else p["vacc"],
            "fix": p.get("fix"), "carr": p.get("carr", 0), "diff": p.get("diff", 0),
            "fix_ok": p.get("fix_ok", False), "nsv": p.get("nsv"), "pdop": p.get("pdop"),
            "speed": p.get("speed"), "source": "UBX-HP" if hp else "UBX-PVT",
            "corr_age": CORR_AGE.get(min(p.get("corr_age") or 0, 12)),
            "base_m": self.base["length_m"] if self.base else None,
        }
        ep["label"] = sol_label(ep["fix"], ep["carr"], ep["diff"])
        self._publish(ep)

    def _nmea_gga(self, m):
        q = int(m.quality or 0)
        if not m.lat and not m.lon:
            return
        ep = {
            "t": time.time(), "itow": None, "lat": m.lat, "lon": m.lon,
            "h": (m.alt or 0) + (m.sep or 0), "hmsl": m.alt or 0,
            "hacc": None, "vacc": None,
            "fix": 3 if q > 0 else 0, "carr": {4: 2, 5: 1}.get(q, 0), "diff": int(q == 2),
            "fix_ok": q > 0, "nsv": m.numSV, "pdop": m.HDOP, "speed": None, "source": "NMEA-GGA",
            "corr_age": None, "base_m": None,
        }
        ep["label"] = sol_label(ep["fix"], ep["carr"], ep["diff"])
        self._publish(ep)

    def _publish(self, ep):
        self.last_epoch = ep
        self.n_epochs += 1
        if self.csv_w:
            self.csv_w.writerow({
                "t_unix": f"{ep['t']:.3f}", "itow_ms": ep["itow"],
                "lat": f"{ep['lat']:.10f}", "lon": f"{ep['lon']:.10f}",
                "h_ell_m": f"{ep['h']:.4f}", "h_msl_m": f"{ep['hmsl']:.4f}",
                "hacc_m": "" if ep["hacc"] is None else f"{ep['hacc'] / 1000:.4f}",
                "vacc_m": "" if ep["vacc"] is None else f"{ep['vacc'] / 1000:.4f}",
                "fix_type": ep["fix"], "carr_soln": ep["carr"], "diff_soln": ep["diff"],
                "num_sv": ep["nsv"], "pdop": ep["pdop"], "source": ep["source"],
                "corr_age": ep["corr_age"] or "",
                "base_m": "" if ep["base_m"] is None else f"{ep['base_m']:.2f}",
                "fix_ok": int(ep["fix_ok"]),
            })
            if self.n_epochs % 20 == 0:
                self.csv_f.flush()
                self.raw_f.flush()
        self.on_epoch(ep)
