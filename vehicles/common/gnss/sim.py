"""Ricevitore F9P finto: emette UBX realistico per provare tutto senza hardware.

- senza correzioni: soluzione 3D con errore ~1 m che "vaga" lentamente
- quando riceve RTCM (scritti con write()): float dopo ~8 s, fixed dopo ~20 s
"""
import math
import random
import struct
import threading
import time

from pyubx2 import UBXMessage

from .geo import llh_to_ecef
from .ntrip import RtcmCounter

PROFILES = {  # sigma orizzontale [m], sigma verticale [m], tempo di correlazione [s], hAcc dichiarata [mm]
    "single": (0.9, 1.6, 60.0, 1400),
    "float": (0.12, 0.2, 20.0, 180),
    "fixed": (0.007, 0.012, 5.0, 14),
}


class SimReceiver:
    """Besides the positions it answers CFG-VALSET/VALGET, MON-VER and CFG-RST. For the tests: ``float_s`` and
    ``fixed_s`` shorten the convergence, ``silent_after_s`` stops all output, ``unplug_after_s`` makes reads fail
    like a pulled cable, ``false_fix`` = (restart number, metres east) gives that restart a wrong fixed."""

    def __init__(self, lat=45.0628, lon=7.6624, h=290.0, rate_hz=5, move=False, float_s=8.0, fixed_s=20.0,
                 silent_after_s=None, unplug_after_s=None, false_fix=None):
        self.float_s, self.fixed_s = float_s, fixed_s
        self.silent_after_s, self.unplug_after_s, self.false_fix = silent_after_s, unplug_after_s, false_fix
        self.started = time.time()
        self.restarts = 0
        self.config = {}                     # key id -> value bytes
        self.lat0, self.lon0, self.h0 = lat, lon, h
        self.rate = rate_hz
        self.move = move
        self.buf = bytearray()
        self.cv = threading.Condition()
        self.rtcm = RtcmCounter()
        self.last_rtcm = None
        self.rtcm_since = None
        self.err = [0.0, 0.0, 0.0]
        self.prev_mode = "single"
        self.sats = self._make_sats()
        self.running = True
        threading.Thread(target=self._loop, daemon=True, name="sim").start()

    # --- interfaccia tipo pyserial ---
    def _check_plug(self):
        if self.unplug_after_s is not None and time.time() - self.started > self.unplug_after_s:
            raise OSError("device disconnected (simulated)")

    def read(self, n=1):
        self._check_plug()
        with self.cv:
            while len(self.buf) < n and self.running:
                self.cv.wait(0.5)
                self._check_plug()
            out = bytes(self.buf[:n])
            del self.buf[:n]
            return out

    def readline(self):
        with self.cv:
            while b"\n" not in self.buf and self.running:
                self.cv.wait(0.5)
            i = self.buf.find(b"\n") + 1
            out = bytes(self.buf[:i])
            del self.buf[:i]
            return out

    def _command(self, data):
        cls, mid, payload = data[2], data[3], data[6:-2]
        if (cls, mid) == (0x06, 0x8A):                    # CFG-VALSET
            i = 4
            while i + 4 <= len(payload):
                key = int.from_bytes(payload[i:i + 4], "little")
                size = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}[(key >> 28) & 7]
                self.config[key] = payload[i + 4:i + 4 + size]
                i += 4 + size
            self._push(UBXMessage("ACK", "ACK-ACK", 0, clsID=0x06, msgID=0x8A).serialize())
        elif (cls, mid) == (0x06, 0x8B):                  # CFG-VALGET
            out = bytes([1, 0, 0, 0])
            for i in range(4, len(payload), 4):
                key = int.from_bytes(payload[i:i + 4], "little")
                size = {1: 1, 2: 1, 3: 2, 4: 4, 5: 8}[(key >> 28) & 7]
                out += payload[i:i + 4] + self.config.get(key, bytes(size))
            self._push(UBXMessage("CFG", "CFG-VALGET", 0, payload=out).serialize())
        elif (cls, mid) == (0x0A, 0x04):                  # MON-VER
            body = b"SIM HPG 1.32".ljust(30, b"\0") + b"00190000".ljust(10, b"\0") + b"MOD=ZED-F9P".ljust(30, b"\0")
            self._push(UBXMessage("MON", "MON-VER", 0, payload=body).serialize())
        elif (cls, mid) == (0x06, 0x04):                  # CFG-RST: ambiguities are lost, the configuration stays
            self.restarts += 1
            now = time.time()
            self.rtcm_since = now
            self.err = [random.gauss(0, 0.6), random.gauss(0, 0.6), random.gauss(0, 1.0)]
            self.prev_mode = "single"

    def write(self, data):
        if data[:2] == b"\xb5b":
            self._command(bytes(data))
            return len(data)
        before = dict(self.rtcm.types)
        self.rtcm.feed(bytes(data))
        if self.rtcm.frames:
            now = time.time()
            if self.last_rtcm is None or now - self.last_rtcm > 5:
                self.rtcm_since = now
            self.last_rtcm = now
            for t, c in self.rtcm.types.items():
                if c > before.get(t, 0):
                    self._push(UBXMessage("RXM", "RXM-RTCM", 0, version=2, msgUsed=2,
                                          refStation=1, msgType=t).serialize())
        return len(data)

    def close(self):
        self.running = False

    # --- generazione ---
    def _push(self, b):
        if self.silent_after_s is not None and time.time() - self.started > self.silent_after_s:
            return
        with self.cv:
            self.buf += b
            self.cv.notify_all()

    def _mode(self):
        if self.last_rtcm is None or time.time() - self.last_rtcm > 5:
            return "single"
        dt = time.time() - self.rtcm_since
        return "fixed" if dt > self.fixed_s else "float" if dt > self.float_s else "single"

    def _corrected(self):
        return self.last_rtcm is not None and time.time() - self.last_rtcm <= 5

    def _mon_rf(self):
        # one block per band: id, jamming state ok, antenna OK and powered, a quiet jamming indicator
        blocks = b"".join(struct.pack("<BBBBIIHHBbBbB3s", i, 1, 2, 1, 0, 0, 90, 5000, 10, 0, 0, 0, 0, bytes(3))
                          for i in (0, 1))
        return UBXMessage("MON", "MON-RF", 0, payload=struct.pack("<BBH", 0, 2, 0) + blocks)

    def _relposned(self, itow):
        ok = int(self._corrected())                       # a base 12.3 km away, once corrections arrive
        return UBXMessage("NAV", "NAV-RELPOSNED", 0, version=1, iTOW=itow, refStationID=ok,
                          relPosLength=1_234_500 * ok, relPosValid=ok, gnssFixOK=1)

    def _make_sats(self):
        rnd = random.Random(1)
        sats = []
        for g, n in (("GPS", 10), ("Galileo", 8), ("GLONASS", 7), ("BeiDou", 9)):
            for k in range(n):
                elev = rnd.randint(8, 85)
                sats.append([g, k + 1, elev, rnd.randint(0, 359), 22 + int(elev / 4) + rnd.randint(0, 8)])
        return sats

    def _loop(self):
        gid = {"GPS": 0, "Galileo": 2, "BeiDou": 3, "GLONASS": 6}
        dt = 1.0 / self.rate
        t0 = time.time()
        k = 0
        while self.running:
            mode = self._mode()
            sh, sv, tau, hacc = PROFILES[mode]
            if mode != self.prev_mode:   # cambio di soluzione: l'errore "salta" al nuovo livello
                k_h = sh / PROFILES[self.prev_mode][0]
                k_v = sv / PROFILES[self.prev_mode][1]
                self.err = [self.err[0] * k_h, self.err[1] * k_h, self.err[2] * k_v]
                self.prev_mode = mode
            a = math.exp(-dt / tau)
            q = math.sqrt(1 - a * a)
            self.err = [a * self.err[0] + q * random.gauss(0, sh / math.sqrt(2)),
                        a * self.err[1] + q * random.gauss(0, sh / math.sqrt(2)),
                        a * self.err[2] + q * random.gauss(0, sv)]
            e, n, u = self.err
            if self.false_fix and mode == "fixed" and self.restarts == self.false_fix[0]:
                e += self.false_fix[1]
            if self.move:  # cerchio di raggio 5 m in 60 s
                ang = 2 * math.pi * (time.time() - t0) / 60
                e += 5 * math.cos(ang)
                n += 5 * math.sin(ang)
            lat = self.lat0 + n / 111_132.0
            lon = self.lon0 + e / (111_320.0 * math.cos(math.radians(self.lat0)))
            h = self.h0 + u
            itow = int((time.time() % 604800) * 1000)
            carr = {"single": 0, "float": 1, "fixed": 2}[mode]
            nsv = 26 if mode == "single" else 30
            now = time.gmtime()
            pvt = UBXMessage("NAV", "NAV-PVT", 0, iTOW=itow, year=now.tm_year, month=now.tm_mon,
                             day=now.tm_mday, hour=now.tm_hour, min=now.tm_min, second=now.tm_sec,
                             validDate=1, validTime=1, fixType=3, gnssFixOk=1,
                             diffSoln=int(mode != "single"), carrSoln=carr, numSV=nsv,
                             lon=round(lon, 7), lat=round(lat, 7), height=int(h * 1000),
                             hMSL=int((h - 48.0) * 1000), hAcc=int(hacc * random.uniform(0.8, 1.2)),
                             vAcc=int(hacc * 1.6), pDOP=1.3,
                             lastCorrectionAge=2 if self._corrected() else 0)
            lat7, lon7 = round(lat, 7), round(lon, 7)
            hmm, hmsl = h * 1000, (h - 48.0) * 1000
            hp = UBXMessage("NAV", "NAV-HPPOSLLH", 0, iTOW=itow, lon=lon7, lat=lat7,
                            height=int(hmm), hMSL=int(hmsl),
                            _HPlon=round(lon - lon7, 9), _HPlat=round(lat - lat7, 9),
                            _HPheight=round(hmm - int(hmm), 1), _HPhMSL=round(hmsl - int(hmsl), 1),
                            hAcc=hacc * random.uniform(0.8, 1.2), vAcc=hacc * 1.6)
            self._push(pvt.serialize() + hp.serialize() + self._extras(itow, lat, lon, h, hacc, carr))
            if k % self.rate == 0:
                self._push(self._nav_sat(itow, gid, mode).serialize())
                self._push(self._mon_rf().serialize())
                self._push(self._relposned(itow).serialize())
                self._push(self._nav_sig(itow, gid, mode).serialize())
            k += 1
            time.sleep(max(0.0, t0 + k * dt - time.time()))

    def _nav_sat(self, itow, gid, mode):
        kw = {"iTOW": itow, "version": 1, "numSvs": len(self.sats)}
        for i, (g, sv, el, az, cno) in enumerate(self.sats, 1):
            s = f"{i:02d}"
            used = int(cno > 26 and (g != "GLONASS" or mode != "single"))
            kw.update({f"gnssId_{s}": gid[g], f"svId_{s}": sv, f"cno_{s}": cno + random.randint(-1, 1),
                       f"elev_{s}": el, f"azim_{s}": az, f"svUsed_{s}": used,
                       f"qualityInd_{s}": 7 if used else 4})
        return UBXMessage("NAV", "NAV-SAT", 0, **kw)

    def _extras(self, itow, lat, lon, h, hacc, carr):
        x, y, z = llh_to_ecef(lat, lon, h)
        var = (hacc / 1000) ** 2 / 2
        msgs = (UBXMessage("NAV", "NAV-HPPOSECEF", 0, iTOW=itow, ecefX=int(x * 100), ecefY=int(y * 100),
                           ecefZ=int(z * 100), pAcc=hacc * 1.9),
                UBXMessage("NAV", "NAV-COV", 0, iTOW=itow, posCovValid=1, posCovNN=var, posCovEE=var,
                           posCovDD=var * 2.5),
                UBXMessage("NAV", "NAV-DOP", 0, iTOW=itow, pDOP=1.3, hDOP=0.7, vDOP=1.1),
                UBXMessage("NAV", "NAV-STATUS", 0, iTOW=itow, gpsFix=3, gpsFixOk=1, carrSoln=carr))
        return b"".join(m.serialize() for m in msgs)

    def _nav_sig(self, itow, gid, mode):
        second = {"GPS": 3, "Galileo": 5, "GLONASS": 2, "BeiDou": 2}      # L2CL, E5bI, G2, B2I
        sigs = [(g, sv, sig, cno - 3 * k) for g, sv, _, _, cno in self.sats for k, sig in enumerate((0, second[g]))]
        kw = {"iTOW": itow, "version": 0, "numSigs": len(sigs)}
        for i, (g, sv, sig, cno) in enumerate(sigs, 1):
            s = f"{i:02d}"
            kw.update({f"gnssId_{s}": gid[g], f"svId_{s}": sv, f"sigId_{s}": sig, f"cno_{s}": cno,
                       f"prUsed_{s}": int(cno > 26), f"crUsed_{s}": int(cno > 26 and mode != "single")})
        return UBXMessage("NAV", "NAV-SIG", 0, **kw)
