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

from .ntrip import RtcmCounter

PROFILES = {  # sigma orizzontale [m], sigma verticale [m], tempo di correlazione [s], hAcc dichiarata [mm]
    "single": (0.9, 1.6, 60.0, 1400),
    "float": (0.12, 0.2, 20.0, 180),
    "fixed": (0.007, 0.012, 5.0, 14),
}


class SimReceiver:
    def __init__(self, lat=45.0628, lon=7.6624, h=290.0, rate_hz=5, move=False):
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
    def read(self, n=1):
        with self.cv:
            while len(self.buf) < n and self.running:
                self.cv.wait(0.5)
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

    def write(self, data):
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
        with self.cv:
            self.buf += b
            self.cv.notify_all()

    def _mode(self):
        if self.last_rtcm is None or time.time() - self.last_rtcm > 5:
            return "single"
        dt = time.time() - self.rtcm_since
        return "fixed" if dt > 20 else "float" if dt > 8 else "single"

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
            self._push(pvt.serialize() + hp.serialize())
            if k % self.rate == 0:
                self._push(self._nav_sat(itow, gid, mode).serialize())
                self._push(self._mon_rf().serialize())
                self._push(self._relposned(itow).serialize())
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
