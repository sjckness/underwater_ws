"""Client NTRIP minimale (v1 e v2 con chunked), senza dipendenze.

Riceve RTCM3 dal caster e li gira al ricevitore; se richiesto manda la GGA
(necessaria per i mountpoint di rete / VRS / nearest).
"""
import base64
import logging
import socket
import threading
import time
from collections import Counter

from .geo import nmea_gga

log = logging.getLogger("ntrip")
UA = "NTRIP gnss_lab/0.1"


def _request(host, port, mount, user=None, password=None, v2=False):
    lines = [f"GET /{mount} HTTP/1.{1 if v2 else 0}", f"User-Agent: {UA}"]
    if v2:
        lines += [f"Host: {host}:{port}", "Ntrip-Version: Ntrip/2.0"]
    if user:
        tok = base64.b64encode(f"{user}:{password or ''}".encode()).decode()
        lines.append(f"Authorization: Basic {tok}")
    return ("\r\n".join(lines) + "\r\n\r\n").encode()


def _read_header(sock):
    buf = b""
    while b"\r\n\r\n" not in buf and not buf.startswith(b"ICY 200"):
        chunk = sock.recv(1024)
        if not chunk:
            break
        buf += chunk
        if len(buf) > 16384:
            break
    if buf.startswith(b"ICY 200"):
        head, _, rest = buf.partition(b"\r\n")
        return head.decode(errors="replace"), {}, rest
    head, _, rest = buf.partition(b"\r\n\r\n")
    lines = head.decode(errors="replace").split("\r\n")
    headers = {}
    for l in lines[1:]:
        if ":" in l:
            k, v = l.split(":", 1)
            headers[k.strip().lower()] = v.strip()
    return lines[0] if lines else "", headers, rest


def sourcetable(host, port=2101, user=None, password=None, timeout=10):
    """Restituisce le righe STR del sourcetable (elenco mountpoint)."""
    with socket.create_connection((host, port), timeout=timeout) as s:
        s.sendall(_request(host, port, "", user, password))
        data = b""
        while True:
            try:
                c = s.recv(4096)
            except socket.timeout:
                break
            if not c:
                break
            data += c
            if b"ENDSOURCETABLE" in data:
                break
    txt = data.decode(errors="replace")
    return [l for l in txt.splitlines() if l.startswith("STR;")]


class Dechunker:
    """Decodifica Transfer-Encoding: chunked in streaming."""

    def __init__(self):
        self.buf = b""
        self.left = 0

    def feed(self, data):
        self.buf += data
        out = b""
        while True:
            if self.left > 0:
                take = self.buf[:self.left]
                out += take
                self.buf = self.buf[len(take):]
                self.left -= len(take)
                if self.left > 0:
                    return out
                self.left = -2          # da saltare: CRLF dopo il chunk
            if self.left < 0:
                if len(self.buf) < 2:
                    return out
                self.buf = self.buf[2:]
                self.left = 0
            line, sep, rest = self.buf.partition(b"\r\n")
            if not sep:
                return out
            try:
                self.left = int(line.split(b";")[0], 16)
            except ValueError:
                self.left = 0
            self.buf = rest
            if self.left == 0:
                return out


class RtcmCounter:
    """Conta i messaggi RTCM3 (tipo dal header del frame) senza decodificarli."""

    def __init__(self):
        self.buf = b""
        self.types = Counter()
        self.frames = 0

    def feed(self, data):
        self.buf += data
        while True:
            i = self.buf.find(b"\xd3")
            if i < 0:
                self.buf = b""
                return
            self.buf = self.buf[i:]
            if len(self.buf) < 6:
                return
            length = ((self.buf[1] & 0x03) << 8) | self.buf[2]
            if len(self.buf) < length + 6:
                return
            mtype = (self.buf[3] << 4) | (self.buf[4] >> 4)
            self.types[mtype] += 1
            self.frames += 1
            self.buf = self.buf[length + 6:]


class NtripClient(threading.Thread):
    def __init__(self, host, port, mount, user=None, password=None, write=None,
                 get_position=None, gga_interval=10, v2=False, on_data=None):
        super().__init__(daemon=True, name="ntrip")
        self.host, self.port, self.mount = host, int(port), mount
        self.user, self.password, self.v2 = user, password, v2
        self.write = write or (lambda b: None)
        self.on_data = on_data or (lambda b: None)
        self.get_position = get_position or (lambda: None)
        self.gga_interval = gga_interval
        self.running = True
        self.connected = False
        self.status = "init"
        self.bytes = 0
        self.last_rx = None
        self.counter = RtcmCounter()

    def info(self):
        return {
            "host": self.host, "mount": self.mount, "connected": self.connected,
            "status": self.status, "bytes": self.bytes,
            "age_s": None if self.last_rx is None else round(time.time() - self.last_rx, 1),
            "frames": self.counter.frames,
            "types": dict(sorted(self.counter.types.items())),
        }

    def _gga(self):
        ep = self.get_position()
        if not ep or ep.get("lat") is None or not ep.get("fix_ok", True):
            return None          # without a fix the receiver reports 0, 0: a VRS must not get that
        q = 4 if ep.get("carr") == 2 else 5 if ep.get("carr") == 1 else 1
        return nmea_gga(ep["lat"], ep["lon"], ep.get("hmsl") or 0, ep.get("nsv") or 12, q)

    def run(self):
        backoff = 2
        while self.running:
            frames = self.counter.frames
            try:
                self._session()
                backoff = 2
            except Exception as exc:
                if self.counter.frames > frames:       # it was delivering corrections: reconnect at once
                    backoff = 2
                self.status = f"errore: {exc}"
                log.warning("NTRIP: %s (riprovo tra %ds)", exc, backoff)
            self.connected = False
            if not self.running:
                break
            time.sleep(backoff)
            backoff = min(backoff * 2, 60)

    def _session(self):
        self.status = "connessione..."
        with socket.create_connection((self.host, self.port), timeout=15) as s:
            s.sendall(_request(self.host, self.port, self.mount, self.user, self.password, self.v2))
            status, headers, rest = _read_header(s)
            if "401" in status:
                raise RuntimeError("il caster rifiuta utente o password (401): controlla gnss.local")
            if "200" not in status:
                raise RuntimeError(f"risposta caster: {status!r}")
            if "gnss/sourcetable" in headers.get("content-type", "") or status.startswith("SOURCETABLE"):
                raise RuntimeError(f"mountpoint '{self.mount}' non trovato (il caster ha mandato il sourcetable)")
            chunked = headers.get("transfer-encoding", "").lower() == "chunked"
            dech = Dechunker() if chunked else None
            self.connected, self.status = True, "connesso"
            log.info("NTRIP connesso a %s:%s/%s (%s)", self.host, self.port, self.mount, status)
            s.settimeout(1.0)
            last_gga, last_data = 0.0, time.time()
            pending = rest
            while self.running:
                if self.gga_interval and time.time() - last_gga > self.gga_interval:
                    g = self._gga()
                    if g:
                        s.sendall(g.encode())
                        last_gga = time.time()
                if pending:
                    data = dech.feed(pending) if dech else pending
                    pending = b""
                    if data:
                        self.bytes += len(data)
                        self.last_rx = last_data = time.time()
                        self.counter.feed(data)
                        self.on_data(data)
                        self.write(data)
                try:
                    pending = s.recv(4096)
                    if not pending:
                        raise RuntimeError("connessione chiusa dal caster")
                except socket.timeout:
                    if time.time() - last_data > 30:
                        raise RuntimeError("nessun dato da 30 s")

    def stop(self):
        self.running = False
