#!/usr/bin/env python3
"""Caster NTRIP finto per provare la catena senza internet né credenziali.

  python3 sim/tools/fake_caster.py --port 2102 [--v2]
  # deploy/hil/gnss/gnss.local: ntrip: {host: localhost, port: 2102, mount: TEST}
Manda frame RTCM3 validi (CRC24Q) con tipi 1005/1077/1087/1097/1127/1230 a 1 Hz
e stampa le GGA che riceve dal client.
"""
import argparse
import socket
import threading
import time


def crc24q(data):
    crc = 0
    for b in data:
        crc ^= b << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF


def rtcm_frame(msg_type, payload_len=40):
    payload = bytes([(msg_type >> 4) & 0xFF, (msg_type & 0x0F) << 4]) + bytes(payload_len - 2)
    head = bytes([0xD3, (payload_len >> 8) & 0x03, payload_len & 0xFF])
    body = head + payload
    c = crc24q(body)
    return body + bytes([(c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF])


def handle(conn, addr, v2, echo=print):
    req = conn.recv(4096).decode(errors="replace")
    first = req.split("\r\n")[0]
    echo(f"[{addr[0]}] {first}")
    mount = first.split()[1].lstrip("/") if len(first.split()) > 1 else ""
    if not mount:
        table = ("STR;TEST;Fake;RTCM 3.3;1005(10),1077(1),1087(1),1097(1),1127(1);2;GPS+GLO+GAL+BDS;"
                 "FAKE;ITA;45.06;7.66;1;0;gnss_lab;none;B;N;5000;\r\nENDSOURCETABLE\r\n")
        conn.sendall(b"SOURCETABLE 200 OK\r\nContent-Type: gnss/sourcetable\r\n\r\n" + table.encode())
        conn.close()
        return
    if v2:
        conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: gnss/data\r\nTransfer-Encoding: chunked\r\n\r\n")
    else:
        conn.sendall(b"ICY 200 OK\r\n")
    conn.settimeout(0.05)
    k = 0
    try:
        while True:
            types = [1077, 1087, 1097, 1127, 1230] + ([1005] if k % 10 == 0 else [])
            data = b"".join(rtcm_frame(t, 60 if t != 1005 else 19) for t in types)
            if v2:
                data = f"{len(data):X}\r\n".encode() + data + b"\r\n"
            conn.sendall(data)
            try:
                g = conn.recv(1024)
                if g:
                    echo(f"[{addr[0]}] GGA dal client: {g.decode(errors='replace').strip()}")
            except socket.timeout:
                pass
            k += 1
            time.sleep(1)
    except (BrokenPipeError, ConnectionResetError):
        echo(f"[{addr[0]}] client disconnesso")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=2102)
    ap.add_argument("--v2", action="store_true", help="risposta HTTP chunked (NTRIP 2.0)")
    a = ap.parse_args()
    s = socket.socket()
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("127.0.0.1", a.port))
    s.listen()
    print(f"caster finto su 127.0.0.1:{a.port} (v2={a.v2})")
    while True:
        c, addr = s.accept()
        threading.Thread(target=handle, args=(c, addr, a.v2), daemon=True).start()


if __name__ == "__main__":
    main()
