#!/usr/bin/env python3
"""UDP relay between ArduSub SITL's JSON backend and a physics server on another host (docs/HIL_PI.md).

BlueOS 1.4.7 starts SITL with ``--model JSON`` and no address, so ArduSub sends its servo packets to 127.0.0.1:9002
and waits for the reply on the same socket (libraries/SITL/SIM_JSON.cpp). This relay runs next to it, in our
extension on the Pi (host network), and forwards them to the physics on linus; each reply goes back to the port the
servo packet came from. Standard library only, so it runs in any Python 3.8+.

    python3 json_relay.py --to 192.168.2.1:9002 [--listen 127.0.0.1:9002] [--status /tmp/uw_json_relay.json]

It also measures the link, since the JSON link is lockstep (one packet outstanding): the round trip of every frame
(Pi -> physics -> Pi, the physics' own step included), the frame rate, and ArduSub's resends (the same frame count
again: SITL resends after 1 s without a reply, and stands still meanwhile). Every ``--interval`` seconds that goes
to stdout and, atomically, to the ``--status`` JSON file that ``uw hil pi status`` reads.
"""
from __future__ import annotations

import argparse
import collections
import json
import os
import select
import signal
import socket
import struct
import sys
import threading
import time

HDR = struct.Struct("<HHI")                  # magic, frame_rate, frame_count (then the PWM)
MAGICS = (18458, 29569)                      # 16 and 32 channels


def addr(text: str) -> tuple[str, int]:
    host, _, port = text.rpartition(":")
    if not host or not port.isdigit():
        raise argparse.ArgumentTypeError(f"expected HOST:PORT, got {text!r}")
    return host, int(port)


def percentiles(values, ps=(50, 99)) -> dict | None:
    if not values:
        return None
    v = sorted(values)
    out = {f"p{p}": v[min(len(v) - 1, int(round(p / 100.0 * (len(v) - 1))))] for p in ps}
    out.update(max=v[-1], n=len(v))
    return out


class Relay:
    WINDOW = 2048                            # frames in the RTT and rate window (~5 s at 400 Hz)

    def __init__(self, listen=("127.0.0.1", 9002), to=("192.168.2.1", 9002)):
        self.listen_addr, self.to = listen, (socket.gethostbyname(to[0]), int(to[1]))
        self.inside = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)       # SITL's side
        try:
            self.inside.bind(listen)
        except OSError as exc:
            self.inside.close()
            raise SystemExit(f"json_relay: cannot bind {listen[0]}:{listen[1]} ({exc}): another relay or physics there?")
        self.outside = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)      # the physics' side, ephemeral port
        self.listen_addr = self.inside.getsockname()
        self.lock = threading.Lock()
        self.stop_flag = threading.Event()
        self.sitl = None                     # where the servo packets come from: the replies go there
        self.sent_at = None                  # perf_counter() of the servo packet awaiting its reply
        self.last_frame = None
        self.to_physics = self.to_sitl = self.resends = self.foreign = self.late = 0
        self.rtt_ms = collections.deque(maxlen=self.WINDOW)
        self.walls = collections.deque(maxlen=self.WINDOW)
        self.last_packet_wall = None

    # ---- the loop
    def serve(self) -> None:
        socks = [self.inside, self.outside]
        while not self.stop_flag.is_set():
            ready, _, _ = select.select(socks, [], [], 0.2)
            for s in ready:
                try:
                    data, src = s.recvfrom(65535)
                except OSError:              # ICMP port unreachable from a previous send: nothing to do
                    continue
                if s is self.inside:
                    self._from_sitl(data, src)
                else:
                    self._from_physics(data, src)

    def _from_sitl(self, data: bytes, src) -> None:
        now = time.perf_counter()
        frame = None
        if len(data) >= HDR.size:
            magic, _, frame = HDR.unpack_from(data)
            if magic not in MAGICS:
                frame = None
        with self.lock:
            self.sitl = src
            if frame is not None and frame == self.last_frame:
                self.resends += 1
            self.last_frame = frame
            self.sent_at = now
            self.to_physics += 1
            self.last_packet_wall = time.monotonic()
        self.outside.sendto(data, self.to)

    def _from_physics(self, data: bytes, src) -> None:
        if src != self.to:
            self.foreign += 1
            return
        now = time.perf_counter()
        with self.lock:
            sitl, sent = self.sitl, self.sent_at
            self.sent_at = None
            if sent is None:
                self.late += 1                   # a second reply to one packet (a resent one): forwarded anyway
            else:
                self.rtt_ms.append(1e3 * (now - sent))
                self.walls.append(time.monotonic())
            self.to_sitl += 1
        if sitl is not None:
            self.inside.sendto(data, sitl)

    # ---- reporting
    def stats(self) -> dict:
        with self.lock:
            rtt, walls = list(self.rtt_ms), list(self.walls)
            out = {"listen": "%s:%d" % self.listen_addr, "to": "%s:%d" % self.to,
                   "sitl": "%s:%d" % self.sitl if self.sitl else None, "frame": self.last_frame,
                   "to_physics": self.to_physics, "to_sitl": self.to_sitl, "resends": self.resends,
                   "late_replies": self.late, "foreign": self.foreign,
                   "last_packet_age_s": (time.monotonic() - self.last_packet_wall) if self.last_packet_wall else None,
                   "waiting_reply": self.sent_at is not None}
        span = walls[-1] - walls[0] if len(walls) > 1 else 0.0
        out["rate_hz"] = (len(walls) - 1) / span if span > 0 else None
        out["rtt_ms"] = percentiles(rtt)
        out["wall"] = time.time()
        return out

    def close(self) -> None:
        self.stop_flag.set()
        self.inside.close()
        self.outside.close()


def _write_json(path: str, obj: dict) -> None:
    tmp = f"{path}.tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f)
    os.replace(tmp, path)


def _line(st: dict) -> str:
    r = st["rtt_ms"]
    return ("json_relay: %s -> %s, %s Hz, rtt p50 %s / p99 %s / max %s ms, %d resends, sitl %s"
            % (st["listen"], st["to"], "-" if st["rate_hz"] is None else "%.0f" % st["rate_hz"],
               *(("-", "-", "-") if r is None else ("%.2f" % r["p50"], "%.2f" % r["p99"], "%.2f" % r["max"])),
               st["resends"], st["sitl"]))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--to", type=addr, required=True, help="the physics, HOST:PORT (e.g. 192.168.2.1:9002)")
    ap.add_argument("--listen", type=addr, default=("127.0.0.1", 9002), help="where SITL sends (default %(default)s)")
    ap.add_argument("--status", default="/tmp/uw_json_relay.json", help="status JSON file ('' = none)")
    ap.add_argument("--interval", type=float, default=2.0, help="seconds between status lines (default %(default)s)")
    args = ap.parse_args(argv)

    relay = Relay(args.listen, args.to)
    signal.signal(signal.SIGTERM, lambda *_: relay.stop_flag.set())
    signal.signal(signal.SIGINT, lambda *_: relay.stop_flag.set())
    th = threading.Thread(target=relay.serve, name="json-relay", daemon=True)
    th.start()
    print(f"json_relay: listening on {relay.listen_addr[0]}:{relay.listen_addr[1]}, physics at {relay.to[0]}:{relay.to[1]}",
          flush=True)
    try:
        while not relay.stop_flag.wait(args.interval):
            st = relay.stats()
            print(_line(st), flush=True)
            if args.status:
                _write_json(args.status, st)
    finally:
        relay.stop_flag.set()
        th.join(1.0)
        st = relay.stats()
        print(_line(st) + " (stopped)", flush=True)
        if args.status:
            _write_json(args.status, dict(st, stopped=True))
        relay.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
