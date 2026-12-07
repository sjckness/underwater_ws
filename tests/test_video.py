"""sim/video.py without a GPU or an encoder: ffmpeg starts only once the RTSP server accepts connections."""
import socket
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from sim import video  # noqa: E402


def until(what, timeout_s=5.0):
    end = time.monotonic() + timeout_s
    while not what() and time.monotonic() < end:
        time.sleep(0.01)
    return what()


def test_ffmpeg_waits_for_the_server(monkeypatch):
    """On Windows ffmpeg 4.2 never exits from a closed port, so nothing would restart it (Windows VM, 2026-12-07)."""
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    started = []
    monkeypatch.setattr(video.VideoStream, "_spawn", lambda self: started.append(1) or video.subprocess.Popen(
        [sys.executable, "-c", "import sys; sys.stdin.buffer.read()"], stdin=video.subprocess.PIPE))
    v = video.VideoStream(f"rtsp://127.0.0.1:{port}/rov", 8, 8, 30, retry_s=0.05, ffmpeg="unused").start()
    frame = np.zeros((8, 8, 3), np.uint8)

    def push():
        v.push(frame)
        return v.counts["written"] > 0
    try:
        until(push, 0.5)
        assert not started and v.counts["dropped"] > 0
        with socket.create_server(("127.0.0.1", port)):
            assert until(push)
        assert len(started) == 1
    finally:
        v.close()
