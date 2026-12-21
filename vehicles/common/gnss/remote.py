"""The receiver's serial port on another machine, through SSH: a file-like stream for ``Receiver``.

Nothing is installed there (sh, stty, flock, cat). The port is locked while we read it, the same lock pyserial
takes with ``exclusive=True``; closing the stream closes the SSH channel and the far side ends by itself.
"""
from __future__ import annotations

import shlex
import subprocess

# $d is the device; fd 9 holds it open with the lock. `cat > "$d"` returns when our side closes the channel.
SCRIPT = r'''d={device}
[ -n "$d" ] || d=$(ls /dev/serial/by-id/*u-blox* 2>/dev/null | head -n 1)
[ -e "$d" ] || {{ echo "ERR no u-blox receiver there"; exit 1; }}
exec 9<"$d" || {{ echo "ERR cannot open $d (dialout group?)"; exit 1; }}
flock -n 9 || {{ echo "ERR $d is already being read"; exit 1; }}
stty -F "$d" raw -echo || {{ echo "ERR stty $d"; exit 1; }}
echo "OK $d"
cat <&9 & r=$!
cat > "$d"
kill $r
'''


class RemoteSerialError(RuntimeError):
    pass


class SshSerial:
    def __init__(self, ssh_argv: list[str], device: str | None = None):
        script = SCRIPT.format(device=shlex.quote(device or ""))
        self.proc = subprocess.Popen([*ssh_argv, script], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        first = self.proc.stdout.readline().decode(errors="replace").strip()
        if not first.startswith("OK "):
            self.close()
            raise RemoteSerialError(first[4:] or "the SSH connection failed")
        self.device = first[3:]

    def read(self, n: int = 1) -> bytes:
        return self.proc.stdout.read(n)

    def readline(self) -> bytes:
        return self.proc.stdout.readline()

    def write(self, data: bytes) -> int:
        self.proc.stdin.write(data)
        self.proc.stdin.flush()
        return len(data)

    def alive(self) -> bool:
        return self.proc.poll() is None

    def close(self) -> None:
        try:
            self.proc.stdin.close()
            self.proc.wait(timeout=5)
        except (OSError, subprocess.TimeoutExpired):
            self.proc.kill()
