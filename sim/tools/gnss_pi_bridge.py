"""The receiver on the Pi as a local serial port: a pty here, the Pi's port through SSH (the repo's SshSerial).
Temporary helper for `uw gnss check`, which only opens local ports. Bytes dropped while nobody reads are counted."""
import os, pty, signal, sys, threading, time, tty
repo, link = sys.argv[1], sys.argv[2]
sys.path.insert(0, repo)
from uw import targets
from uw.remote import Remote
from vehicles.common.gnss.remote import SshSerial
far = SshSerial(Remote(targets.load("hil-pi", quiet=True)).ssh_argv())
master, slave = pty.openpty()
tty.setraw(slave)
os.set_blocking(master, False)
if os.path.islink(link):
    os.unlink(link)
os.symlink(os.ttyname(slave), link)
os.close(slave)                          # only the user of the port holds it
print(f"bridge: {link} -> {far.device} on the Pi", flush=True)
pending, lock = bytearray(), threading.Lock()
reader = False                           # somebody has the port open
dropped = 0                              # bytes lost WHILE the port was open: must stay 0

def down():                              # Pi -> queue: nothing is kept while nobody has the port
    global dropped
    while True:
        data = far.proc.stdout.read1(4096)
        if not data:
            print("bridge: the SSH connection ended", flush=True)
            os._exit(1)
        with lock:
            if reader:
                pending.extend(data)
                if len(pending) > 1 << 20:
                    dropped += len(pending)
                    pending.clear()

def pump():                              # queue -> pty, whole; pty -> Pi
    global reader
    while True:
        busy = False
        try:
            data = os.read(master, 4096)
            reader, busy = True, True
            far.write(data)
        except BlockingIOError:          # open, nothing to send
            reader = True
        except OSError:                  # EIO: nobody has it open
            with lock:
                reader = False
                pending.clear()
        with lock:
            if pending:
                try:
                    n = os.write(master, pending)
                    del pending[:n]
                    busy = True
                except OSError:
                    pass
        if not busy:
            time.sleep(0.002)

def stop(*_):
    far.close()
    os.unlink(link)
    print(f"bridge: stopped, {dropped} bytes lost while open", flush=True)
    os._exit(0)

signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
threading.Thread(target=down, daemon=True).start()
threading.Thread(target=pump, daemon=True).start()
last = 0
while True:
    time.sleep(10)
    if dropped != last:
        print(f"{time.strftime('%T')} bridge: {dropped} bytes LOST while the port was open", flush=True)
        last = dropped
