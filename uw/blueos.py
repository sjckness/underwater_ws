"""BlueOS 1.4.7's HTTP APIs, as the HIL on the bench Pi uses them (docs/HIL_PI.md). Standard library only.

Read-only calls are plain functions. Every call that changes the Pi (the autopilot's board, SITL frame or firmware,
a restart, a parameter, an extension) is a method of ``BlueOS`` and goes through its ``change`` gate: printed, and
done only when the caller confirmed it (``uw hil``/``uw deploy`` ask, or --yes) and it is not a dry run.

Sources, BlueOS tag 1.4.7 (2b918ed): core/services/ardupilot_manager/api/v1/routers/index.py (/board,
/sitl_frame, /install_firmware_from_file, /restart), core/services/kraken/api/v1/routers/extension.py
(/extension/install, /extension/restart) and kraken/extension/models.py (ExtensionInstallSource);
mavlink2rest's /mavlink (POST a message) and /mavlink/vehicles/1/components/1/messages/<NAME> (GET the last one).
"""
from __future__ import annotations

import json
import time
import urllib.error
import urllib.parse
import urllib.request
import uuid
from pathlib import Path

AM = "/ardupilot-manager/v1.0"
KRAKEN = "/kraken/v1.0"
M2R = "/mavlink2rest/mavlink"


class BlueOSError(RuntimeError):
    pass


def _request(url: str, method: str = "GET", body: bytes | None = None, headers: dict | None = None,
             timeout: float = 10.0):
    req = urllib.request.Request(url, data=body, method=method, headers=headers or {})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            raw = r.read().decode(errors="replace")
    except urllib.error.HTTPError as e:
        raise BlueOSError(f"{method} {url}: HTTP {e.code} {e.read().decode(errors='replace')[:400]}") from e
    except (urllib.error.URLError, OSError) as e:
        raise BlueOSError(f"{method} {url}: {e}") from e
    try:
        return json.loads(raw) if raw.strip() else None
    except ValueError:
        return raw


def get(base: str, path: str, timeout: float = 10.0):
    return _request(base.rstrip("/") + path, timeout=timeout)


# ------------------------------------------------------------------------------------------------ read-only
def board(base: str) -> dict | None:
    """The autopilot board BlueOS runs now (None: none), e.g. {"name": "SITL", "platform": "SITL_x86_64_linux_gnu"}."""
    b = get(base, f"{AM}/board")
    return b if isinstance(b, dict) else None


def is_sitl(b: dict | None) -> bool:
    return bool(b) and (str(b.get("name", "")).upper() == "SITL" or str(b.get("platform", "")).upper().startswith("SITL"))


def available_boards(base: str) -> list:
    return get(base, f"{AM}/available_boards") or []


def firmware_info(base: str) -> dict | None:
    """{"version": "4.7.2", "type": ...} of the running firmware, or None if no board runs."""
    try:
        fw = get(base, f"{AM}/firmware_info")
    except BlueOSError:
        return None
    return fw if isinstance(fw, dict) else None


def message(base: str, name: str, timeout: float = 4.0) -> dict | None:
    """The last ``name`` message of vehicle 1 / component 1 that mavlink2rest holds, or None."""
    try:
        m = get(base, f"{M2R}/vehicles/1/components/1/messages/{name}", timeout=timeout)
    except BlueOSError:
        return None
    return m if isinstance(m, dict) and isinstance(m.get("message"), dict) else None     # "None" before any


def live_message(base: str, name: str, window_s: float = 1.5, timeout: float = 4.0) -> dict | None:
    """A ``name`` message the vehicle is sending now, or None. mavlink2rest keeps the last one it saw, also after
    the autopilot stopped or its firmware changed: one whose counter does not move over ``window_s`` is that."""
    counter = lambda m: m.get("status", {}).get("time", {}).get("counter")
    a = message(base, name, timeout)
    if a is None:
        return None
    time.sleep(window_s)
    b = message(base, name, timeout)
    if b is None or (counter(a) is not None and counter(a) == counter(b)):
        return None
    return b


def _param_id(name: str) -> list[str]:
    if len(name) > 16:
        raise ValueError(f"parameter name longer than 16 characters: {name}")
    return list(name) + ["\u0000"] * (16 - len(name))


def _param_name(chars) -> str:
    return "".join(c for c in chars if c not in ("\u0000", "\x00")) if isinstance(chars, list) else str(chars).rstrip("\x00")


def _post_message(base: str, msg: dict) -> None:
    body = json.dumps({"header": {"system_id": 255, "component_id": 190, "sequence": 0}, "message": msg}).encode()
    _request(base.rstrip("/") + M2R, "POST", body, {"Content-Type": "application/json"})


def read_param(base: str, name: str, timeout_s: float = 5.0) -> float | None:
    """A parameter of the running autopilot: PARAM_REQUEST_READ through mavlink2rest, then its PARAM_VALUE.
    Reading changes nothing on the vehicle."""
    t_end = time.monotonic() + timeout_s
    while time.monotonic() < t_end:
        _post_message(base, {"type": "PARAM_REQUEST_READ", "target_system": 1, "target_component": 1,
                             "param_id": _param_id(name), "param_index": -1})
        for _ in range(10):
            time.sleep(0.1)
            m = message(base, "PARAM_VALUE")
            if m and _param_name(m["message"].get("param_id")) == name:
                return float(m["message"]["param_value"])
    return None


def read_params_file(path: str | Path) -> dict[str, float]:
    """``NAME VALUE`` per line, ``#`` comments (ArduPilot's .parm format, deploy/hil/pi/sitl.parm)."""
    out = {}
    for line in Path(path).read_text().splitlines():
        line = line.split("#", 1)[0].strip()
        if line:
            name, value = line.replace(",", " ").split()[:2]
            out[name] = float(value)
    return out


def extension_container(docker: str, tag: str) -> str:
    """kraken's container name for an extension (core/services/kraken/settings.py container_name)."""
    import re
    return "extension-" + re.sub(r"[^a-zA-Z0-9]", "", f"{docker}{tag}")


# ------------------------------------------------------------------------------------------------ changes
class BlueOS:
    """The calls that change the Pi. ``confirm(question) -> bool`` decides each one; ``dry_run`` only prints."""

    def __init__(self, base: str, confirm, dry_run: bool = False, echo=print):
        self.base, self.confirm, self.dry, self.echo = base.rstrip("/"), confirm, dry_run, echo

    def change(self, what: str, method: str, path: str, body: bytes | None = None, headers: dict | None = None,
               timeout: float = 30.0):
        url = self.base + path
        self.echo(f"  change: {what}\n    {method} {url}" + (f"  ({len(body)} bytes)" if body and len(body) > 400 else
                                                              f"  {body.decode()}" if body and len(body) < 200 else ""))
        if self.dry:
            self.echo("    [dry-run] not sent")
            return None
        if not self.confirm(f"{what}?"):
            raise BlueOSError(f"not confirmed: {what} (nothing sent)")
        return _request(url, method, body, headers, timeout)

    # ---- the autopilot
    def set_sitl_frame(self, frame: str = "JSON"):
        q = urllib.parse.urlencode({"frame": frame})
        return self.change(f"set BlueOS's SITL frame to {frame}", "POST", f"{AM}/sitl_frame?{q}")

    def use_sitl_board(self, frame: str = "JSON"):
        sitl = [b for b in available_boards(self.base) if is_sitl(b)]
        if not sitl:
            raise BlueOSError("BlueOS lists no SITL board")
        q = urllib.parse.urlencode({"sitl_frame": frame})
        return self.change(f"switch the autopilot board to SITL ({sitl[0].get('platform')})", "POST",
                           f"{AM}/board?{q}", json.dumps(sitl[0]).encode(), {"Content-Type": "application/json"},
                           timeout=120)

    def install_sitl_firmware(self, binary: Path):
        boundary = uuid.uuid4().hex
        data = binary.read_bytes()
        body = (f"--{boundary}\r\nContent-Disposition: form-data; name=\"binary\"; filename=\"ardusub\"\r\n"
                "Content-Type: application/octet-stream\r\n\r\n").encode() + data + f"\r\n--{boundary}--\r\n".encode()
        return self.change(f"install {binary} as BlueOS's SITL firmware (restarts the autopilot)", "POST",
                           f"{AM}/install_firmware_from_file?board_name=SITL", body,
                           {"Content-Type": f"multipart/form-data; boundary={boundary}"}, timeout=300)

    def restart_autopilot(self):
        return self.change("restart the autopilot", "POST", f"{AM}/restart", timeout=120)

    def set_param(self, name: str, value: float):
        body = json.dumps({"header": {"system_id": 255, "component_id": 190, "sequence": 0},
                           "message": {"type": "PARAM_SET", "target_system": 1, "target_component": 1,
                                       "param_id": _param_id(name), "param_value": float(value),
                                       "param_type": {"type": "MAV_PARAM_TYPE_REAL32"}}}).encode()
        return self.change(f"set parameter {name} = {value:g}", "POST", M2R, body, {"Content-Type": "application/json"})

    # ---- extensions (kraken)
    def install_extension(self, spec: dict):
        """A manual install (the web UI's "+" button): ``spec`` = identifier, name, docker, tag, permissions (dict)."""
        body = {"identifier": spec["identifier"], "name": spec["name"], "docker": spec["docker"], "tag": spec["tag"],
                "enabled": True, "permissions": json.dumps(spec["permissions"]), "user_permissions": ""}
        return self.change(f"install extension {spec['identifier']} ({spec['docker']}:{spec['tag']}, local image)",
                           "POST", f"{KRAKEN}/extension/install", json.dumps(body).encode(),
                           {"Content-Type": "application/json"}, timeout=300)

    def restart_extension(self, identifier: str):
        q = urllib.parse.urlencode({"extension_identifier": identifier})
        return self.change(f"restart extension {identifier} (kraken recreates its container from the local image)",
                           "POST", f"{KRAKEN}/extension/restart?{q}")


def installed_extensions(base: str) -> list:
    """kraken's installed extensions (v2 API: GET /kraken/v2.0/extension/), [] if kraken does not answer."""
    try:
        out = get(base, "/kraken/v2.0/extension/")
    except BlueOSError:
        return []
    return out if isinstance(out, list) else []
