"""The station keeper (ros/src/station_keeper) from the sim host, through the ROS 2 command line: no rclpy import, so
the bench and the smoke test stay plain Python.

    from keeperctl import KeeperCtl
    k = KeeperCtl()                      # host ROS 2 Jazzy on the keeper's domain (73)
    k.set_mode("hold"); k.mode()

Where the keeper runs decides how to reach it:
- **host** (default): `ros2` of /opt/ros/jazzy on this machine, `ROS_DOMAIN_ID` 73. Fast DDS is told to use UDP only
  (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`): the keeper in the rov-sim extension shares linus's network but not its
  /dev/shm, and Fast DDS between two processes it believes on one host goes through shared memory, so without this
  the host never sees the container's nodes (seen 2026-11-30). A keeper on another machine (the Pi) needs nothing.
- **docker:<container>**: `docker exec` into that container (the rov-sim extension), for a host without ROS.
"""
from __future__ import annotations

import json
import os
import shlex
import subprocess

MODES = ("off", "neutral", "hold")


class KeeperError(RuntimeError):
    pass


class KeeperCtl:
    def __init__(self, via: str = "host", node: str = "/rov1/station_keeper", domain: int = 73,
                 setup: str = "/opt/ros/jazzy/setup.bash", timeout_s: float = 20.0):
        self.via, self.node, self.domain, self.setup, self.timeout_s = via, node, int(domain), setup, timeout_s

    def command(self, ros2_args: list[str]) -> list[str]:
        """The argv that runs ``ros2 <ros2_args>`` where the keeper is reachable."""
        inner = f"source {shlex.quote(self.setup)} && ros2 " + " ".join(shlex.quote(a) for a in ros2_args)
        if self.via == "host":
            return ["bash", "-c", inner]
        if self.via.startswith("docker:"):
            return ["docker", "exec", "-e", f"ROS_DOMAIN_ID={self.domain}", self.via.split(":", 1)[1], "bash", "-c",
                    inner]
        raise KeeperError(f"via {self.via!r}: host | docker:<container>")

    def env(self) -> dict:
        env = dict(os.environ, ROS_DOMAIN_ID=str(self.domain))
        if self.via == "host":
            env["FASTDDS_BUILTIN_TRANSPORTS"] = "UDPv4"
        return env

    def ros2(self, *args: str, tries: int = 3) -> str:
        """``ros2 <args>``; "Node not found" is retried: without the daemon, the CLI's discovery window is short and
        now and then closes before the keeper's participant is seen (seen 2026-11-30, 1 call in ~40)."""
        # no daemon (it would keep the environment of whoever started it first), a longer discovery spin, and
        # --timeout: wait up to that long for the node to appear instead of the default 1 s
        extra = ["--no-daemon", "--spin-time", "0.5", "--timeout", "10"] if args[0] == "param" else []
        cmd = self.command([*args, *extra])
        for attempt in range(tries):
            try:
                r = subprocess.run(cmd, env=self.env(), capture_output=True, text=True, timeout=self.timeout_s)
            except subprocess.TimeoutExpired as exc:
                raise KeeperError(f"`ros2 {' '.join(args)}` timed out after {self.timeout_s:.0f} s") from exc
            if "node not found" in r.stdout.lower() and attempt + 1 < tries:
                continue
            if r.returncode != 0 or "not found" in r.stdout.lower() or "failed" in r.stdout.lower():
                raise KeeperError(f"`ros2 {' '.join(args)}` failed: {(r.stdout + r.stderr).strip()[-300:]}")
            return r.stdout
        raise KeeperError(f"`ros2 {' '.join(args)}`: node not found {tries} times")

    def set(self, name: str, value) -> None:
        # `ros2 param set` reads the value as YAML: a bare off is false. Strings go double-quoted.
        text = json.dumps(value) if isinstance(value, str) else str(value)
        out = self.ros2("param", "set", self.node, name, text)
        if "successful" not in out.lower():
            raise KeeperError(f"{self.node} {name}={value}: {out.strip()}")

    def get(self, name: str) -> str:
        out = self.ros2("param", "get", self.node, name).strip()
        return out.split(":", 1)[1].strip() if ":" in out else out

    def set_mode(self, mode: str) -> None:
        if mode not in MODES:
            raise KeeperError(f"mode {mode!r}: one of {MODES}")
        self.set("mode", mode)

    def mode(self) -> str:
        return self.get("mode")
