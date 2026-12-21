"""The ROV physics server for ArduSub SITL's JSON backend (M8a step 3), and ``ArduSubPose`` (sonar.pose_source ardusub).

SITL is the client, this module the server (deploy/docker/ardusub_sitl/README.md, the format of sim/tools/stub_physics.py):
  SITL -> sim   servo packet to UDP 127.0.0.1:<sim.physics_port>, little endian: uint16 magic, uint16 frame_rate,
                uint32 frame_count, uint16 pwm[16] (magic 18458) or pwm[32] (magic 29569)
  sim -> SITL   one reply per servo packet, to the packet's source: "\\n{json}\\n" with the stub's exact layout

The thread integrates the Fossen model of vehicles.common.dynamics (imported, not rewritten) with the vehicle file named by
vehicle.params, one or more fixed steps of 1/integrator.rate_hz (400 Hz, docs/ros_hil.md 3.2) per servo packet,
decoupled from the ping. SITL is lockstep, so its clock is the timestamps sent here; they are paced against the
wall clock at sim.physics_rtf (1.0 = real time, the pace the Isaac loop keeps with sim.realtime).

Frames (docs/ros_hil.md 6.2, vehicles/common/frames.py the only converter): the tank is ENU, the body FLU; SITL gets NED/FRD
relative to the home point vehicle.home_tank (null: the start point) on the free surface.

**Frame counter** (the rules of ArduPilot's libraries/SITL/examples/JSON): SITL counts the replies it took and sends
the count in every servo packet, and resends the same packet after 1 s without a reply. So the same count again is a
resend (the reply was lost): the cached reply goes back and nothing is integrated twice. A count that goes down is a
SITL that restarted: with ``on_sitl_restart="reset"`` the vehicle goes back to its start pose at rest (time keeps
running, so SITL's clock never goes backwards), as a real vehicle is switched on at the surface - a restart at depth
would otherwise calibrate ArduSub's surface pressure there. A count that jumps is counted as missed frames (never
seen in lockstep; counted because the example does). ``stats()`` has the counters, the packet rate and the
real-time factor over the last few seconds.

Only the body state is shared with the Isaac loop, behind a lock. ``ArduSubPose.at`` turns it into the sonar's
pose through the fixed mount (vehicle.body.offset, the sonar's configured roll and pitch), so main.py's two call
sites are unchanged. No ROS here: /gt/sonar_pose is published by the sink from the ping, as for every pose source.
"""
from __future__ import annotations

import collections
import logging
import math
import socket
import struct
import threading
import time
from dataclasses import replace

import numpy as np

from uw.config import ConfigError, get

log = logging.getLogger("uw.physics")

MAGIC_16 = 18458
MAGIC_32 = 29569
HDR = struct.Struct("<HHI")
G = 9.80665

# ArduPilot's LOCATION_SCALING_FACTOR (libraries/AP_Common/Location.cpp): metres per 1e-7 degree of latitude.
# Used, not a radius of our own, so that the lat/lon we send and the NED position SITL derives from it with
# Location::get_distance_NED_double are exact inverses; the longitude is divided by cos(latitude), as
# Location::longitude_scale does.
AP_LATLON_TO_M = 0.011131884502145034

_REPLY = '\n{"timestamp":%.6f,"imu":{"gyro":%s,"accel_body":%s},"position":%s,"attitude":%s,"velocity":%s}\n'
# With all three of latitude, longitude and altitude, SIM_JSON uses them INSTEAD of "position" and takes the
# first frame's as the home (SIM_JSON.cpp 387-404 of 4.7.2, verified 2026-12-21), which is how the vehicle can
# sit at the bench instead of at BlueOS's fixed --home in Brazil. Keys carry no space after the colon: the
# parser does `p += strlen(key)+2` and reads the value from there.
_REPLY_GEO = ('\n{"timestamp":%.6f,"latitude":%.9f,"longitude":%.9f,"altitude":%.3f,'
              '"imu":{"gyro":%s,"accel_body":%s},"position":%s,"attitude":%s,"velocity":%s}\n')


def _v(a) -> str:
    """A vector the way SIM_JSON's strstr/sscanf parser wants it: "[a, b, c]"."""
    return "[%s]" % ", ".join("%.6f" % float(x) for x in a)


def reply(t: float, gyro, accel, position, attitude, velocity, geo=None) -> bytes:
    """The JSON frame, in sim/tools/stub_physics.py's layout (keys, order, separators).

    ``geo``: ``None`` (the default) gives byte for byte the frame of every release so far. A
    ``(latitude_deg, longitude_deg, altitude_m)`` adds those three keys, which moves SITL's home to that point;
    ``position`` is still sent and is then ignored by SIM_JSON.
    """
    if geo is None:
        return (_REPLY % (t, _v(gyro), _v(accel), _v(position), _v(attitude), _v(velocity))).encode()
    lat, lon, alt = geo
    return (_REPLY_GEO % (t, lat, lon, alt, _v(gyro), _v(accel), _v(position), _v(attitude),
                          _v(velocity))).encode()


def parse_servo(data: bytes):
    """(frame_rate, frame_count, pwm tuple) of a servo packet, or None if it is not one."""
    if len(data) < HDR.size:
        return None
    magic, rate_hz, frame_count = HDR.unpack_from(data)
    nch = 16 if magic == MAGIC_16 else 32 if magic == MAGIC_32 else 0
    if not nch or len(data) < HDR.size + 2 * nch:
        return None
    return rate_hz, frame_count, struct.unpack_from("<%dH" % nch, data, HDR.size)


class PhysicsServer:
    """The UDP server thread. ``start`` binds first, in the caller's thread, so a busy port is an immediate
    ``ConfigError`` (typically sim/tools/stub_physics.py still running), never a silently dead thread."""

    # A step this far behind the wall clock re-anchors the pacing instead of letting SITL catch up at full speed
    # (a stall of the host would otherwise be followed by a burst of fast-forwarded physics).
    MAX_LAG_S = 0.1

    RESTART_MODES = ("reset", "keep")
    WINDOW = 2048                                # packets in the rate / RTF window (~5 s at 400 Hz)

    def __init__(self, vehicle, state, home_tank, water_level: float, port: int, bind: str = "127.0.0.1",
                 rtf: float = 1.0, on_step=None, on_sitl_restart: str = "reset", geo=None):
        from . import frames
        self.frames, self.vehicle, self.state = frames, vehicle, state
        self.home_ned = frames.position_tank_to_ned(np.array([home_tank[0], home_tank[1], water_level]), water_level)
        # Where the home point is on the Earth (vehicle.geo): (latitude_deg, longitude_deg, altitude_m above mean
        # sea level of the free surface). None keeps the reply exactly as it has always been, and SITL then uses
        # whatever --home it was started with. With it, every frame also carries the vehicle's own lat/lon/alt
        # and SITL takes the FIRST frame's as its home - so it must be set before the server starts, never later.
        self.geo = None if geo is None else (float(geo[0]), float(geo[1]), float(geo[2]))
        self._lon_scale = 1.0 if self.geo is None else max(0.01, math.cos(math.radians(self.geo[0])))
        self.water_level, self.port, self.bind_addr, self.rtf = float(water_level), int(port), bind, float(rtf)
        self.channels = [t.channel for t in vehicle.params.thrusters]
        self.cmd = np.zeros(vehicle.params.n_thrusters)
        self.pwm = (1500,) * 16                  # the last servo packet's channels, aux outputs included
        self.on_step = on_step                   # called in the thread after every packet: (state, pwm, pose)
        self.stalls = 0
        self.lock = threading.Lock()
        self.stop_flag = threading.Event()
        self.sock = None
        self.thread = None
        self.packets = 0
        self.steps = 0
        self.peer = None
        self.rate_hz = 0
        self.error = None
        self.last_packet_wall = None             # time.monotonic() of the last servo packet
        self.step_ms = collections.deque(maxlen=4000)     # per packet: integration + on_step [ms], for stats
        if on_sitl_restart not in self.RESTART_MODES:
            raise ConfigError(f"physics.on_sitl_restart must be one of {self.RESTART_MODES}, not {on_sitl_restart!r}")
        self.on_sitl_restart = on_sitl_restart
        self.start_state = state                 # where a restarted SITL finds the vehicle again (on_sitl_restart reset)
        self.last_frame = None                   # frame_count of the last packet integrated, and its reply
        self.last_reply = None
        self.dup = 0                             # resends of a packet already integrated (its reply was lost)
        self.missed = 0                          # frame counts skipped
        self.resets = 0                          # SITL restarts seen (frame count went down)
        self._win_wall = collections.deque(maxlen=self.WINDOW)   # time.monotonic() and sim t of the last packets
        self._win_t = collections.deque(maxlen=self.WINDOW)
        self._requests = []                      # (kind, payload): applied by the thread before the next step
        self._requests_lock = threading.Lock()
        self._pose = self._body_pose(state)

    # ---- lifecycle
    def start(self) -> "PhysicsServer":
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):      # Windows: refuse to share the port with another binder
            s.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        try:
            s.bind((self.bind_addr, self.port))
        except OSError as exc:
            s.close()
            raise ConfigError(f"physics: UDP {self.bind_addr}:{self.port} is busy ({exc}). Is sim/tools/stub_physics.py "
                              "(or another sim) still running? Stop it, or set sim.physics_port.") from exc
        s.settimeout(0.2)
        self.sock, self.port = s, s.getsockname()[1]          # port 0 (tests): the one the OS picked
        self.thread = threading.Thread(target=self._run, name="uw-physics-udp", daemon=True)
        self.thread.start()
        log.info("physics: listening on %s:%d for ArduSub SITL (JSON), %d thrusters, %.0f Hz, rtf %.2f",
                 self.bind_addr, self.port, len(self.channels), self.vehicle.params.rate_hz, self.rtf)
        return self

    def close(self, timeout: float = 2.0) -> None:
        self.stop_flag.set()
        if self.thread is not None:
            self.thread.join(timeout)
        if self.sock is not None:
            self.sock.close()
            self.sock = None
        log.info("physics: stopped after %d servo packets, %d steps, sim t %.2f s, %d bound activations, %d stalls",
                 self.packets, self.steps, self.state.t, self.vehicle.bound_activations, self.stalls)

    # ---- shared state
    def _body_pose(self, state):
        p_tank, q_enu = self.frames.pose_ned_to_tank(state.position_ned, state.quat_frd_ned, self.water_level)
        return p_tank, self.frames.quat_to_rot(q_enu)

    def body_pose(self):
        """(position in the tank [m], body FLU -> tank ENU rotation) of the latest step."""
        with self.lock:
            return self._pose

    def last_pwm(self) -> tuple:
        """The PWM of every channel in the last servo packet (thrusters and the aux outputs: lights, tilt)."""
        with self.lock:
            return self.pwm

    def body_twist(self):
        """(body FRD linear velocity [m/s], body FRD angular velocity [rad/s], sim time [s]) of the latest
        step: the twist a DVL or an IMU on this vehicle measures, in the frame the dynamics carries.

        ``State`` is frozen and the thread replaces it whole under the lock, so one read gives one
        consistent step - the same guarantee ``body_pose`` relies on.
        """
        with self.lock:
            state = self.state
        return state.velocity_frd.copy(), state.rate_frd.copy(), float(state.t)

    def snapshot(self):
        """(state, last thruster command, last pwm, pose) of the latest step, one consistent set."""
        with self.lock:
            return self.state, self.cmd, self.pwm, self._pose

    def sitl_alive(self, within_s: float = 2.0) -> bool:
        """True if a servo packet arrived in the last ``within_s`` seconds."""
        t = self.last_packet_wall
        return t is not None and time.monotonic() - t < within_s

    def stats(self) -> dict:
        """The link and the integrator, one consistent read: counters since the start, and over the last
        ``WINDOW`` packets the packet rate and the real-time factor (simulated over wall-clock seconds)."""
        with self.lock:
            walls, ts, ms = list(self._win_wall), list(self._win_t), list(self.step_ms)
            t = float(self.state.t)
        span = walls[-1] - walls[0] if len(walls) > 1 else 0.0
        ms_arr = np.array(ms, float)
        return {
            "t": t, "packets": self.packets, "steps": self.steps, "sitl": self.sitl_alive(),
            "peer": "%s:%d" % self.peer if self.peer else None, "sitl_frame_rate_hz": self.rate_hz,
            "rate_hz": (len(walls) - 1) / span if span > 0 else None,
            "rtf": (ts[-1] - ts[0]) / span if span > 0 else None,
            "dup": self.dup, "missed": self.missed, "resets": self.resets, "stalls": self.stalls,
            "bound_activations": self.vehicle.bound_activations,
            "step_ms": ({"p50": float(np.percentile(ms_arr, 50)), "p99": float(np.percentile(ms_arr, 99)),
                         "max": float(ms_arr.max()), "n": int(ms_arr.size)} if ms_arr.size else None),
        }

    # ---- requests from other threads (the control channel): applied by the physics thread, between steps
    def request_reposition(self, xy_tank) -> None:
        """Move the vehicle horizontally to ``xy_tank`` at the next step, depth and attitude kept, twist and thrust
        zeroed. ArduSub's EKF does not notice: the baro, the compass, the gyros and the DVL see no change."""
        x, y = (float(v) for v in xy_tank)
        b = self.vehicle.bounds
        if b is not None and not (b.lo[0] <= x <= b.hi[0] and b.lo[1] <= y <= b.hi[1]):
            raise ValueError(f"reposition ({x:.2f}, {y:.2f}) is outside the soft bound "
                             f"x {b.lo[0]:.2f}..{b.hi[0]:.2f}, y {b.lo[1]:.2f}..{b.hi[1]:.2f}")
        with self._requests_lock:
            self._requests.append(("reposition", (x, y)))
        if not self.sitl_alive(0.5):             # no SITL stepping the physics: nobody would pick it up
            self._apply_requests()

    def _apply_requests(self) -> None:
        with self._requests_lock:
            reqs, self._requests = self._requests, []
        for kind, payload in reqs:
            if kind == "reposition":
                fr = self.frames
                state = self.state
                p_tank = fr.position_ned_to_tank(state.position_ned, self.water_level)
                p_tank[0], p_tank[1] = payload
                state = replace(state, position_ned=fr.position_tank_to_ned(p_tank, self.water_level),
                                velocity_frd=np.zeros(3), rate_frd=np.zeros(3), thrust_n=np.zeros_like(state.thrust_n))
                pose = self._body_pose(state)
                with self.lock:
                    self.state, self._pose = state, pose
                log.info("physics: repositioned to (%.2f, %.2f) m at sim t %.2f s", payload[0], payload[1], state.t)

    # ---- the thread
    def _sitl_restarted(self, frame_count: int) -> None:
        """The frame count went down: SITL restarted. ``reset``: the vehicle back at its start pose, at rest, at the
        current time (SITL's clock must not go backwards)."""
        self.resets += 1
        self.last_reply = None
        if self.on_sitl_restart == "keep":
            log.warning("physics: SITL restarted (frame %d after %d); the vehicle stays where it is (restart %d)",
                        frame_count, self.last_frame, self.resets)
            return
        state = replace(self.start_state, t=self.state.t)
        pose = self._body_pose(state)
        with self.lock:
            self.state, self._pose = state, pose
        log.warning("physics: SITL restarted (frame %d after %d); the vehicle is back at its start pose at sim t %.2f s "
                    "(restart %d)", frame_count, self.last_frame, state.t, self.resets)

    def geo_of(self, position_ned) -> tuple[float, float, float] | None:
        """(latitude, longitude, altitude above mean sea level) of a NED position, or None without
        ``vehicle.geo``. The inverse of ArduPilot's ``Location::get_distance_NED_double`` (see AP_LATLON_TO_M)."""
        if self.geo is None:
            return None
        lat0, lon0, alt0 = self.geo
        d = np.asarray(position_ned, float) - self.home_ned              # NED metres from the home point
        return (lat0 + float(d[0]) * 1e-7 / AP_LATLON_TO_M,
                lon0 + float(d[1]) * 1e-7 / (AP_LATLON_TO_M * self._lon_scale),
                alt0 - float(d[2]))

    def _frame(self, state, cmd) -> bytes:
        fr = self.frames
        rot = state.rot_frd_ned                                          # body FRD -> NED
        nu_dot = self.vehicle.acceleration(state, cmd)
        a_body = nu_dot[:3] + np.cross(state.rate_frd, state.velocity_frd)       # inertial acceleration, body axes
        f_body = a_body - rot.T @ np.array([0.0, 0.0, G])                # specific force: at rest (0, 0, -g)
        rpy = np.radians(fr.rpy_deg_from_rot(rot))
        return reply(state.t, state.rate_frd, f_body, state.position_ned - self.home_ned, rpy,
                     rot @ state.velocity_frd, geo=self.geo_of(state.position_ned))

    def _run(self) -> None:
        dt = self.vehicle.params.dt
        wall0 = None
        try:
            while not self.stop_flag.is_set():
                try:
                    data, addr = self.sock.recvfrom(512)
                except socket.timeout:
                    continue
                except ConnectionResetError:        # Windows: the previous reply hit a closed port
                    continue
                except OSError:
                    if self.stop_flag.is_set():
                        break
                    raise
                pkt = parse_servo(data)
                if pkt is None:
                    continue
                rate_hz, frame_count, pwm = pkt
                if addr != self.peer:
                    self.peer, self.rate_hz = addr, rate_hz
                    log.info("physics: servo packets from %s:%d, %d channels, frame_rate %d Hz", addr[0], addr[1],
                             len(pwm), rate_hz)
                self.last_packet_wall = time.monotonic()
                self.rate_hz = rate_hz                   # SITL's frame rate of this packet (its first ones differ)
                if self.last_frame is not None:
                    if frame_count == self.last_frame:   # a resend: the reply was lost, integrate nothing twice
                        self.dup += 1
                        if self.dup <= 5 or self.dup % 100 == 0:
                            log.warning("physics: frame %d again (its reply was lost?), reply resent (%d so far)",
                                        frame_count, self.dup)
                        if self.last_reply is not None:
                            self.sock.sendto(self.last_reply, addr)
                        continue
                    if frame_count < self.last_frame:
                        self._sitl_restarted(frame_count)
                    elif frame_count > self.last_frame + 1:
                        self.missed += frame_count - self.last_frame - 1
                        log.warning("physics: %d frames missed before %d (%d so far)",
                                    frame_count - self.last_frame - 1, frame_count, self.missed)
                self.last_frame = frame_count
                if self._requests:
                    self._apply_requests()
                t_step = time.perf_counter()
                params = self.vehicle.params
                cmd = params.t200.command_of_pwm(
                    params.pwm_of_outputs(np.array([pwm[c] for c in self.channels], float)))
                frame_dt = 1.0 / (rate_hz or self.vehicle.params.rate_hz)
                n = max(1, int(round(frame_dt / dt)))
                state = self.state
                for _ in range(n):
                    state = self.vehicle.step(state, cmd, frame_dt / n)
                busy = time.perf_counter() - t_step
                if self.rtf > 0:
                    if wall0 is None:
                        wall0 = time.monotonic() - state.t / self.rtf
                    delay = wall0 + state.t / self.rtf - time.monotonic()
                    if delay > 0:
                        time.sleep(delay)
                    elif delay < -self.MAX_LAG_S:
                        wall0 -= delay
                        self.stalls += 1
                        if self.stalls <= 5 or self.stalls % 100 == 0:
                            log.warning("physics: %.0f ms behind the wall clock at sim t %.2f s, re-anchored "
                                        "(stall %d)", -1e3 * delay, state.t, self.stalls)
                pose = self._body_pose(state)
                with self.lock:
                    self.state, self.cmd, self._pose, self.pwm = state, cmd, pose, pwm
                t_on = time.perf_counter()
                if self.on_step is not None:
                    self.on_step(state, pwm, pose)
                out = self._frame(state, cmd)
                with self.lock:
                    self.step_ms.append(1e3 * (busy + time.perf_counter() - t_on))
                    self._win_wall.append(time.monotonic())
                    self._win_t.append(state.t)
                    self.packets += 1               # counted before the reply leaves: whoever holds the reply
                    self.steps += n                 # also sees it counted (a loaded host showed 399 of 400)
                self.last_reply = out
                self.sock.sendto(out, addr)
        except Exception as exc:  # noqa: BLE001 - reported in the log and by ArduSubPose, never swallowed
            self.error = exc
            log.exception("physics: thread died")


def mount(cfg: dict):
    """The sonar in the body frame: (rotation sonar -> body FLU, position [m])."""
    from physics.geometry import body_rotation, sonar_rotation
    rb = body_rotation(cfg)
    return rb.T @ sonar_rotation(cfg), -np.asarray(get(cfg, "vehicle.body.offset"), float)


def make_server(cfg: dict) -> PhysicsServer:
    """The server for ``cfg``: the vehicle file vehicle.params, the start pose = the body at the configured sonar
    pose, home vehicle.home_tank (null: the start point)."""
    from pathlib import Path
    from uw.config import WS
    from physics.geometry import body_rotation
    from . import dynamics, frames
    port = get(cfg, "sim.physics_port")
    if port is None:
        raise ConfigError("sonar.pose_source ardusub needs sim.physics_port (e.g. --set sim.physics_port=9002)")
    params = Path(WS) / str(get(cfg, "vehicle.params"))
    wl = float(get(cfg, "tank.water_level"))
    veh = dynamics.make_vehicle(params, tank_size=get(cfg, "tank.size"), sand_base=float(get(cfg, "sand.thickness")),
                                water_level=wl)
    rb = body_rotation(cfg)
    p_cfg = np.asarray(get(cfg, "sonar.position"), float) + rb @ np.asarray(get(cfg, "vehicle.body.offset"), float)
    p0 = p_cfg
    if veh.bounds is not None:     # the tank scene's pole pose puts the body through the -x wall: start inside
        p0 = np.clip(p_cfg, veh.bounds.lo, veh.bounds.hi)
        if np.any(p0 != p_cfg):
            log.warning("physics: the body at the configured sonar pose (%s) is outside the soft bound; it starts at "
                        "%s, and the sonar with it", np.round(p_cfg, 3).tolist(), np.round(p0, 3).tolist())
    p_ned, q_ned = frames.pose_tank_to_ned(p0, frames.rot_to_quat(rb), wl)
    state = dynamics.State.rest(veh.params.n_thrusters, p_ned, q_ned)
    home = get(cfg, "vehicle.home_tank") or p0[:2]
    return PhysicsServer(veh, state, home, wl, int(port), rtf=float(get(cfg, "sim.physics_rtf")),
                         on_sitl_restart=str((cfg.get("sim") or {}).get("physics_on_sitl_restart", "reset")))


class ArduSubPose:
    """SensorPose of sonar.pose_source ardusub: the sonar rides the body the physics thread integrates."""
    moving = True

    def __init__(self, cfg: dict, server: PhysicsServer | None = None):
        self.server = (server or make_server(cfg)).start()
        self.r_mount, self.p_mount = mount(cfg)

    def at(self, t: float):
        from physics.geometry import rpy_deg_of
        from sim.pose import Pose
        if self.server.error is not None:
            raise RuntimeError(f"physics thread died: {self.server.error!r}") from self.server.error
        p, rb = self.server.body_pose()
        return Pose(p + rb @ self.p_mount, rpy_deg_of(rb @ self.r_mount))

    def positions(self, step: float = 0.05):
        return self.at(0.0).position[None, :]

    def body_at(self, t: float):
        """(position in the tank [m], body FLU -> tank ENU rotation) of the vehicle body, not the sonar.

        The same shape as ``sim.pose.ScriptPose.body_at``, so a sensor mounted on the body (the DVL) can
        ask any pose source the same question.
        """
        if self.server.error is not None:
            raise RuntimeError(f"physics thread died: {self.server.error!r}") from self.server.error
        return self.server.body_pose()

    def body_twist(self):
        """The body twist in ArduPilot FRD, read from the integrator rather than differenced."""
        if self.server.error is not None:
            raise RuntimeError(f"physics thread died: {self.server.error!r}") from self.server.error
        return self.server.body_twist()

    def close(self) -> None:
        self.server.close()


__all__ = ["ArduSubPose", "PhysicsServer", "make_server", "mount", "parse_servo", "reply", "MAGIC_16", "MAGIC_32"]
