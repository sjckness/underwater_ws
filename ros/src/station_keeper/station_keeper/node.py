"""The station keeper's ROS 2 node: ArduSub ALT_HOLD + MANUAL_CONTROL from a horizontal PID (M12 P8).

    ros2 launch station_keeper keeper.launch.py [vehicle:=rov1]
    ros2 param set /rov1/station_keeper mode hold        # off | neutral | hold

It needs MAVROS with the control plugins (``rov_bringup ... control:=true``: manual_control, param, setpoint_raw) and
speaking as its own system id (254 by default, never 1: see rov_bringup/README.md).

**The pilot seat.** ArduSub takes MANUAL_CONTROL only from the system ``SYSID_MYGCS`` names: 255 is Cockpit, ours is
``seat_sysid``. With ``mode`` neutral or hold the node takes the seat: it starts sending neutral sticks at
``rate_hz``, *then* writes ``SYSID_MYGCS = seat_sysid``; with ``mode`` off it gives it back: ``SYSID_MYGCS =
release_sysid`` (Cockpit) first, *then* it stops sending. So there is never a moment with the seat taken and nobody
sending, and only one source of MANUAL_CONTROL counts at a time: ArduSub's pilot-input failsafe (FS_PILOT_INPUT 2,
disarm after FS_PILOT_TIMEOUT 3 s) stays armed and catches a keeper that dies. Cockpit can always disarm: commands
do not depend on SYSID_MYGCS. If the node finds the seat still set to its own id at start (a crash while holding),
it gives it back.

**Modes.** ``neutral``: centred sticks (z 500), which keep ALT_HOLD's depth and heading and let POSHOLD hold its point
(the bench's POSHOLD trials run with the keeper in neutral, so the stick source is the same in every trial).
``hold``: the PID of ``core.py`` on the point latched when hold starts (and again whenever the vehicle comes back to
``require_mode`` armed). The sticks fall back to neutral, keeping the seat, when the estimate is older than
``stale_s``, when the vehicle is disarmed, or when its mode is not ``require_mode``.

**The estimate** is ``odom_topic``, by default ArduSub's EKF3 through MAVROS (``local_position/odom``: ENU pose, body
twist), which fuses the DVL through its BlueOS extension. ``ros/src/dvl_dr`` can replace it later with its own
``/<vehicle>/nav/odom``. ArduSub sends LOCAL_POSITION_NED at SR0_POSITION Hz (3 by default; 10 in pool.parm).

Outputs: ``/<vehicle>/mavros/manual_control/send``; with ``depth_m`` >= 0, ``setpoint_raw/global`` at 1 Hz (msg 86:
in ALT_HOLD only the depth); ``/<vehicle>/keeper/error`` (Vector3Stamped: world x, y error and its norm) at the
control rate; ``/diagnostics`` at 1 Hz.
"""
from __future__ import annotations

import math
import signal
import time

import rclpy
import rclpy.executors
import rclpy.signals
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Vector3Stamped
from mavros_msgs.msg import GlobalPositionTarget, ManualControl, State
from mavros_msgs.srv import ParamSetV2
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray, MultiArrayDimension

try:
    from station_keeper import core
except ImportError:                      # pragma: no cover - run as a plain script
    import os as _os
    import sys as _sys
    _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
    from station_keeper import core

MODES = ("off", "neutral", "hold")
#: a reader that matches MAVROS's BEST_EFFORT sensor topics and its RELIABLE/TRANSIENT_LOCAL state alike
READER = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                    durability=DurabilityPolicy.VOLATILE)
#: GlobalPositionTarget: everything ignored except the altitude (msg 86 in ALT_HOLD sets only the depth target)
DEPTH_ONLY_MASK = 0xFFF & ~GlobalPositionTarget.IGNORE_ALTITUDE & ~GlobalPositionTarget.FORCE


class KeeperNode(Node):
    def __init__(self):
        super().__init__("station_keeper")
        dp = self.declare_parameter
        self.vehicle = dp("vehicle", "rov1").value
        dp("mode", "off")
        dp("odom_topic", "")
        dp("rate_hz", 20.0)
        dp("seat_sysid", 254)
        dp("release_sysid", 255)
        dp("stale_s", 1.0)
        dp("require_mode", "ALT_HOLD")
        dp("depth_m", -1.0)
        for name, val in (("mass_kg", 20.0), ("omega_n", 1.0), ("zeta", 0.9), ("integral_ratio", 0.5),
                          ("drag_ff", 1.0), ("i_max_frac", 0.7), ("js_gain", 0.5), ("t_fwd_max_n", 51.5),
                          ("t_rev_max_n", 40.2), ("exponent", 1.4), ("deadband_us", 25.0)):
            dp(name, val)
        dp("drag_lin", [13.7, 0.0])
        dp("drag_quad", [141.0, 217.0])
        self.keeper = self._build_keeper()
        self.mode = self._p("mode")
        if self.mode not in MODES:
            raise ValueError(f"mode {self.mode!r}: one of {MODES}")

        mav = f"/{self.vehicle}/mavros"
        odom = self._p("odom_topic") or f"{mav}/local_position/odom"
        self.pub_mc = self.create_publisher(ManualControl, f"{mav}/manual_control/send", 10)
        self.pub_depth = self.create_publisher(GlobalPositionTarget, f"{mav}/setpoint_raw/global", 10)
        self.pub_err = self.create_publisher(Vector3Stamped, f"/{self.vehicle}/keeper/error", 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.pub_dbg = self.create_publisher(Float64MultiArray, f"/{self.vehicle}/keeper/debug", 10)
        self.create_subscription(Odometry, odom, self._on_odom, READER)
        self.create_subscription(State, f"{mav}/state", self._on_state, READER)
        self.cli_set = self.create_client(ParamSetV2, f"{mav}/param/set")
        self.cli_get = self.create_client(GetParameters, f"{mav}/param/get_parameters")

        self.odom = None                 # (x, y, yaw, vx, vy) world ENU
        self.odom_t = -math.inf          # monotonic time of the last estimate
        self.fcu = State()
        self.seat = "free"               # free | taking | held | giving
        self.pending = None              # the outstanding SYSID_MYGCS future
        self.next_try = 0.0
        self.last = core.NEUTRAL
        self.reason = "off"
        self.startup_checked = False
        self.t_depth = 0.0
        self.add_on_set_parameters_callback(self._on_params)
        self.create_timer(1.0 / float(self._p("rate_hz")), self._tick)
        self.create_timer(1.0, self._diagnostics)
        self.get_logger().info(f"station keeper: odometry {odom}, seat sysid {self._p('seat_sysid')}, mode {self.mode}")

    # ---------------------------------------------------------------------------------------- parameters
    def _p(self, name):
        return self.get_parameter(name).value

    def _build_keeper(self, over: dict | None = None) -> core.Keeper:
        v = {n: self._p(n) for n in ("mass_kg", "omega_n", "zeta", "integral_ratio", "drag_ff", "i_max_frac", "js_gain",
                                     "t_fwd_max_n", "t_rev_max_n", "exponent", "deadband_us", "drag_lin", "drag_quad")}
        v.update(over or {})
        return core.Keeper(
            gains=core.Gains.from_model(v["mass_kg"], v["omega_n"], v["zeta"], v["integral_ratio"]),
            thrusters=core.Thrusters(t_fwd_max_n=v["t_fwd_max_n"], t_rev_max_n=v["t_rev_max_n"], exponent=v["exponent"],
                                     deadband_us=v["deadband_us"]),
            drag=core.Drag(lin=tuple(v["drag_lin"]), quad=tuple(v["drag_quad"])),
            js_gain=v["js_gain"], drag_ff=v["drag_ff"], i_max_frac=v["i_max_frac"])

    def _on_params(self, params) -> SetParametersResult:
        over = {}
        for p in params:
            if p.name == "mode":
                if p.value not in MODES:
                    return SetParametersResult(successful=False, reason=f"mode: one of {MODES}")
            elif p.name in ("vehicle", "odom_topic", "rate_hz"):
                return SetParametersResult(successful=False, reason=f"{p.name} is fixed at start")
            else:
                over[p.name] = p.value
        for p in params:
            if p.name == "mode" and p.value != self.mode:
                self.get_logger().info(f"mode {self.mode} -> {p.value}")
                self.mode = p.value
                self.keeper.release()
        if set(over) & {"mass_kg", "omega_n", "zeta", "integral_ratio", "drag_ff", "i_max_frac", "js_gain",
                        "t_fwd_max_n", "t_rev_max_n", "exponent", "deadband_us", "drag_lin", "drag_quad"}:
            target = self.keeper.target
            self.keeper = self._build_keeper(over)
            if target is not None:
                self.keeper.hold(*target)
        return SetParametersResult(successful=True)

    # ---------------------------------------------------------------------------------------- inputs
    def _on_odom(self, m: Odometry) -> None:
        q = m.pose.pose.orientation
        yaw = core.yaw_of_quaternion(q.x, q.y, q.z, q.w)
        vx, vy = core.body_to_world(yaw, m.twist.twist.linear.x, m.twist.twist.linear.y)   # odom twist: body frame
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y, yaw, vx, vy)
        self.odom_t = time.monotonic()

    def _on_state(self, m: State) -> None:
        if (m.armed, m.mode) != (self.fcu.armed, self.fcu.mode):
            self.keeper.release()                       # re-latch the point when the vehicle comes back
        if self.fcu.connected and not m.connected and self.seat in ("held", "giving"):
            # an autopilot that went away (a reboot: SITL recreated) comes back with its own SYSID_MYGCS: take the
            # seat again when it is back, if still engaged. A reboot shorter than MAVROS's conn_timeout (10 s) is
            # not seen here: then set the mode off and on again (sim/tools/bench.py does after every SITL restart).
            self.get_logger().warning("the autopilot is gone: the seat goes with it")
            self.seat = "free"
        self.fcu = m

    # ---------------------------------------------------------------------------------------- the seat
    def _set_seat(self, sysid: int, now: float) -> None:
        if not self.cli_set.service_is_ready():
            self.next_try = now + 1.0
            return
        req = ParamSetV2.Request()
        req.force_set = False
        req.param_id = "SYSID_MYGCS"
        req.value = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=int(sysid))
        self.pending = (self.cli_set.call_async(req), int(sysid))

    def _seat_step(self, now: float) -> None:
        if self.pending is not None:
            fut, want = self.pending
            if not fut.done():
                return
            self.pending = None
            res = fut.result()
            got = res.value.integer_value if res is not None else None
            if res is None or not res.success or got != want:
                self.get_logger().warning(f"SYSID_MYGCS={want} not confirmed (got {got}); retrying")
                self.next_try = now + 1.0
                return
            self.seat = "held" if self.seat == "taking" else "free"
            self.get_logger().info(f"SYSID_MYGCS = {want}: the seat is {'ours' if self.seat == 'held' else 'Cockpit’s'}")
            return
        if now < self.next_try:
            return
        engaged = self.mode in ("neutral", "hold")
        if engaged and self.seat in ("free", "giving"):
            self.seat = "taking"                        # sticks first: the request goes out two ticks later
            self.next_try = now + 2.0 / float(self._p("rate_hz"))
        elif not engaged and self.seat in ("held", "taking"):
            self.seat = "giving"
            self._set_seat(self._p("release_sysid"), now)
        elif self.seat in ("taking", "giving") and self.pending is None:
            self._set_seat(self._p("seat_sysid") if self.seat == "taking" else self._p("release_sysid"), now)

    def _startup_check(self) -> None:
        """Once: a seat still set to our own id with mode off is a leftover of a keeper that died holding it."""
        if self.startup_checked or not self.cli_get.service_is_ready():
            return
        self.startup_checked = True
        req = GetParameters.Request(names=["SYSID_MYGCS"])

        def done(fut):
            res = fut.result()
            if res is None or not res.values or res.values[0].type != ParameterType.PARAMETER_INTEGER:
                return
            if res.values[0].integer_value == int(self._p("seat_sysid")) and self.mode == "off" and self.seat == "free":
                self.get_logger().warning("SYSID_MYGCS is still ours from an earlier run: giving the seat back")
                self.seat = "held"
        self.cli_get.call_async(req).add_done_callback(done)

    # ---------------------------------------------------------------------------------------- the loop
    def _tick(self) -> None:
        now = time.monotonic()
        self._startup_check()
        self._seat_step(now)
        if self.seat == "free" and self.pending is None:
            self.last, self.reason = core.NEUTRAL, "off"
            return                                      # not ours: Cockpit's sticks count
        cmd, reason = core.NEUTRAL, "neutral"
        if self.mode == "hold":
            age = now - self.odom_t
            if self.odom is None or age > float(self._p("stale_s")):
                reason = f"estimate stale ({age:.1f} s)" if self.odom is not None else "no estimate"
                self.keeper.release()
            elif not self.fcu.armed:
                reason = "disarmed"
            elif self.fcu.mode != self._p("require_mode"):
                reason = f"mode {self.fcu.mode}, not {self._p('require_mode')}"
            elif self.seat != "held":
                reason = "taking the seat"
            else:
                x, y, yaw, vx, vy = self.odom
                if self.keeper.target is None:
                    self.keeper.hold(x, y)
                    self.get_logger().info(f"holding ({x:.2f}, {y:.2f})")
                cmd = self.keeper.update(1.0 / float(self._p("rate_hz")), x, y, yaw, vx, vy)
                self._debug(cmd, x, y, yaw, vx, vy)
                reason = "holding" + (" (saturated)" if cmd.saturated else "")
                self._send_depth(now)
        self.last, self.reason = cmd, reason
        self._send(cmd)

    def _send(self, cmd: core.Command) -> None:
        m = ManualControl()
        m.header.stamp = self.get_clock().now().to_msg()
        m.x, m.y, m.z, m.r = float(round(cmd.x)), float(round(cmd.y)), float(cmd.z), float(cmd.r)
        m.buttons = 0
        self.pub_mc.publish(m)
        if self.keeper.target is not None:
            e = Vector3Stamped()
            e.header.stamp = m.header.stamp
            e.header.frame_id = "map"
            e.vector.x, e.vector.y, e.vector.z = cmd.error_world[0], cmd.error_world[1], cmd.error_m
            self.pub_err.publish(e)

    #: the columns of /<vehicle>/keeper/debug, one row per control cycle in hold
    DEBUG = ("x", "y", "yaw", "vx", "vy", "err_x", "err_y", "force_fwd", "force_left", "stick_x", "stick_y",
             "integral_fx", "integral_fy", "saturated")

    def _debug(self, cmd: core.Command, x, y, yaw, vx, vy) -> None:
        g = self.keeper.gains
        m = Float64MultiArray()
        m.layout.dim = [MultiArrayDimension(label=",".join(self.DEBUG), size=len(self.DEBUG), stride=len(self.DEBUG))]
        m.data = [float(v) for v in (x, y, yaw, vx, vy, cmd.error_world[0], cmd.error_world[1], cmd.force_body[0],
                                     cmd.force_body[1], cmd.x, cmd.y, g.ki * self.keeper.integral[0],
                                     g.ki * self.keeper.integral[1], cmd.saturated)]
        self.pub_dbg.publish(m)

    def _send_depth(self, now: float) -> None:
        depth = float(self._p("depth_m"))
        if depth < 0.0 or now - self.t_depth < 1.0:
            return
        self.t_depth = now
        m = GlobalPositionTarget()
        m.header.stamp = self.get_clock().now().to_msg()
        m.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
        m.type_mask = DEPTH_ONLY_MASK
        m.altitude = -depth                             # ArduSub: z target = alt above the EKF origin (the surface)
        self.pub_depth.publish(m)

    def _diagnostics(self) -> None:
        age = time.monotonic() - self.odom_t
        st = DiagnosticStatus(name=f"{self.vehicle}/station_keeper", hardware_id=self.vehicle)
        held = self.seat == "held"
        st.level = DiagnosticStatus.OK if (self.mode == "off" or (held and self.reason.startswith(("holding", "neutral")))) \
            else DiagnosticStatus.WARN
        st.message = f"{self.mode}: {self.reason}"
        c = self.last
        g = self.keeper.gains
        kv = {"mode": self.mode, "seat": self.seat, "fcu_mode": self.fcu.mode, "armed": str(self.fcu.armed),
              "estimate_age_s": f"{age:.2f}" if math.isfinite(age) else "none",
              "error_m": f"{c.error_m:.3f}", "stick_x": f"{c.x:.0f}", "stick_y": f"{c.y:.0f}",
              "saturated": str(c.saturated),
              "integral_force_n": f"{g.ki * math.hypot(*self.keeper.integral):.1f}",
              "target": "none" if self.keeper.target is None else f"{self.keeper.target[0]:.2f},{self.keeper.target[1]:.2f}"}
        st.values = [KeyValue(key=k, value=v) for k, v in kv.items()]
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        arr.status = [st]
        self.pub_diag.publish(arr)

    def give_back(self, timeout_s: float = 3.0) -> None:
        """On shutdown: if the seat is ours, hand it to Cockpit before the sticks stop."""
        if self.seat == "free" or not self.cli_set.service_is_ready():
            return
        self.mode = "off"
        end = time.monotonic() + timeout_s
        while self.seat != "free" and time.monotonic() < end:
            self._seat_step(time.monotonic())
            if self.seat != "free":
                self._send(core.NEUTRAL)
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.seat != "free":
            self.get_logger().error("could not give the seat back: set SYSID_MYGCS 255 from Cockpit or BlueOS")


def _interrupt(signum, frame):
    raise KeyboardInterrupt


def main(argv=None) -> None:
    # rclpy's own handlers would shut the context down on SIGINT before the seat is given back: handle both signals
    # here (ros2 launch sends SIGINT, then SIGTERM; docker stop sends SIGTERM) and release with the context alive
    rclpy.init(args=argv, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)
    node = KeeperNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            if rclpy.ok():
                node.give_back()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
