"""Station keeping without ROS: a horizontal position PID whose output is ArduSub pilot sticks (M12 P8).

The vehicle stays in ALT_HOLD: ArduSub holds depth and heading itself, and takes forward and lateral straight from the
pilot's sticks (``motors.set_forward(channel_forward->norm_input())``). So this module only has to answer: which
sticks produce the horizontal force that brings the vehicle back to its point?

1. **PID in the world frame** (ENU of the estimate), with gains placed from the model: a mass ``m`` (rigid body plus
   added mass, about 20 kg in surge and sway for the Heavy) and the closed-loop poles ``(s^2 + 2 zeta w s + w^2)(s + p)``
   with ``p = integral_ratio * w``. Then ``kd = m (2 zeta w + p)``, ``kp = m (w^2 + 2 zeta w p)``, ``ki = m w^2 p``.
   Default ``w`` 1.0 rad/s, ``zeta`` 0.9, ``p = w / 2``: the plan's 0.5-0.7 rad/s left a peak of 0.5-0.7 m under a
   0.3 m/s current in the closed-loop test, 1.0 rad/s leaves 0.3 m (tests/test_station_keeper.py).
2. **Drag feed-forward**: in a current the vehicle holding its point sits in a flow of speed ``c``, and the quadratic
   drag gives it an extra damping ``d_lin + 2 d_quad |c|`` around that point (130 N s/m in sway at 0.3 m/s, against
   the PID's ``kd`` of 46): the loop becomes overdamped and the integrator takes tens of seconds to null the offset.
   The feed-forward adds that slope back, ``drag_ff * (d_lin + 2 d_quad |c|) * v`` per body axis, with ``c`` the
   water speed whose drag equals the integrator's force, so the poles stay where the gains put them. It is built on
   the integrator's estimate, never on the measured velocity alone: drag cancelled at the ground speed would push a
   vehicle drifting with the water further downstream (a runaway, seen while writing the test).
3. **Force -> stick**, ArduSub's chain inverted (``vehicles/common/mixer.py`` has the forward direction): stick ``v``
   -> output ``v / 1000 * gain`` on each horizontal T200 (two of them reversed), PWM ``1500 + 400 out``, the T200's
   dead band (+-25 us) and power law ``max * c^exponent``, four thrusters at 45 deg. A pure surge or sway demand
   ``out`` gives ``F = 2 cos45 (T_fwd(out) + T_rev(out))``: the forward/reverse asymmetry cancels per axis.
4. **Saturation and anti-windup**: the stick can give at most ``out = gain`` per axis and ArduSub scales the
   horizontal group when ``|out_x| + |out_y| > 1``; the command is scaled as a vector (keeping its direction) and
   the integrator stops growing while saturated in the direction of the error (conditional integration), with
   ``|ki I|`` clamped to ``i_max_frac`` of the force available.

Pure Python (``math`` only): it runs on the extension's Python and on a Pi as it is. The defaults are the Heavy's
(vehicles/bluerov2_heavy/vehicle.yaml), which tests/test_station_keeper.py checks; this package never imports the
simulator.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

#: MANUAL_CONTROL: x, y, r in [-1000, 1000], z (throttle) 0..1000 with 500 = neutral
STICK_MAX = 1000.0
Z_NEUTRAL = 500.0


@dataclass(frozen=True)
class Thrusters:
    """The four vectored horizontal T200s as ArduSub drives them from a pure surge or sway demand."""
    t_fwd_max_n: float = 51.5           # vehicle.yaml t200.thrust_fwd_max_n (16 V)
    t_rev_max_n: float = 40.2           # vehicle.yaml t200.thrust_rev_max_n
    exponent: float = 1.4               # vehicle.yaml t200.curve_exponent
    deadband_us: float = 25.0           # half width: vehicle.yaml t200.deadband_us [1475, 1525]
    pwm_range_us: float = 400.0         # AP_Motors6DOF::calc_thrust_to_pwm, MOT_PWM_MIN/MAX 1100/1900
    cos_mount: float = math.sqrt(0.5)   # the horizontals at 45 deg to the axes
    blend_n: float = 0.5                # below this force the dead-band jump is blended in, so the output is
                                        #   continuous through zero instead of flipping +-deadband on noise

    @property
    def axis_max_n(self) -> float:
        """The force of a full (out = 1) pure surge or sway demand."""
        return 2.0 * self.cos_mount * (self.t_fwd_max_n + self.t_rev_max_n)

    def force_of_out(self, out: float) -> float:
        """Motor output in [-1, 1] of a pure axis demand -> force along that axis [N]."""
        p = min(abs(out), 1.0) * self.pwm_range_us
        if p <= self.deadband_us:
            return 0.0
        c = (p - self.deadband_us) / (self.pwm_range_us - self.deadband_us)
        return math.copysign(self.axis_max_n * c ** self.exponent, out)

    def out_of_force(self, force: float) -> float:
        """The inverse: force [N] -> motor output in [-1, 1]. Past ``blend_n`` the output jumps the dead band, so the
        force is exact; below it the jump is scaled down with the force, which keeps the output continuous through
        zero (a noisy zero force would otherwise flip the sticks between +-deadband)."""
        if force == 0.0:
            return 0.0
        frac = min(abs(force) / self.axis_max_n, 1.0)
        c = frac ** (1.0 / self.exponent)
        jump = self.deadband_us * min(abs(force) / self.blend_n, 1.0) if self.blend_n > 0.0 else self.deadband_us
        p = jump + c * (self.pwm_range_us - self.deadband_us)
        return math.copysign(min(p / self.pwm_range_us, 1.0), force)


@dataclass(frozen=True)
class Drag:
    """The vehicle's own horizontal resistance, body surge and sway (vehicle.yaml damping_linear / _quadratic)."""
    lin: tuple = (13.7, 0.0)            # X_u, Y_v [N s/m] (magnitudes)
    quad: tuple = (141.0, 217.0)        # X_uu, Y_vv [N s^2/m^2]

    def force(self, u: float, v: float) -> tuple:
        return (self.lin[0] * u + self.quad[0] * abs(u) * u, self.lin[1] * v + self.quad[1] * abs(v) * v)

    def slope(self, axis: int, speed: float) -> float:
        """d(drag)/d(speed) at a water speed: the damping the vehicle feels around that operating point."""
        return self.lin[axis] + 2.0 * self.quad[axis] * abs(speed)

    def speed_of(self, axis: int, force: float) -> float:
        """The water speed whose drag along ``axis`` is ``force`` (>= 0)."""
        a, b = self.quad[axis], self.lin[axis]
        if a <= 0.0:
            return force / b if b > 0.0 else 0.0
        return (-b + math.sqrt(b * b + 4.0 * a * abs(force))) / (2.0 * a)


@dataclass(frozen=True)
class Gains:
    kp: float
    ki: float
    kd: float

    @classmethod
    def from_model(cls, mass_kg: float = 20.0, omega_n: float = 1.0, zeta: float = 0.9,
                   integral_ratio: float = 0.5) -> "Gains":
        w, p, m = float(omega_n), float(integral_ratio) * float(omega_n), float(mass_kg)
        return cls(kp=m * (w * w + 2.0 * zeta * w * p), ki=m * w * w * p, kd=m * (2.0 * zeta * w + p))


@dataclass
class Command:
    """One cycle's output. ``x``/``y`` are MANUAL_CONTROL sticks (forward, right); the rest is for diagnostics."""
    x: float = 0.0
    y: float = 0.0
    z: float = Z_NEUTRAL
    r: float = 0.0
    error_world: tuple = (0.0, 0.0)     # target - position, ENU [m]
    force_body: tuple = (0.0, 0.0)      # the force asked for, body forward / left [N]
    saturated: bool = False

    @property
    def error_m(self) -> float:
        return math.hypot(*self.error_world)


NEUTRAL = Command()


@dataclass
class Keeper:
    """Holds a point: ``hold(x, y)`` latches it, ``update(...)`` is one control cycle."""
    gains: Gains = field(default_factory=Gains.from_model)
    thrusters: Thrusters = field(default_factory=Thrusters)
    drag: Drag = field(default_factory=Drag)
    js_gain: float = 0.5                # ArduSub's joystick gain right now (JS_GAIN_DEFAULT at boot)
    drag_ff: float = 1.0
    i_max_frac: float = 0.7
    target: tuple | None = None
    integral: list = field(default_factory=lambda: [0.0, 0.0])

    def hold(self, x: float, y: float) -> None:
        self.target = (float(x), float(y))
        self.integral = [0.0, 0.0]

    def release(self) -> None:
        self.target = None
        self.integral = [0.0, 0.0]

    @property
    def out_limit(self) -> float:
        """The largest motor output a full stick gives on one axis."""
        return min(max(self.js_gain, 0.0), 1.0)

    @property
    def force_limit_n(self) -> float:
        return self.thrusters.force_of_out(self.out_limit)

    def update(self, dt: float, x: float, y: float, yaw: float, vx: float, vy: float) -> Command:
        """One cycle. Position (x, y) and velocity (vx, vy) in the world frame (ENU), yaw from +x towards +y [rad]."""
        if self.target is None:
            return Command()
        g = self.gains
        ex, ey = self.target[0] - x, self.target[1] - y
        fx = g.kp * ex + g.ki * self.integral[0] - g.kd * vx
        fy = g.kp * ey + g.ki * self.integral[1] - g.kd * vy
        c, s = math.cos(yaw), math.sin(yaw)
        fwd, left = c * fx + s * fy, -s * fx + c * fy          # world -> body (forward, left)
        u, v = c * vx + s * vy, -s * vx + c * vy
        if self.drag_ff:
            # the water the integrator is pushing against, per body axis: the speed whose drag is its force
            ix, iy = g.ki * self.integral[0], g.ki * self.integral[1]
            wf, wl = self.drag.speed_of(0, abs(c * ix + s * iy)), self.drag.speed_of(1, abs(-s * ix + c * iy))
            fwd += self.drag_ff * self.drag.slope(0, wf) * u
            left += self.drag_ff * self.drag.slope(1, wl) * v

        ox, oy = self.thrusters.out_of_force(fwd), self.thrusters.out_of_force(left)
        lim = self.out_limit
        scale = 1.0
        if lim <= 0.0:
            scale = 0.0
        else:
            scale = min(scale, lim / abs(ox) if abs(ox) > lim else 1.0, lim / abs(oy) if abs(oy) > lim else 1.0)
            if abs(ox) + abs(oy) > 1.0:                        # ArduSub would scale the horizontal group itself
                scale = min(scale, 1.0 / (abs(ox) + abs(oy)))
        saturated = scale < 1.0 - 1e-9
        ox, oy = ox * scale, oy * scale

        # conditional integration: not while saturated in the direction the error pushes
        for i, (e, f) in enumerate(((ex, fx), (ey, fy))):
            if not saturated or e * f < 0.0:
                self.integral[i] += e * dt
        if g.ki > 0.0:
            i_max = self.i_max_frac * max(self.force_limit_n, 0.0) / g.ki
            n = math.hypot(*self.integral)
            if n > i_max:
                self.integral = [self.integral[0] * i_max / n, self.integral[1] * i_max / n]

        k = STICK_MAX / lim if lim > 0.0 else 0.0
        stick_x = max(-STICK_MAX, min(STICK_MAX, ox * k))
        stick_y = max(-STICK_MAX, min(STICK_MAX, -oy * k))     # MANUAL_CONTROL y is to starboard
        return Command(x=stick_x, y=stick_y, error_world=(ex, ey), force_body=(fwd, left), saturated=saturated)


def yaw_of_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    """Heading [rad] of an ENU orientation quaternion (rotation about +z, from +x towards +y)."""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def body_to_world(yaw: float, u: float, v: float) -> tuple:
    """A body (forward, left) vector into the world (ENU) frame."""
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * u - s * v, s * u + c * v)
