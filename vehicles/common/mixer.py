"""ArduSub's motor mixer (AP_Motors6DOF) and its pilot-stick mapping, for host tests and the bench: numpy only.

What ArduSub does between a MANUAL_CONTROL message and the eight PWMs SITL sends to our physics, copied from tag
ArduSub-4.5.7 (commit 30257f01185471ab4c1ac544e47d1b4437e44c98):

- ``ArduSub/joystick.cpp``, ``transform_manual_control_to_rc_override``: stick x, y, r in [-1000, 1000] become RC
  overrides ``1500 + v * 0.4 * gain`` [us] (``gain`` = the joystick gain, ``JS_GAIN_DEFAULT`` 0.5 at boot, changed by
  the gain buttons), throttle z in [0, 1000] ``(z - 500) * 0.8 * gain * JS_THR_GAIN`` around 1500;
- the RC channel's ``norm_input()`` maps 1100..1500..1900 to -1..0..1 (no dead zone), and in STABILIZE / ALT_HOLD /
  POSHOLD the forward and lateral channels go straight to ``motors.set_forward`` / ``set_lateral``;
- ``libraries/AP_Motors/AP_Motors6DOF.cpp``, ``output_armed_stabilizing_vectored_6dof``: roll, pitch and throttle mix
  into the verticals and yaw, forward and lateral into the horizontals, each group normalised by its own largest
  output only when that exceeds 1; ``calc_thrust_to_pwm`` = ``1500 + out * 400``.

The factor tables are the ones ``tests/rov/test_motor_map.py`` checks our vehicle files against.
"""
from __future__ import annotations

import numpy as np

#: column order of the factor tables
DEMANDS = ("roll", "pitch", "yaw", "climb", "forward", "lateral")

#: AP_Motors6DOF SUB_FRAME_VECTORED_6DOF (the Heavy): motor n = row n-1
VECTORED_6DOF = np.array([
    [0, 0, 1, 0, -1, 1],
    [0, 0, -1, 0, -1, -1],
    [0, 0, -1, 0, 1, 1],
    [0, 0, 1, 0, 1, -1],
    [1, -1, 0, -1, 0, 0],
    [-1, -1, 0, -1, 0, 0],
    [1, 1, 0, -1, 0, 0],
    [-1, 1, 0, -1, 0, 0],
], float)
#: SUB_FRAME_VECTORED (the standard BlueROV2, six motors)
VECTORED = np.vstack([VECTORED_6DOF[:4], [[1, 0, 0, -1, 0, 0], [-1, 0, 0, -1, 0, 0]]])

FRAMES = {"vectored_6dof": VECTORED_6DOF, "vectored": VECTORED}

#: AP_Motors6DOF::calc_thrust_to_pwm with MOT_PWM_MIN/MAX 1100/1900
PWM_MID, PWM_RANGE = 1500.0, 400.0


def mix(factors: np.ndarray, roll=0.0, pitch=0.0, yaw=0.0, climb=0.0, forward=0.0, lateral=0.0) -> np.ndarray:
    """Motor outputs in [-1, 1], ``output_armed_stabilizing_vectored_6dof``: the vertical group (roll, pitch, climb)
    and the horizontal group (yaw, forward, lateral) are each scaled down only when their largest output exceeds 1."""
    f = np.asarray(factors, float)
    rpt = f[:, 0] * roll + f[:, 1] * pitch + f[:, 3] * climb
    yfl = f[:, 2] * yaw + f[:, 4] * forward + f[:, 5] * lateral
    rpt_max = max(1.0, float(np.max(np.abs(rpt))))
    yfl_max = max(1.0, float(np.max(np.abs(yfl))))
    return np.clip(rpt / rpt_max + yfl / yfl_max, -1.0, 1.0)


def pwm(out) -> np.ndarray:
    """``calc_thrust_to_pwm``: motor output in [-1, 1] -> PWM [us]."""
    return PWM_MID + PWM_RANGE * np.clip(np.asarray(out, float), -1.0, 1.0)


def stick_to_norm(v: float, gain: float) -> float:
    """A pilot stick x, y or r in [-1000, 1000] -> the channel's ``norm_input()`` in [-1, 1]: the RC override is
    ``1500 + v * 0.4 * gain`` clipped to 1100..1900, and the channel spans +-400 us."""
    rc = float(np.clip(PWM_MID + v * 0.4 * gain, 1100.0, 1900.0))
    return (rc - PWM_MID) / PWM_RANGE
