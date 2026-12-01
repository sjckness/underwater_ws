# station_keeper

M12 P8: holds the BlueROV2 Heavy on a point with ArduSub in ALT_HOLD, sending pilot sticks (MANUAL_CONTROL) through
MAVROS. ArduSub keeps depth and heading; the keeper only does the horizontal plane. Pure Python (rclpy), no import of
the simulator: it runs in the BlueOS ROS 2 extension on linus (`rov-sim`) and, later, on a Raspberry Pi.

| File | What |
|---|---|
| `station_keeper/core.py` | without ROS: PID with anti-windup and drag feed-forward, force -> stick through ArduSub's chain |
| `station_keeper/node.py` | the node: modes, the pilot seat (`SYSID_MYGCS`), watchdog, diagnostics |
| `config/keeper.yaml` | the defaults (the Heavy's model) |
| `launch/keeper.launch.py` | `ros2 launch station_keeper keeper.launch.py [vehicle:=rov1] [mode:=off]` |

Needs MAVROS with the control plugins, speaking as its own system (254): `rov_bringup bringup.launch.py control:=true`
(rov_bringup/README.md). In the pool `uw deploy rov-sim --start` launches both (`deploy/targets/rov-sim.example`).

```bash
ros2 param set /rov1/station_keeper mode neutral   # take the seat: centred sticks, then SYSID_MYGCS = 254
ros2 param set /rov1/station_keeper mode hold      # hold the point where the vehicle is (ALT_HOLD, armed)
ros2 param set /rov1/station_keeper mode off       # give the seat back: SYSID_MYGCS = 255 (Cockpit), then stop
```

From the sim host (linus) the keeper in the rov-sim container is reached with `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`
(`sim/tools/keeperctl.py` says why). `sim/tools/keeper_smoke.py` flies it end to end.

**The pilot seat.** ArduSub takes the sticks only from `SYSID_MYGCS`. Engaging: sticks first, then `SYSID_MYGCS = 254`;
releasing: `SYSID_MYGCS = 255` first, then the sticks stop. One source counts at a time, so `FS_PILOT_INPUT` (disarm
3 s after the last stick message) stays on and catches a keeper that dies; Cockpit can always disarm (commands do not
depend on `SYSID_MYGCS`). A keeper killed while holding leaves `SYSID_MYGCS = 254` behind: the vehicle disarms after
3 s, Cockpit's sticks are ignored until `SYSID_MYGCS` is set back to 255 (BlueOS parameter page, Cockpit, or a keeper
restarted with mode off, which gives it back by itself).

**An autopilot reboot** brings `SYSID_MYGCS` back to its stored value (255). If MAVROS notices (no heartbeat for its
`conn_timeout`, 10 s) the keeper forgets the seat and takes it again; a shorter reboot (SITL recreated in a few
seconds) goes unnoticed: set the mode off and on again (`sim/tools/bench.py` does after every SITL restart).

**Modes.** `neutral`: centred sticks (x = y = r = 0, z = 500): ALT_HOLD keeps depth and heading, POSHOLD holds its point
(the bench uses it for POSHOLD trials). `hold`: the PID on the point latched when hold starts, and again whenever the
vehicle comes back to ALT_HOLD armed. The sticks fall back to neutral, keeping the seat, if the estimate is older than
`stale_s` (1 s), the vehicle is disarmed or not in `require_mode`.

**The estimate.** `odom_topic`, default ArduSub's EKF3 through MAVROS (`/rov1/mavros/local_position/odom`), which fuses
the DVL through its BlueOS extension. ArduSub sends it at `SR0_POSITION` Hz: 3 by default, 10 in the pool's
`pool.parm`. `ros/src/dvl_dr` can replace it with its own `/rov1/nav/odom` once a DVL driver publishes in ROS (P6).

**The controller** (`core.py` has the derivation):
- PID in the world frame, gains from the model: mass 20 kg (rigid + added, surge and sway), poles
  `(s² + 2ζω s + ω²)(s + ω/2)` with ω = 1.0 rad/s, ζ = 0.9: kp 38, ki 10, kd 46.
- Drag feed-forward: the extra damping a vehicle feels around its point in a current (`d_lin + 2 d_quad |c|`, with `c`
  from the integrator) is added back, so the integrator nulls the offset in seconds instead of tens of seconds.
- Force -> stick: ArduSub's stick (`x · 0.4 · gain` µs), AP_Motors6DOF, PWM, the T200 dead band and power law,
  inverted. `js_gain` must be ArduSub's joystick gain at that moment: `JS_GAIN_DEFAULT` (0.5) at boot, the bench sets
  1.0; the gain buttons of a gamepad change it in ArduSub and the keeper does not know.
- Anti-windup: the command is scaled as a vector at saturation, the integrator stops growing towards the error while
  saturated and is clamped to 70 % of the force a full stick gives.

`tests/test_station_keeper.py` closes the loop with our own vehicle model and ArduSub's mixer: 0.3 m/s from any side,
steady RMS 1-2 cm, peak 0.1-0.3 m; 0.6 m/s from the side saturates and still recovers.

**Outputs.** `/rov1/mavros/manual_control/send` (20 Hz), `/rov1/mavros/setpoint_raw/global` (with `depth_m` >= 0,
1 Hz), `/rov1/keeper/error` (`Vector3Stamped`: x, y error in the map frame, z = its norm), `/diagnostics` (1 Hz).
