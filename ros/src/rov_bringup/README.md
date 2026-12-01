# rov_bringup

The ROS 2 side of the real BlueROV2, run inside the BlueOS ROS 2 extension on the Pi (`uw deploy rov`).

| File | What |
|---|---|
| `launch/mavros.launch.py` | MAVROS to ArduSub through BlueOS's internal link (`tcp://127.0.0.1:5777`), namespace `/rov1/mavros` |
| `config/mavros_pluginlists.yaml` | **telemetry only**: every plugin denied, then only reading ones allowed (no `command`, `param`, `setpoint_*`, ...) |
| `config/mavros_pluginlists_control.yaml` | **opt-in, `control:=true`** (M12, `ros/src/station_keeper`): the same plus `manual_control`, `param`, `setpoint_raw` |
| `launch/record.launch.py`, `rov_bringup/record.py` | `ros2 bag record` of a profile |
| `profiles/light.yaml` | IMU, attitude, depth, state, motor PWM; MCAP |
| `config/mcap_light.yaml` | MCAP writer options: **no compression** (zstd costs the Pi's CPU), 1 MiB chunks |
| `launch/bringup.launch.py` | MAVROS + (with `record:=true`) the recording |

```bash
# in the extension's terminal, after `uw deploy rov`
source /root/persistent_ws/ros2_ws/install/setup.bash
ros2 launch rov_bringup bringup.launch.py record:=true      # bags in /root/persistent_ws/bags
```

Nothing here can arm the vehicle or change an ArduSub parameter (tests/test_rov_bringup.py checks the plugin set),
unless `control:=true` is asked for.

## control:=true (M12, the pool only)

`ros2 launch rov_bringup bringup.launch.py control:=true` loads `mavros_pluginlists_control.yaml`: the telemetry set
plus exactly `manual_control` (the sticks), `param` (`SYSID_MYGCS`, the pilot seat) and `setpoint_raw` (msg 86, the
depth target in ALT_HOLD). Still no `command`: arming and modes stay with Cockpit (and the bench). The real ROV's
target (`deploy/targets/rov.example`) does not ask for it; `rov-sim.example` does (`mavros_control: true`).

**MAVROS's system id.** MAVROS 2.10 speaks as 1/191 by default, and so does BlueOS >= 1.5's own router
(`mavlink-server --mavlink-system-id=1 --mavlink-component-id=191`, seen in BlueOS 1.5.0-beta.43). With control the
launch therefore gives MAVROS `system_id` **254** (`system_id:=` to change it; 1 is refused):

- ArduSub 4.5.7 accepts MANUAL_CONTROL only from `SYSID_MYGCS` (`GCS_Mavlink.cpp`), and refreshes its GCS failsafe on
  the HEARTBEAT of **any** component of that system (`GCS_Common.cpp`, `handle_heartbeat`). With `SYSID_MYGCS = 1`
  BlueOS's router (1/191) and camera manager (1/100) would keep that failsafe quiet with the keeper dead.
- With 254 the only heartbeat that counts is MAVROS's (1 Hz, against `FS_GCS_TIMEOUT` 2.5 s), and the only sticks
  that count are the keeper's, which also feed `FS_PILOT_INPUT` (disarm after 3 s without them).

The telemetry default stays MAVROS's own 1/191, unchanged for the real vehicle. On BlueOS >= 1.5 that is the router's
identity too: not tried in the pool (rov-sim runs with control). If the vehicle's BlueOS is 1.5 or later, give the
target a `mavros_system_id` too.

**The link in the pool.** `sim/tools/pool_blueos_setup.py --mavros-endpoint 172.31.250.1:14555` creates the
`uw-ros-mavros` endpoint (udpout) in BlueOS's router; `fcu_url:=udp://:14555@` listens for it. MAVROS then goes
through BlueOS as on the vehicle, and SITL's second output (UDP 14560) stays free for `pool_smoke.py` and the bench.
With ROS on another machine (the Pi), the endpoint points at that machine's IPv4 instead.
