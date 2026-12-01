# cost_monitor

M12 P7: the pool stack's computational cost in ROS 2. Pure Python (rclpy, stdlib), no import of the simulator: it runs
in the BlueOS ROS 2 extension on linus (`rov-sim`) and later on the Raspberry Pi.

| File | What |
|---|---|
| `cost_monitor/core.py` | without ROS: the probe's JSON into diagnostic rows and scalars, this machine's cost, the `uwmetrics/1` datagram |
| `cost_monitor/monitor.py` | the node: `/sim/cost/diagnostics`, `/sim/cost/<component>/<metric>` (Float32) |
| `launch/cost_monitor.launch.py` | the node and a Foxglove bridge on **8766** (`foxglove:=false` to leave it out) |

```bash
ros2 launch cost_monitor cost_monitor.launch.py probe_url:=http://<sim host>:9022/json
```

It reads `sim/tools/costprobe.py`'s `/json` on the sim host once a second (`probe_url`; on linus the default
`http://127.0.0.1:9022/json`). The machine it runs on becomes the component `ros_host` (CPU over all cores in % of one
core, memory, temperature, this node's own CPU), published here and sent back to the probe as a `uwmetrics/1`
datagram on UDP 9021 (`metrics_addr`), so the probe's page and Cockpit show it too.

Foxglove: `ws://<this machine>:8766` and the layouts in `sim/config/foxglove/` (docs/pool.md, "Costo computazionale").
