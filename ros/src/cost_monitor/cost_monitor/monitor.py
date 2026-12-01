"""The pool stack's cost in ROS 2 (M12 P7): the sim host's probe, and the machine this node runs on.

    ros2 launch cost_monitor cost_monitor.launch.py [probe_url:=http://127.0.0.1:9022/json] [foxglove:=true]

Once a second it reads the probe's ``/json`` (sim/tools/costprobe.py on the sim host: a parameter, since on the Pi
the sim host is another machine) and publishes:
- ``/sim/cost/diagnostics`` (``diagnostic_msgs/DiagnosticArray``): one status per component, STALE when it has not
  reported for 5 s, WARN above ``cpu_warn_pct``;
- ``/sim/cost/<component>/<metric>`` (``std_msgs/Float32``): every number, for Foxglove's Plot panel
  (``sim/config/foxglove/cost.json``).
The machine it runs on is the component ``ros_host`` (CPU, memory, temperature, this node's own CPU): published here
and also sent to the probe as a ``uwmetrics/1`` datagram (``metrics_addr``, default the probe's host, UDP 9021), so
the probe's page and Cockpit show it too.
"""
from __future__ import annotations

import socket
import urllib.parse

import rclpy
import rclpy.executors
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from std_msgs.msg import Float32

try:
    from cost_monitor import core
except ImportError:                      # pragma: no cover - run as a plain script
    import os as _os
    import sys as _sys
    _sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
    from cost_monitor import core

LEVEL = {0: DiagnosticStatus.OK, 1: DiagnosticStatus.WARN, 2: DiagnosticStatus.ERROR, 3: DiagnosticStatus.STALE}


class CostMonitor(Node):
    def __init__(self):
        super().__init__("cost_monitor")
        self.url = self.declare_parameter("probe_url", "http://127.0.0.1:9022/json").value
        self.prefix = self.declare_parameter("prefix", "/sim/cost").value.rstrip("/")
        self.period = float(self.declare_parameter("period_s", 1.0).value)
        self.warn = float(self.declare_parameter("cpu_warn_pct", 90.0).value)
        addr = self.declare_parameter("metrics_addr", "").value or \
            f"{urllib.parse.urlparse(self.url).hostname or '127.0.0.1'}:9021"
        host, _, port = addr.rpartition(":")
        self.metrics_addr = (host, int(port)) if addr.lower() != "off" else None
        self.pub_diag = self.create_publisher(DiagnosticArray, f"{self.prefix}/diagnostics", 10)
        self.pubs: dict = {}
        self.host = core.HostCost()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0
        self.fail = 0
        self.create_timer(self.period, self._tick)
        self.get_logger().info(f"cost monitor: probe {self.url}, topics under {self.prefix}, this machine -> "
                               f"{self.metrics_addr}")

    def _float(self, comp: str, metric: str, value: float) -> None:
        name = f"{self.prefix}/{core.topic_name(comp, metric)}"
        pub = self.pubs.get(name)
        if pub is None:
            pub = self.pubs[name] = self.create_publisher(Float32, name, 10)
        pub.publish(Float32(data=float(value)))

    def _tick(self) -> None:
        mine = self.host.sample()
        if self.metrics_addr is not None:
            self.seq += 1
            try:
                self.sock.sendto(core.uwmetrics("ros_host", mine, self.seq), self.metrics_addr)
            except OSError:
                pass
        try:
            snap = core.fetch(self.url)
            self.fail = 0
        except (OSError, ValueError) as exc:
            self.fail += 1
            if self.fail in (1, 10) or self.fail % 60 == 0:
                self.get_logger().warning(f"probe {self.url}: {exc}")
            snap = {"components": {}}
        comps = snap.setdefault("components", {})
        comps["ros_host"] = {"kind": "ros_host", "cpu_pct": mine.get("cpu_pct"), "mem_mb": mine.get("mem_mb"),
                             "age_s": 0.0, "metrics": {k: v for k, v in mine.items() if k not in ("cpu_pct", "mem_mb")}}
        for (comp, metric), v in core.scalars(snap).items():
            self._float(comp, metric, v)
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        for name, level, msg, kv in core.rows(snap, self.warn):
            st = DiagnosticStatus(level=LEVEL[level], name=f"cost/{name}", message=msg,
                                  hardware_id=str(snap.get("host", "")) if name != "ros_host" else socket.gethostname())
            st.values = [KeyValue(key=k, value=v) for k, v in kv.items()]
            arr.status.append(st)
        if self.fail:
            arr.status.append(DiagnosticStatus(level=DiagnosticStatus.STALE, name="cost/probe",
                                               message=f"{self.url} unreachable ({self.fail} s)"))
        self.pub_diag.publish(arr)


def main(argv=None) -> None:
    rclpy.init(args=argv)
    node = CostMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
