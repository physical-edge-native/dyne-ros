"""ROS 2 node: a split plan made by dyne, shown on /diagnostics (read only).

Reads the output folder of ``dyne partition`` (only plan.json) and publishes, once per ``period``:
  dyne/plan            the plan: kind, mode, parts, interfaces, guarantee, fallbacks;
  dyne/plan/part_<n>   each part: device, units, solver, target, memory, and the state of the device that runs
                       it, as the bridge publishes it on /diagnostics (dyne/node/<number>); a crc32 the device
                       reports is shown as reported, not judged.

It publishes nothing to MQTT and calls no service. Design: issue #34.

Parameters:
  plan_dir (str, ""): the output folder of ``dyne partition`` (it holds plan.json).
  devices (str, ""): which MQTT device number runs which plan device, e.g. "desk=1,lab=2,shelf=3".
  period (float, 1.0): seconds between publications.
"""

from __future__ import annotations

import re
import threading

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node

from . import plan as pl
from . import status as st
from .bridge_node import to_diagnostic_array

DEVICE_ENTRY = re.compile(r"dyne/node/(\d+)")


class PlanMonitorNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("dyne_plan_monitor", **kwargs)
        self.plan_dir = self.declare_parameter("plan_dir", "").value
        devices_text = self.declare_parameter("devices", "").value
        period = float(self.declare_parameter("period", 1.0).value)
        self.pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.lock = threading.Lock()
        self.states: dict[int, pl.DeviceState] = {}
        self.plan, self.error = None, ""
        self.devices: dict[str, int] = {}
        self._load(devices_text)
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 50)
        self.timer = self.create_timer(period, self.publish)

    def _load(self, devices_text: str) -> None:
        if not self.plan_dir:
            self.error = "no plan_dir given"
        else:
            try:
                self.plan = pl.load_plan(self.plan_dir)
                self.devices = pl.parse_devices(devices_text)
            except pl.PlanError as e:
                self.error = str(e)
        if self.error:
            self.get_logger().error(self.error)
            return
        self.unknown = pl.unknown_devices(self.plan, self.devices)
        if self.unknown:
            self.get_logger().warning(f"devices not in the plan: {', '.join(self.unknown)}")
        self.get_logger().info(f"plan from {self.plan_dir}: {len(self.plan.parts)} parts, {self.plan.equivalence}")

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        with self.lock:
            for s in msg.status:
                m = DEVICE_ENTRY.fullmatch(s.name)
                if m:
                    level = s.level[0] if isinstance(s.level, (bytes, bytearray)) else int(s.level)
                    self.states[int(m.group(1))] = pl.DeviceState(
                        level, s.message, tuple((kv.key, kv.value) for kv in s.values))

    def statuses(self) -> list[st.DeviceStatus]:
        if self.error:
            return [pl.error_status(self.error)]
        summary = pl.plan_statuses(self.plan)[0]
        if self.unknown:
            summary = st.DeviceStatus(summary.device, summary.kind, st.WARN,
                                      summary.message + f"; devices not in the plan: {', '.join(self.unknown)}",
                                      summary.values)
        with self.lock:
            parts = pl.part_statuses(self.plan, self.devices, dict(self.states))
        return [summary] + parts

    def publish(self) -> None:
        self.pub.publish(to_diagnostic_array(self.statuses(), self.get_clock().now().to_msg()))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PlanMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
