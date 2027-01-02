"""ROS 2 node: a split plan made by dyne, shown on /diagnostics (read only).

Reads the output folder of ``dyne partition`` and publishes, once per ``period``:
  dyne/plan            the plan: kind, mode, parts, interfaces, guarantee, fallbacks;
  dyne/plan/part_<n>   each part: device, units, solver, target, memory.

It publishes nothing to MQTT and calls no service. Design: issue #34.

Parameters:
  plan_dir (str, ""): the output folder of ``dyne partition`` (it holds plan.json).
  period (float, 1.0): seconds between publications.
"""

from __future__ import annotations

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node

from . import plan as pl
from .bridge_node import to_diagnostic_array


class PlanMonitorNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("dyne_plan_monitor", **kwargs)
        self.plan_dir = self.declare_parameter("plan_dir", "").value
        period = float(self.declare_parameter("period", 1.0).value)
        self.pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.statuses = self._load()
        self.timer = self.create_timer(period, self.publish)

    def _load(self):
        if not self.plan_dir:
            self.get_logger().error("no plan_dir given")
            return [pl.error_status("no plan_dir given")]
        try:
            plan = pl.load_plan(self.plan_dir)
        except pl.PlanError as e:
            self.get_logger().error(str(e))
            return [pl.error_status(str(e))]
        self.get_logger().info(f"plan from {self.plan_dir}: {len(plan.parts)} parts, {plan.equivalence}")
        return pl.plan_statuses(plan)

    def publish(self) -> None:
        self.pub.publish(to_diagnostic_array(self.statuses, self.get_clock().now().to_msg()))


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
