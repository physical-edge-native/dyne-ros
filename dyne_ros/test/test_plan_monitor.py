"""The plan monitor node publishes a plan on /diagnostics; needs ROS 2 (skipped without it), no broker."""

import pathlib
import time
import unittest

try:
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter

    from dyne_ros.plan_monitor_node import PlanMonitorNode
except ImportError:
    rclpy = None

HEAT3 = pathlib.Path(__file__).parent / "data" / "plans" / "heat3"


@unittest.skipIf(rclpy is None, "ROS 2 is not available")
class PlanMonitorTest(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.executor = SingleThreadedExecutor()
        self.nodes = []

    def tearDown(self):
        self.executor.shutdown()
        for n in self.nodes:
            n.destroy_node()
        rclpy.shutdown()

    def collect(self, plan_dir: str, want: int):
        monitor = PlanMonitorNode(parameter_overrides=[Parameter("plan_dir", value=plan_dir),
                                                       Parameter("period", value=0.1)])
        listener = rclpy.create_node("plan_listener")
        got = {}
        listener.create_subscription(DiagnosticArray, "/diagnostics",
                                     lambda m: got.update({s.name: s for s in m.status}), 10)
        self.nodes += [monitor, listener]
        self.executor.add_node(monitor)
        self.executor.add_node(listener)
        end = time.monotonic() + 10
        while len(got) < want and time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.05)
        return got

    def test_plan(self):
        got = self.collect(str(HEAT3), 4)
        self.assertEqual(sorted(got), ["dyne/plan", "dyne/plan/part_0", "dyne/plan/part_1", "dyne/plan/part_2"])
        self.assertEqual(got["dyne/plan"].level, DiagnosticStatus.OK)
        self.assertEqual(got["dyne/plan"].message, "3 parts on 3 devices, bit_exact")
        self.assertEqual({kv.key: kv.value for kv in got["dyne/plan/part_2"].values}["device"], "shelf")

    def test_missing_plan(self):
        got = self.collect(str(HEAT3 / "does-not-exist"), 1)
        self.assertEqual(got["dyne/plan"].level, DiagnosticStatus.ERROR)
        self.assertIn("cannot read", got["dyne/plan"].message)


if __name__ == "__main__":
    unittest.main()
