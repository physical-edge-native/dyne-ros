"""The plan monitor node publishes a plan on /diagnostics; needs ROS 2 (skipped without it), no broker."""

import pathlib
import time
import unittest

try:
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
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

    def collect(self, plan_dir: str, want: int, devices: str = "", feed=None, until=None):
        monitor = PlanMonitorNode(parameter_overrides=[Parameter("plan_dir", value=plan_dir),
                                                       Parameter("devices", value=devices),
                                                       Parameter("period", value=0.1)])
        listener = rclpy.create_node("plan_listener")
        got = {}
        listener.create_subscription(DiagnosticArray, "/diagnostics",
                                     lambda m: got.update({s.name: s for s in m.status}), 10)
        self.nodes += [monitor, listener]
        self.executor.add_node(monitor)
        self.executor.add_node(listener)
        bridge = listener.create_publisher(DiagnosticArray, "/diagnostics", 10) if feed else None
        end = time.monotonic() + 10
        next_feed = 0.0
        while time.monotonic() < end and (len(got) < want or (until and not until(got))):
            if bridge and time.monotonic() >= next_feed:  # as the bridge would: now and then, not in a flood
                bridge.publish(feed)
                next_feed = time.monotonic() + 0.5
            self.executor.spin_once(timeout_sec=0.05)
        return got

    def test_plan(self):
        got = self.collect(str(HEAT3), 4)
        self.assertEqual(sorted(got), ["dyne/plan", "dyne/plan/part_0", "dyne/plan/part_1", "dyne/plan/part_2"])
        self.assertEqual(got["dyne/plan"].level, DiagnosticStatus.OK)
        self.assertEqual(got["dyne/plan"].message, "3 parts on 3 devices, bit_exact")
        self.assertEqual({kv.key: kv.value for kv in got["dyne/plan/part_2"].values}["device"], "shelf")
        self.assertEqual(got["dyne/plan/part_2"].level, DiagnosticStatus.WARN)  # no device numbers given

    def test_device_states(self):
        """Entries as the bridge publishes them (recorded form), fed to /diagnostics."""
        def entry(n, level, message, values):
            return DiagnosticStatus(level=level, name=f"dyne/node/{n}", message=message, hardware_id=f"dyne-node-{n}",
                                    values=[KeyValue(key=k, value=v) for k, v in values])
        feed = DiagnosticArray(status=[
            entry(1, DiagnosticStatus.OK, "running", [("state", "running"), ("idx", "0"), ("step", "500")]),
            entry(3, DiagnosticStatus.OK, "done", [("state", "done"), ("idx", "2"), ("crc32", "0xE834131E")]),
            entry(3, DiagnosticStatus.OK, "health", []),  # a /health entry has another name and is not taken
        ])
        feed.status[2].name = "dyne/node/3/health"
        got = self.collect(str(HEAT3), 4, devices="desk=1,lab=2,shelf=3", feed=feed,
                           until=lambda g: "device 3" in getattr(g.get("dyne/plan/part_2"), "message", ""))
        p0, p1, p2 = got["dyne/plan/part_0"], got["dyne/plan/part_1"], got["dyne/plan/part_2"]
        self.assertEqual((p0.level, p0.message), (DiagnosticStatus.OK, "on desk: 99 units; device 1: running"))
        self.assertEqual(p1.level, DiagnosticStatus.STALE)
        self.assertEqual(p2.message, "on shelf: 10 units; device 3: done")
        self.assertEqual({kv.key: kv.value for kv in p2.values}["reported_crc32"], "0xE834131E")

    def test_missing_plan(self):
        got = self.collect(str(HEAT3 / "does-not-exist"), 1)
        self.assertEqual(got["dyne/plan"].level, DiagnosticStatus.ERROR)
        self.assertIn("cannot read", got["dyne/plan"].message)


if __name__ == "__main__":
    unittest.main()
