"""The whole chain without devices: device statuses on a real MQTT broker -> bridge -> plan monitor.

Needs ROS 2, paho-mqtt and mosquitto; skipped where any of them is missing.
"""

import pathlib
import subprocess
import time
import unittest

try:
    import paho.mqtt.publish as mqtt_publish
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter

    from dyne_ros.bridge_node import BridgeNode
    from dyne_ros.plan_monitor_node import PlanMonitorNode
except ImportError:
    rclpy = None

from test_broker_replay import MOSQUITTO, free_port, wait_for_port

HEAT3 = pathlib.Path(__file__).parent / "data" / "plans" / "heat3"


@unittest.skipIf(rclpy is None or MOSQUITTO is None, "needs ROS 2, paho-mqtt and mosquitto")
class PlanMonitorBrokerTest(unittest.TestCase):
    def setUp(self):
        self.port = free_port()
        self.broker = subprocess.Popen([MOSQUITTO, "-p", str(self.port)],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        wait_for_port(self.port)
        rclpy.init()
        self.bridge = BridgeNode(parameter_overrides=[Parameter("broker_port", value=self.port)])
        self.monitor = PlanMonitorNode(parameter_overrides=[
            Parameter("plan_dir", value=str(HEAT3)),
            Parameter("devices", value="desk=1,lab=2,shelf=3"),
            Parameter("period", value=0.1),
        ])
        self.listener = rclpy.create_node("plan_broker_listener")
        self.got = {}
        self.listener.create_subscription(DiagnosticArray, "/diagnostics",
                                          lambda m: self.got.update({s.name: s for s in m.status}), 50)
        self.executor = SingleThreadedExecutor()
        for n in (self.bridge, self.monitor, self.listener):
            self.executor.add_node(n)

    def tearDown(self):
        self.executor.shutdown()
        for n in (self.bridge, self.monitor, self.listener):
            n.destroy_node()
        rclpy.shutdown()
        self.broker.terminate()
        self.broker.wait(timeout=10)

    def test_chain(self):
        self.assertTrue(self.bridge.mqtt_connected.wait(10))
        time.sleep(0.3)
        mqtt_publish.multiple([
            {"topic": "dyne/node/1/status", "payload": '{"state":"running","idx":0,"up_s":40,"step":500}',
             "qos": 1, "retain": True},
            {"topic": "dyne/node/3/status",
             "payload": '{"state":"done","idx":2,"up_s":60,"wire":2,"crc32":"0xE834131E","sent":1500}',
             "qos": 1, "retain": True},
        ], hostname="127.0.0.1", port=self.port)

        def arrived():
            p0, p2 = self.got.get("dyne/plan/part_0"), self.got.get("dyne/plan/part_2")
            return p0 is not None and p2 is not None and "device 1" in p0.message and "device 3" in p2.message

        end = time.monotonic() + 10
        while not arrived() and time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.05)
        self.assertTrue(arrived(), f"entries: {sorted(self.got)}")
        p0, p1, p2 = (self.got[f"dyne/plan/part_{i}"] for i in range(3))
        self.assertEqual((p0.level, p0.message), (DiagnosticStatus.OK, "on desk: 99 units; device 1: running"))
        self.assertEqual(p1.level, DiagnosticStatus.STALE)
        v2 = {kv.key: kv.value for kv in p2.values}
        self.assertEqual((v2["device.state"], v2["reported_crc32"]), ("done", "0xE834131E"))


if __name__ == "__main__":
    unittest.main()
