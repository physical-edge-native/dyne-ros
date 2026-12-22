"""The configuration and control services through a real MQTT broker, with a fake device.

The fake device answers on dyne/cfg/<id>/ack as Dyne's firmware does (node-esp32/main/main.c):
device 1 accepts, device 2 rejects, device 3 stays silent. Needs ROS 2, dyne_ros_msgs, paho-mqtt
and mosquitto; skipped where any of them is missing.
"""

import json
import subprocess
import threading
import time
import unittest
import zlib

try:
    import paho.mqtt.client as mqtt
    import rclpy
    from dyne_ros_msgs.srv import Configure, Control
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from std_srvs.srv import Trigger

    from dyne_ros.bridge_node import BridgeNode
except ImportError:
    rclpy = None

from test_broker_replay import MOSQUITTO, free_port, wait_for_port

CONFIG = '{"ver":1,"gen":1789700000,"cluster":{"n_nodes":3,"dt":1e-4},"node":{"idx":1}}'


def make_client():
    if hasattr(mqtt, "CallbackAPIVersion"):
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    return mqtt.Client()


class FakeDevices:
    """Answers configurations like the firmware and records what arrives."""

    def __init__(self, port: int):
        self.received = []  # (topic, payload, retain)
        self.ready = threading.Event()
        self.client = make_client()
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.client.connect("127.0.0.1", port)
        self.client.loop_start()

    def _on_connect(self, client, *args):
        client.subscribe("dyne/cfg/+", qos=1)
        client.subscribe("dyne/ctl/#", qos=1)
        self.ready.set()

    def _on_message(self, client, userdata, msg):
        self.received.append((msg.topic, bytes(msg.payload), bool(msg.retain)))
        parts = msg.topic.split("/")
        if parts[1] != "cfg":
            return
        device = int(parts[2])
        if device == 1:
            gen = json.loads(msg.payload)["gen"]
            ack = {"ok": True, "idx": device, "gen": gen, "crc32": "0x%08X" % zlib.crc32(msg.payload)}
        elif device == 2:
            ack = {"ok": False, "idx": device, "err": "bad bc key: robin"}
        else:
            return  # silent device
        client.publish(f"dyne/cfg/{device}/ack", json.dumps(ack), qos=1)

    def stop(self):
        self.client.loop_stop()
        self.client.disconnect()


@unittest.skipIf(rclpy is None or MOSQUITTO is None, "needs ROS 2, dyne_ros_msgs, paho-mqtt and mosquitto")
class ServicesTest(unittest.TestCase):
    def setUp(self):
        self.port = free_port()
        self.broker = subprocess.Popen([MOSQUITTO, "-p", str(self.port)],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        wait_for_port(self.port)
        self.devices = FakeDevices(self.port)
        self.assertTrue(self.devices.ready.wait(10))
        rclpy.init()
        self.nodes = []
        self.executor = SingleThreadedExecutor()

    def tearDown(self):
        self.executor.shutdown()
        for n in self.nodes:
            n.destroy_node()
        rclpy.shutdown()
        self.devices.stop()
        self.broker.terminate()
        self.broker.wait(timeout=10)

    def start_bridge(self, enable: bool):
        bridge = BridgeNode(parameter_overrides=[Parameter("broker_port", value=self.port),
                                                 Parameter("enable_services", value=enable)])
        caller = rclpy.create_node("service_caller")
        self.nodes += [bridge, caller]
        self.executor.add_node(bridge)
        self.executor.add_node(caller)
        self.assertTrue(bridge.mqtt_connected.wait(10))
        time.sleep(0.3)  # let the broker register the bridge's subscriptions
        return caller

    def call(self, caller, srv_type, name, request, timeout=15.0):
        client = caller.create_client(srv_type, name)
        self.assertTrue(client.wait_for_service(timeout_sec=5.0), f"no service {name}")
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.05)
        self.assertTrue(future.done(), f"{name} did not answer")
        return future.result()

    def configure(self, caller, device, timeout=0.0):
        return self.call(caller, Configure, "/dyne_bridge/configure",
                         Configure.Request(device=device, config_json=CONFIG, timeout=timeout))

    def test_configure(self):
        caller = self.start_bridge(True)
        r = self.configure(caller, 1)
        self.assertTrue(r.accepted, r.error)
        self.assertEqual(r.gen, 1789700000)
        self.assertTrue(r.crc_matches)
        self.assertEqual(r.crc32, "0x%08X" % zlib.crc32(CONFIG.encode()))
        sent = [x for x in self.devices.received if x[0] == "dyne/cfg/1"]
        self.assertEqual(sent[-1][1], CONFIG.encode())  # unchanged bytes

        r = self.configure(caller, 2)
        self.assertEqual((r.accepted, r.error, r.crc_matches), (False, "bad bc key: robin", False))

        start = time.monotonic()
        r = self.configure(caller, 3, timeout=0.5)
        self.assertEqual((r.accepted, r.error), (False, "timeout"))
        self.assertLess(time.monotonic() - start, 5.0)

        r = self.configure(caller, 1, timeout=0.5)
        self.assertTrue(r.accepted)
        bad = self.call(caller, Configure, "/dyne_bridge/configure",
                        Configure.Request(device=1, config_json="not json"))
        self.assertFalse(bad.accepted)
        self.assertIn("not JSON", bad.error)

    def test_configuration_is_retained(self):
        caller = self.start_bridge(True)
        self.assertTrue(self.configure(caller, 1).accepted)
        late = make_client()
        got = []
        late.on_message = lambda c, u, m: got.append((m.payload, m.retain))
        late.connect("127.0.0.1", self.port)
        late.subscribe("dyne/cfg/1", qos=1)
        late.loop_start()
        end = time.monotonic() + 5
        while not got and time.monotonic() < end:
            time.sleep(0.05)
        late.loop_stop()
        late.disconnect()
        self.assertEqual(got, [(CONFIG.encode(), True)])

    def test_control(self):
        caller = self.start_bridge(True)
        r = self.call(caller, Control, "/dyne_bridge/control", Control.Request(device=4, command_json='{"cmd":"report"}'))
        self.assertTrue(r.sent, r.error)
        r = self.call(caller, Control, "/dyne_bridge/control", Control.Request(device=-1, command_json='{"cmd":"stop"}'))
        self.assertTrue(r.sent, r.error)
        r = self.call(caller, Control, "/dyne_bridge/control", Control.Request(device=4, command_json='{"cmd":"ota_fw"}'))
        self.assertFalse(r.sent)
        self.assertIn("not offered", r.error)
        t = self.call(caller, Trigger, "/dyne_bridge/start", Trigger.Request())
        self.assertTrue(t.success, t.message)
        end = time.monotonic() + 5
        while len([x for x in self.devices.received if "/ctl/" in x[0]]) < 3 and time.monotonic() < end:
            time.sleep(0.05)
        ctl = [(t, p) for t, p, _ in self.devices.received if "/ctl/" in t]
        self.assertEqual(ctl, [("dyne/ctl/4", b'{"cmd":"report"}'), ("dyne/ctl/all", b'{"cmd":"stop"}'),
                               ("dyne/ctl/all", b'{"cmd":"start"}')])

    def test_off_by_default(self):
        caller = self.start_bridge(False)
        names = [n for n, _ in caller.get_service_names_and_types()]
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.05)
            names = [n for n, _ in caller.get_service_names_and_types()]
        for s in ("configure", "control", "start", "stop", "report"):
            self.assertNotIn(f"/dyne_bridge/{s}", names)


if __name__ == "__main__":
    unittest.main()
