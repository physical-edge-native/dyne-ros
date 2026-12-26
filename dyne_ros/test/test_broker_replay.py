"""Replay through a real MQTT broker: device messages in -> ROS 2 topics out.

Starts a local mosquitto broker on a free port, runs the bridge node in this process, publishes
the test messages (status, health, shape tiles, a point-sensor reading and an IMU batch) with an MQTT
client and checks what arrives on the ROS 2 topics. Needs ROS 2,
paho-mqtt and mosquitto; skipped where any of them is missing.
"""

import json
import pathlib
import shutil
import socket
import subprocess
import time
import unittest

try:
    import paho.mqtt.publish as mqtt_publish
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
    from nav_msgs.msg import OccupancyGrid
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import FluidPressure, Imu, PointCloud2

    from dyne_ros.bridge_node import BridgeNode
except ImportError:
    rclpy = None

from dyne_ros import shape as sh

from test_readings import BME280, IMU
from test_shape import assembled, tile

DATA = pathlib.Path(__file__).parent / "data"
MOSQUITTO = shutil.which("mosquitto") or (
    "/usr/sbin/mosquitto" if pathlib.Path("/usr/sbin/mosquitto").exists() else None)


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def wait_for_port(port: int, timeout: float = 10.0) -> None:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            with socket.create_connection(("127.0.0.1", port), timeout=0.2):
                return
        except OSError:
            time.sleep(0.05)
    raise RuntimeError(f"broker did not open port {port}")


@unittest.skipIf(rclpy is None or MOSQUITTO is None, "needs ROS 2, paho-mqtt and mosquitto")
class BrokerReplayTest(unittest.TestCase):
    def setUp(self):
        self.port = free_port()
        self.broker = subprocess.Popen([MOSQUITTO, "-p", str(self.port)],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        wait_for_port(self.port)
        rclpy.init()
        self.bridge = BridgeNode(parameter_overrides=[
            Parameter("broker_port", value=self.port),
            Parameter("publish_period", value=0.1),
        ])
        self.listener = rclpy.create_node("replay_listener")
        self.diag = {}
        self.occupancy = []
        self.clouds = []
        self.listener.create_subscription(DiagnosticArray, "/diagnostics", self._on_diag, 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.listener.create_subscription(OccupancyGrid, "/dyne_bridge/room/occupancy",
                                          self.occupancy.append, latched)
        self.listener.create_subscription(PointCloud2, "/dyne_bridge/room/sdf", self.clouds.append, 10)
        self.pressure = []
        self.imu = []
        self.listener.create_subscription(FluidPressure, "/dyne_bridge/node_3/pressure", self.pressure.append, 10)
        self.listener.create_subscription(Imu, "/dyne_bridge/node_3/imu", self.imu.append, 50)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.bridge)
        self.executor.add_node(self.listener)

    def tearDown(self):
        self.executor.shutdown()
        self.bridge.destroy_node()
        self.listener.destroy_node()
        rclpy.shutdown()
        self.broker.terminate()
        self.broker.wait(timeout=10)

    def _on_diag(self, msg):
        for s in msg.status:
            self.diag[s.name] = s

    def spin_until(self, done, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not done():
            self.executor.spin_once(timeout_sec=0.05)
        return done()

    def test_replay(self):
        self.assertTrue(self.bridge.mqtt_connected.wait(10), "bridge did not connect to the broker")
        time.sleep(0.3)  # let the broker register the subscriptions
        mqtt_publish.multiple([
            {"topic": "dyne/node/2/status", "payload": (DATA / "status_online.json").read_bytes().strip(),
             "qos": 1, "retain": True},
            {"topic": "dyne/node/2/health", "payload": (DATA / "health.json").read_bytes().strip(), "qos": 0},
            {"topic": "dyne/node/0/shape", "payload": tile(0, 0), "qos": 0},
            {"topic": "dyne/node/1/shape", "payload": tile(1, 2), "qos": 0},
            {"topic": "dyne/node/5/shape", "payload": b"not a tile", "qos": 0},
            {"topic": "dyne/node/3/sensor", "payload": BME280, "qos": 0},
            {"topic": "dyne/node/3/imu", "payload": json.dumps(IMU), "qos": 0},
            # a device that switches its radio off on purpose, then is dropped by the broker's last will
            {"topic": "dyne/node/6/energy", "payload": (DATA / "energy_going_off.json").read_bytes().strip(), "qos": 1},
            {"topic": "dyne/node/6/status", "payload": (DATA / "status_offline_lwt.json").read_bytes().strip(),
             "qos": 1},
            # a device that is lost without warning
            {"topic": "dyne/node/7/status", "payload": (DATA / "status_offline_lwt.json").read_bytes().strip(),
             "qos": 1},
        ], hostname="127.0.0.1", port=self.port)

        _, grid = assembled()
        want_cells = sh.occupancy(grid)
        want_cloud = sh.cloud_points(grid)[1]

        # Messages on different topics may arrive in any order, and the map is republished as tiles
        # arrive; wait until the last map and point cloud are those of both tiles.
        def all_arrived():
            room = self.diag.get("dyne/room")
            rejected = room and {kv.key: kv.value for kv in room.values}.get("tiles_rejected") == "1"
            return ("dyne/node/2" in self.diag and "dyne/node/2/health" in self.diag and rejected
                    and "dyne/node/6" in self.diag and "dyne/node/7" in self.diag
                    and self.pressure and len(self.imu) == 2
                    and self.occupancy and list(self.occupancy[-1].data) == want_cells
                    and self.clouds and bytes(self.clouds[-1].data) == want_cloud)

        arrived = self.spin_until(all_arrived)
        last_map = list(self.occupancy[-1].data) if self.occupancy else None
        self.assertTrue(arrived, f"diagnostics: {sorted(self.diag)}; last map: {last_map}; "
                                 f"expected map: {want_cells}; clouds received: {len(self.clouds)}")

        status = self.diag["dyne/node/2"]
        self.assertEqual((status.level, status.message), (DiagnosticStatus.OK, "online"))
        keys = {kv.key: kv.value for kv in status.values}
        self.assertNotIn("mac", keys)
        self.assertNotIn("ip", keys)
        self.assertEqual(keys["heap"], "123456")
        health = {kv.key: kv.value for kv in self.diag["dyne/node/2/health"].values}
        self.assertEqual(health["sync.drift_ppm"], "3.250")

        self.assertEqual(self.pressure[0].fluid_pressure, float("1013.25") * 100.0)
        self.assertEqual(self.imu[1].linear_acceleration.z, 8199 * (float(IMU["sa"]) * 9.80665))
        self.assertEqual((self.imu[1].header.stamp.sec, self.imu[1].header.stamp.nanosec), (1765000000, 109615000))
        self.assertEqual(self.diag["dyne/node/3/imu"].message, "ok")
        self.assertEqual(self.diag["dyne/node/6/energy"].message, "radio off on purpose for 120 s")
        intended, lost = self.diag["dyne/node/6"], self.diag["dyne/node/7"]
        self.assertEqual((intended.level, intended.message), (DiagnosticStatus.WARN, "offline (radio off on purpose)"))
        self.assertEqual((lost.level, lost.message), (DiagnosticStatus.ERROR, "offline (lwt)"))

        occ = self.occupancy[-1]
        self.assertEqual((occ.info.width, occ.info.height), (4, 3))
        self.assertEqual((occ.info.origin.position.x, occ.info.origin.position.y), (0.75, -2.25))


if __name__ == "__main__":
    unittest.main()
