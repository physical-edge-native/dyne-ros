"""ROS 2 node: Dyne's MQTT messages to ROS 2.

Publishes:
  /diagnostics (diagnostic_msgs/DiagnosticArray): device status and health; tiles rejected and stale regions.
  ~/room/occupancy (nav_msgs/OccupancyGrid, latched): the room assembled from the shape tiles.
  ~/room/sdf (sensor_msgs/PointCloud2): the tiles' phi, d, w per grid point.

Parameters:
  broker_host (str, "127.0.0.1"), broker_port (int, 1883): the MQTT broker Dyne's devices use.
  topic_prefix (str, "dyne"): the prefix of Dyne's topics.
  keep_addresses (bool, False): keep MAC and IP addresses in the diagnostics.
  frame_id (str, "dyne_room"): frame of the room messages.
  publish_period (float, 1.0): seconds between room messages (only when a new tile arrived).
  min_weight (float, 0.0): points with weight <= min_weight count as not observed.
  unobserved_occupied (bool, False): not observed points are occupied (as Dyne's exports) instead of unknown.
  stale_after (float, 5.0): seconds without a tile after which a region is reported stale.
"""

from __future__ import annotations

import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField

from . import shape as sh
from . import status as st


def to_diagnostic_status(s: st.DeviceStatus) -> DiagnosticStatus:
    msg = DiagnosticStatus()
    msg.level = bytes([s.level])
    msg.name = s.name
    msg.message = s.message
    msg.hardware_id = s.hardware_id
    msg.values = [KeyValue(key=k, value=v) for k, v in s.values]
    return msg


def to_diagnostic_array(statuses: list[st.DeviceStatus], stamp=None) -> DiagnosticArray:
    msg = DiagnosticArray()
    if stamp is not None:
        msg.header.stamp = stamp
    msg.status = [to_diagnostic_status(s) for s in statuses]
    return msg


def to_occupancy_grid(grid: sh.Grid, cells: list[int], frame_id: str, stamp=None) -> OccupancyGrid:
    msg = OccupancyGrid()
    if stamp is not None:
        msg.header.stamp = stamp
        msg.info.map_load_time = stamp
    msg.header.frame_id = frame_id
    msg.info.resolution = float(grid.h)
    msg.info.width = grid.nx
    msg.info.height = grid.ny
    # Each grid point is the centre of one cell, so the map's corner is half a cell further out.
    msg.info.origin.position.x = grid.x0 - grid.h / 2
    msg.info.origin.position.y = grid.y0 - grid.h / 2
    msg.info.origin.orientation.w = 1.0
    msg.data = cells
    return msg


CLOUD_FIELDS = ("x", "y", "z", "phi", "d", "w")


def to_point_cloud(grid: sh.Grid, frame_id: str, stamp=None) -> PointCloud2:
    count, data = sh.cloud_points(grid)
    msg = PointCloud2()
    if stamp is not None:
        msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = count
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate(CLOUD_FIELDS)]
    msg.is_bigendian = False
    msg.point_step = 4 * len(CLOUD_FIELDS)
    msg.row_step = msg.point_step * count
    msg.data = data
    msg.is_dense = True
    return msg


def _make_client():
    import paho.mqtt.client as mqtt

    # paho-mqtt 2.x needs the callback API version; 1.x (Ubuntu 24.04) does not have it.
    if hasattr(mqtt, "CallbackAPIVersion"):
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    return mqtt.Client()


class BridgeNode(Node):
    def __init__(self, **kwargs) -> None:
        # kwargs go to rclpy's Node (for example parameter_overrides in tests).
        super().__init__("dyne_bridge", **kwargs)
        self.mqtt_connected = threading.Event()
        self.host = self.declare_parameter("broker_host", "127.0.0.1").value
        self.port = int(self.declare_parameter("broker_port", 1883).value)
        self.prefix = self.declare_parameter("topic_prefix", "dyne").value
        self.keep_addresses = bool(self.declare_parameter("keep_addresses", False).value)
        self.frame_id = self.declare_parameter("frame_id", "dyne_room").value
        self.min_weight = float(self.declare_parameter("min_weight", 0.0).value)
        self.unobserved_occupied = bool(self.declare_parameter("unobserved_occupied", False).value)
        self.stale_after = float(self.declare_parameter("stale_after", 5.0).value)
        period = float(self.declare_parameter("publish_period", 1.0).value)
        self.pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.occ_pub = self.create_publisher(OccupancyGrid, "~/room/occupancy", latched)
        self.cloud_pub = self.create_publisher(PointCloud2, "~/room/sdf", 1)

        self.lock = threading.Lock()
        self.assembler = sh.Assembler()
        self.shape_changed = False
        self.tiles_received = 0
        self.tiles_rejected = 0
        self.last_reject = ""
        self.timer = self.create_timer(period, self._publish_room)

        self.client = _make_client()
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.get_logger().info(f"connecting to MQTT broker {self.host}:{self.port}")
        self.client.connect_async(self.host, self.port)
        self.client.loop_start()

    def _on_connect(self, client, userdata, flags, *rest) -> None:
        for kind in ("status", "health"):
            client.subscribe(f"{self.prefix}/node/+/{kind}", qos=1)
        client.subscribe(f"{self.prefix}/node/+/shape", qos=0)
        self.get_logger().info("connected; subscribed to device status, health and shape")
        self.mqtt_connected.set()

    def _on_message(self, client, userdata, message) -> None:
        if message.topic.startswith(f"{self.prefix}/node/") and message.topic.endswith("/shape"):
            self._on_shape(message)
            return
        try:
            s = st.parse(message.topic, message.payload, self.keep_addresses, self.prefix)
        except st.StatusError as e:
            self.get_logger().warning(f"ignored {message.topic}: {e}")
            return
        self.pub.publish(to_diagnostic_array([s], self.get_clock().now().to_msg()))

    def _on_shape(self, message) -> None:
        with self.lock:
            self.tiles_received += 1
            try:
                self.assembler.add(sh.parse_tile(message.payload), time.monotonic())
                self.shape_changed = True
            except sh.ShapeError as e:
                self.tiles_rejected += 1
                self.last_reject = f"{message.topic}: {e}"
                self.get_logger().warning(f"rejected {self.last_reject}")

    def room_diagnostics(self, now: float) -> st.DeviceStatus:
        stale = self.assembler.stale(now, self.stale_after)
        level = st.WARN if stale or self.tiles_rejected else st.OK
        parts = []
        if stale:
            parts.append(f"stale regions {stale}")
        if self.tiles_rejected:
            parts.append(f"{self.tiles_rejected} tiles rejected")
        message = "; ".join(parts) or "ok"
        values = [("regions", str(len(self.assembler.tiles))), ("tiles_received", str(self.tiles_received)),
                  ("tiles_rejected", str(self.tiles_rejected)), ("last_reject", self.last_reject)]
        values += [(f"region_{r}.step", str(t.step)) for r, t in sorted(self.assembler.tiles.items())]
        return st.DeviceStatus(-1, "room", level, message, values)

    def _publish_room(self) -> None:
        with self.lock:
            if not self.assembler.tiles:
                return
            grid = self.assembler.assemble() if self.shape_changed else None
            self.shape_changed = False
            diag = self.room_diagnostics(time.monotonic())
        stamp = self.get_clock().now().to_msg()
        if grid is not None:
            cells = sh.occupancy(grid, self.min_weight, self.unobserved_occupied)
            self.occ_pub.publish(to_occupancy_grid(grid, cells, self.frame_id, stamp))
            self.cloud_pub.publish(to_point_cloud(grid, self.frame_id, stamp))
        self.pub.publish(to_diagnostic_array([diag], stamp))

    def destroy_node(self) -> None:
        self.client.loop_stop()
        self.client.disconnect()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
