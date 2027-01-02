"""ROS 2 node: Dyne's MQTT messages to ROS 2.

Publishes:
  /diagnostics (diagnostic_msgs/DiagnosticArray): device status, health and energy reports; tiles rejected and
    stale regions.
  ~/room/occupancy (nav_msgs/OccupancyGrid, latched): the room assembled from the shape tiles.
  ~/room/sdf (sensor_msgs/PointCloud2): the tiles' phi, d, w per grid point.
  ~/node_<id>/temperature, ~/node_<id>/humidity, ~/node_<id>/pressure (sensor_msgs Temperature,
    RelativeHumidity, FluidPressure): the devices' point sensors.
  ~/node_<id>/imu (sensor_msgs/Imu): one message per IMU sample, without orientation.

Parameters:
  broker_host (str, "127.0.0.1"), broker_port (int, 1883): the MQTT broker Dyne's devices use.
  topic_prefix (str, "dyne"): the prefix of Dyne's topics.
  keep_addresses (bool, False): keep MAC and IP addresses in the diagnostics.
  frame_id (str, "dyne_room"): frame of the room messages.
  publish_period (float, 1.0): seconds between room messages (only when a new tile arrived).
  min_weight (float, 0.0): points with weight <= min_weight count as not observed.
  unobserved_occupied (bool, False): not observed points are occupied (as Dyne's exports) instead of unknown.
  stale_after (float, 5.0): seconds without a tile after which a region is reported stale.
  enable_services (bool, False): offer the services below. They change real devices, so they are off by default.

Services (only with enable_services):
  ~/configure (dyne_ros_msgs/srv/Configure): publish a configuration to dyne/cfg/<device> (retained, unchanged)
    and wait for the device's answer.
  ~/control (dyne_ros_msgs/srv/Control): publish a command to dyne/ctl/<device> or dyne/ctl/all (unchanged);
    firmware-update and numbering commands are refused.
  ~/start, ~/stop, ~/report (std_srvs/srv/Trigger): the command to all devices.
"""

from __future__ import annotations

import threading
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from builtin_interfaces.msg import Time
from sensor_msgs.msg import FluidPressure, Imu, PointCloud2, PointField, RelativeHumidity, Temperature

from . import readings as rd
from . import services as sv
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


def stamp_from_us(us: int) -> Time:
    """A ROS 2 time from µs since 1970 (the devices' synchronised clock uses the same origin)."""
    return Time(sec=us // 1_000_000, nanosec=(us % 1_000_000) * 1000)


def to_sensor_messages(r: rd.SensorReading, frame_id: str, stamp: Time) -> list:
    """(topic suffix, message) pairs for one point-sensor reading; empty for a read error."""
    out = []
    if r.temperature_c is not None:
        m = Temperature(temperature=r.temperature_c, variance=0.0)
        out.append(("temperature", m))
    if r.humidity is not None:
        m = RelativeHumidity(relative_humidity=r.humidity, variance=0.0)
        out.append(("humidity", m))
    if r.pressure_pa is not None:
        m = FluidPressure(fluid_pressure=r.pressure_pa, variance=0.0)
        out.append(("pressure", m))
    for _, m in out:
        m.header.stamp = stamp
        m.header.frame_id = frame_id
    return out


def to_imu_messages(batch: rd.ImuBatch, frame_id: str) -> list[Imu]:
    out = []
    for smp in batch.samples:
        m = Imu()
        m.header.stamp = stamp_from_us(smp.stamp_us)
        m.header.frame_id = frame_id
        m.orientation_covariance[0] = -1.0  # orientation not provided
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = smp.acceleration
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = smp.angular_velocity
        out.append(m)
    return out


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

        self.reading_pubs = {}
        self.radio_off_until = {}
        self.lock = threading.Lock()
        self.assembler = sh.Assembler()
        self.shape_changed = False
        self.tiles_received = 0
        self.tiles_rejected = 0
        self.last_reject = ""
        self.timer = self.create_timer(period, self._publish_room)

        self.services_enabled = bool(self.declare_parameter("enable_services", False).value)
        self.acks = sv.AckWaiter()
        if self.services_enabled:
            self._create_services()

        self.client = _make_client()
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.get_logger().info(f"connecting to MQTT broker {self.host}:{self.port}")
        self.client.connect_async(self.host, self.port)
        self.client.loop_start()

    def _on_connect(self, client, userdata, flags, *rest) -> None:
        for kind in ("status", "health", "energy"):
            client.subscribe(f"{self.prefix}/node/+/{kind}", qos=1)
        client.subscribe(f"{self.prefix}/node/+/shape", qos=0)
        for kind in ("sensor", "imu"):
            client.subscribe(f"{self.prefix}/node/+/{kind}", qos=0)
        if self.services_enabled:
            client.subscribe(f"{self.prefix}/cfg/+/ack", qos=1)
        self.get_logger().info("connected; subscribed to device status, health and shape")
        self.mqtt_connected.set()

    def _on_message(self, client, userdata, message) -> None:
        parts = message.topic.split("/")
        if len(parts) == 4 and parts[0] == self.prefix and parts[1] == "cfg" and parts[3] == "ack":
            try:
                self.acks.deliver(int(parts[2]), message.payload)
            except ValueError:
                pass
            return
        if message.topic.startswith(f"{self.prefix}/node/") and message.topic.endswith("/shape"):
            self._on_shape(message)
            return
        parts = message.topic.split("/")
        if len(parts) == 4 and parts[0] == self.prefix and parts[1] == "node" and parts[3] in ("sensor", "imu"):
            self._on_reading(message, parts[2], parts[3])
            return
        try:
            s = st.parse(message.topic, message.payload, self.keep_addresses, self.prefix)
        except st.StatusError as e:
            self.get_logger().warning(f"ignored {message.topic}: {e}")
            return
        s = self._radio_off_check(s)
        self.pub.publish(to_diagnostic_array([s], self.get_clock().now().to_msg()))

    # A device can switch its radio off on purpose for an energy measurement (dyne from 2de05d4, energy_radio). It
    # announces it on its energy topic; the broker then sends its last will. That offline is shown as a warning.
    RADIO_OFF_MARGIN = 30.0

    def _radio_off_check(self, s: st.DeviceStatus) -> st.DeviceStatus:
        now = time.monotonic()
        off = st.radio_off_seconds(s)
        if off is not None:
            self.radio_off_until[s.device] = now + off + self.RADIO_OFF_MARGIN
        elif s.kind == "energy" and s.message == "radio back":
            self.radio_off_until.pop(s.device, None)
        elif st.is_lost_connection(s) and self.radio_off_until.get(s.device, 0.0) > now:
            return st.as_intended_offline(s)
        return s

    # ---- services (only with enable_services) ----

    def _create_services(self) -> None:
        from dyne_ros_msgs.srv import Configure, Control
        from std_srvs.srv import Trigger

        self.create_service(Configure, "~/configure", self._configure)
        self.create_service(Control, "~/control", self._control)
        for cmd in ("start", "stop", "report"):
            self.create_service(Trigger, f"~/{cmd}", lambda req, res, cmd=cmd: self._trigger(cmd, res))
        self.get_logger().info("services enabled: configure, control, start, stop, report")

    def _publish_mqtt(self, topic: str, payload: bytes, retain: bool) -> str:
        """Publish with QoS 1 and wait for the broker; returns an error text or ''."""
        if not self.client.is_connected():
            return "not connected to the MQTT broker"
        info = self.client.publish(topic, payload, qos=1, retain=retain)
        try:
            info.wait_for_publish(timeout=sv.DEFAULT_TIMEOUT)
        except (RuntimeError, ValueError) as e:
            return f"publish failed: {e}"
        return "" if info.is_published() else "the broker did not acknowledge the message"

    def _configure(self, request, response):
        try:
            payload = sv.check_config(request.config_json)
            topic = sv.config_topic(self.prefix, request.device)
        except sv.ServiceError as e:
            response.accepted, response.error = False, str(e)
            return response
        timeout = request.timeout if request.timeout > 0 else sv.DEFAULT_TIMEOUT
        with self.acks.device_lock(request.device):
            self.acks.expect(request.device)
            error = self._publish_mqtt(topic, payload, retain=True)
            ack = sv.Ack(False, error=error) if error else self.acks.wait(request.device, timeout)
        response.accepted = ack.accepted
        response.gen = ack.gen
        response.crc32 = ack.crc32
        response.crc_matches = sv.crc_matches(ack, payload)
        response.error = ack.error
        return response

    def _control(self, request, response):
        try:
            payload, _ = sv.check_command(request.command_json)
            topic = sv.control_topic(self.prefix, request.device)
        except sv.ServiceError as e:
            response.sent, response.error = False, str(e)
            return response
        response.error = self._publish_mqtt(topic, payload, retain=False)
        response.sent = not response.error
        return response

    def _trigger(self, cmd: str, response):
        error = self._publish_mqtt(sv.control_topic(self.prefix, -1), b'{"cmd":"%s"}' % cmd.encode(), retain=False)
        response.success = not error
        response.message = error or f"sent {cmd} to all devices"
        return response

    # ---- point sensors and IMU ----

    def _reading_pub(self, device: int, suffix: str, msg_type):
        topic = f"~/node_{device}/{suffix}"
        pub = self.reading_pubs.get(topic)
        if pub is None:
            pub = self.reading_pubs[topic] = self.create_publisher(msg_type, topic, 50)
        return pub

    def _on_reading(self, message, device_text: str, kind: str) -> None:
        try:
            device = int(device_text)
        except ValueError:
            self.get_logger().warning(f"ignored {message.topic}: device number is not an integer")
            return
        now = self.get_clock().now()
        now_us = now.nanoseconds // 1000
        try:
            if kind == "sensor":
                r = rd.parse_sensor(message.payload)
                stamp = stamp_from_us(r.time_us) if r.time_us > 0 else now.to_msg()
                for suffix, m in to_sensor_messages(r, f"dyne_node_{device}", stamp):
                    self._reading_pub(device, suffix, type(m)).publish(m)
                level = st.WARN if r.error else st.OK
                text = f"read error: {r.error}" if r.error else ("ok" if r.time_us > 0 else "ok (not synchronised)")
                values = r.values
            else:
                batch = rd.parse_imu(message.payload, now_us)
                pub = self._reading_pub(device, "imu", Imu)
                for m in to_imu_messages(batch, f"dyne_node_{device}_imu"):
                    pub.publish(m)
                unsynced = sum(not smp.synced for smp in batch.samples)
                level = st.WARN if unsynced else st.OK
                text = f"{unsynced} samples not synchronised" if unsynced else "ok"
                values = batch.values
        except rd.ReadingError as e:
            level, text, values = st.WARN, f"ignored: {e}", []
            self.get_logger().warning(f"ignored {message.topic}: {e}")
        diag = st.DeviceStatus(device, kind, level, text, values)
        self.pub.publish(to_diagnostic_array([diag], now.to_msg()))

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
