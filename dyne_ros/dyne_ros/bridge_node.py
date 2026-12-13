"""ROS 2 node: Dyne's device status over MQTT to ``/diagnostics``.

Parameters:
  broker_host (str, "127.0.0.1"), broker_port (int, 1883): the MQTT broker Dyne's devices use.
  topic_prefix (str, "dyne"): the prefix of Dyne's topics.
  keep_addresses (bool, False): keep MAC and IP addresses in the diagnostics.
"""

from __future__ import annotations

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node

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


def _make_client():
    import paho.mqtt.client as mqtt

    # paho-mqtt 2.x needs the callback API version; 1.x (Ubuntu 24.04) does not have it.
    if hasattr(mqtt, "CallbackAPIVersion"):
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    return mqtt.Client()


class BridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("dyne_bridge")
        self.host = self.declare_parameter("broker_host", "127.0.0.1").value
        self.port = int(self.declare_parameter("broker_port", 1883).value)
        self.prefix = self.declare_parameter("topic_prefix", "dyne").value
        self.keep_addresses = bool(self.declare_parameter("keep_addresses", False).value)
        self.pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)

        self.client = _make_client()
        self.client.on_connect = self._on_connect
        self.client.on_message = self._on_message
        self.get_logger().info(f"connecting to MQTT broker {self.host}:{self.port}")
        self.client.connect_async(self.host, self.port)
        self.client.loop_start()

    def _on_connect(self, client, userdata, flags, *rest) -> None:
        for kind in ("status", "health"):
            client.subscribe(f"{self.prefix}/node/+/{kind}", qos=1)
        self.get_logger().info("connected; subscribed to device status and health")

    def _on_message(self, client, userdata, message) -> None:
        try:
            s = st.parse(message.topic, message.payload, self.keep_addresses, self.prefix)
        except st.StatusError as e:
            self.get_logger().warning(f"ignored {message.topic}: {e}")
            return
        self.pub.publish(to_diagnostic_array([s], self.get_clock().now().to_msg()))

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
