# Existing MQTT and ROS 2 bridges

- Date: 2026-12-25
- Issue: #27
- Written by an AI assistant. Sources were read on this date as noted; what was not read directly is marked.

## Question

General-purpose packages already connect MQTT and ROS 2. What do they do, which of Dyne's needs do they cover, and
could dyne-ros be built on one of them?

## Packages

**`mqtt_client`** (ika-rwth-aachen, MIT licence; README read at
[github.com/ika-rwth-aachen/mqtt_client](https://github.com/ika-rwth-aachen/mqtt_client)):

- a C++ node, configured with a YAML file of topic pairs (`ros2mqtt` and `mqtt2ros`); released as an official
  ROS 2 package (`ros-$ROS_DISTRO-mqtt-client`), the README badge lists Humble, Jazzy, Kilted, Lyrical and Rolling;
- between ROS-based clients it forwards any message type, serialized ("works generically for arbitrary ROS message
  types");
- with non-ROS clients it exchanges either *primitive* messages (`std_msgs` String, Bool, integer and float types,
  `UInt8MultiArray`; ROS to MQTT as a string, MQTT to ROS by trying bool, int, float, string in turn) or *JSON*
  transformed into a ROS message of one fixed, configured `ros_type`;
- its only services are its own (`is_connected`, adding bridges at run time); none publishes to MQTT and waits for a
  reply;
- the README does not say whether large nested or array-heavy types (such as `nav_msgs/OccupancyGrid`) convert from
  JSON, and describes no parsing of a custom binary format.

**`mqtt_bridge`** (GROOVE X): listed on the ROS index for ROS 1 only and pointing to `mqtt_client` for newer work
(seen in the [index entry](https://index.ros.org/p/mqtt_bridge/) through a search summary; the page itself was not
read).

Related, not read: a study comparing DDS, Zenoh and MQTT as ROS 2 middleware
([arXiv 2309.07496](https://arxiv.org/abs/2309.07496)); it compares transports, not these bridge packages.

## Dyne's needs, against what a generic bridge does

| Need of dyne-ros (design record) | Generic bridge (`mqtt_client`, as its README describes it) |
|---|---|
| Device status JSON with any fields, flattened into `/diagnostics` key-value pairs, numbers kept as their text | JSON only into one fixed message type; no flattening of unknown fields |
| Binary `DSF1` shape tiles with a CRC-32, assembled across devices into one grid | no custom binary format; raw bytes at most as `UInt8MultiArray` |
| Occupancy derived with Dyne's solid rule; point cloud with the tiles' own f32 values | not in scope (a conversion, not a bridge) |
| IMU batches split into one `sensor_msgs/Imu` per sample, with Dyne's unit conversion and stamps | not in scope |
| Configure a device and wait for its `ack`, comparing CRC-32 with the bytes sent | no request/reply services |
| Drop MAC and IP addresses by default | not in scope |

The difference is one of purpose: a generic bridge moves messages between the two systems unchanged in meaning;
dyne-ros interprets Dyne's particular messages. Neither replaces the other.

## Could dyne-ros build on `mqtt_client`?

A possible split: `mqtt_client` brings Dyne's topics into ROS 2 as `std_msgs/String` (JSON) and
`std_msgs/UInt8MultiArray` (tiles), and a ROS 2 node does the conversion. For the services, the node would publish
through `mqtt_client` the other way and wait for the `ack` topic.

| | Building on `mqtt_client` | Own MQTT client (current) |
|---|---|---|
| Processes | two (bridge and converter) | one |
| Dependencies | `mqtt_client` (C++, Paho C++) | `python3-paho-mqtt` |
| MQTT settings (TLS, credentials) | handled by `mqtt_client`'s configuration | to be added to dyne-ros if needed |
| Bit-exact payloads | passes through the primitive conversion: whether a JSON text or binary tile arrives byte for byte would have to be tested (the probing of bool/int/float/string for text payloads may change them) | payloads read directly |
| Retained configuration, QoS 1, waiting for the broker's acknowledgement | depends on `mqtt_client`'s per-topic settings; not checked | direct |

No change is proposed: the current design reads the payloads directly, which keeps the bit-exact checks simple.
If TLS or broker credentials are needed later (Dyne's set-up today is a plain broker on a closed network), using
`mqtt_client` for the transport is the option to look at first.

## Open points

- Whether `mqtt_client`'s primitive mode passes a text payload unchanged (no number probing for `std_msgs/String`
  targets) — would be checked by a test before relying on it.
- Other bridges (for example Zenoh's ROS 2 bridge) carry ROS 2 traffic over another transport; they do not read
  Dyne's MQTT messages and were not looked at here.
