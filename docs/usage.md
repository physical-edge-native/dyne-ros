# Using the bridge

How to build `dyne_ros`, run it against the MQTT broker that Dyne's devices use, and look at what it publishes.
The commands below were run in the `ros:jazzy-ros-base` container; the RViz steps were not (no display in CI).
This document was written by an AI assistant.

What each message carries and why is in the [design record](design/2026-12-01-topics-and-messages.md).

## Build

ROS 2 Jazzy (Ubuntu 24.04) or Lyrical (Ubuntu 26.04). In a workspace:

```sh
source /opt/ros/jazzy/setup.bash
git clone https://github.com/physical-edge-native/dyne-ros.git
cd dyne-ros
rosdep install -y --from-paths dyne_ros dyne_ros_msgs --ignore-src   # paho-mqtt, mosquitto (for tests)
colcon build --base-paths dyne_ros dyne_ros_msgs
source install/setup.bash
colcon test --base-paths dyne_ros dyne_ros_msgs && colcon test-result --verbose
```

## Run

The bridge connects to the broker the devices publish to (in Dyne's set-up, a mosquitto on the PC):

```sh
ros2 run dyne_ros bridge --ros-args -p broker_host:=127.0.0.1 -p broker_port:=1883
```

| Parameter | Default | Meaning |
|---|---|---|
| `broker_host`, `broker_port` | `127.0.0.1`, `1883` | the MQTT broker |
| `topic_prefix` | `dyne` | prefix of Dyne's topics |
| `keep_addresses` | `false` | keep MAC and IP addresses in `/diagnostics` (dropped by default) |
| `frame_id` | `dyne_room` | frame of the room messages |
| `publish_period` | `1.0` | seconds between room messages (sent only when a new shape tile arrived) |
| `min_weight` | `0.0` | grid points with weight ≤ this count as not observed |
| `unobserved_occupied` | `false` | not observed points are occupied (as in Dyne's USD and MJCF exports) instead of unknown |
| `stale_after` | `5.0` | seconds without a tile after which a region is reported stale |
| `enable_services` | `false` | offer the configuration and control services (they change real devices) |

## What it publishes

Topics under `~` are in the node's namespace, `/dyne_bridge/` by default.

| Topic | Type | From |
|---|---|---|
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | `dyne/node/<id>/status` and `health` (entries `dyne/node/<id>`, `dyne/node/<id>/health`), the room (`dyne/room`), each sensor reading and IMU batch |
| `~/room/occupancy` | `nav_msgs/OccupancyGrid` (transient local) | the shape tiles `dyne/node/<id>/shape`, assembled |
| `~/room/sdf` | `sensor_msgs/PointCloud2`, fields `x y z phi d w` | the same tiles, values copied unchanged |
| `~/node_<id>/temperature`, `humidity`, `pressure` | `sensor_msgs/Temperature`, `RelativeHumidity`, `FluidPressure` | `dyne/node/<id>/sensor` |
| `~/node_<id>/imu` | `sensor_msgs/Imu` (no orientation) | `dyne/node/<id>/imu`, one message per sample |

The per-device topics appear when the device's first message arrives, so name the type until then:

```sh
ros2 topic echo /diagnostics
ros2 topic echo --qos-durability transient_local --qos-reliability reliable /dyne_bridge/room/occupancy
ros2 topic echo /dyne_bridge/node_3/temperature sensor_msgs/msg/Temperature
```

## Services

Only with `-p enable_services:=true`. Payloads are Dyne's JSON, sent unchanged.

```sh
# write a configuration to device 1 (retained) and wait for its answer (accepted, gen, crc32, crc_matches, error)
ros2 service call /dyne_bridge/configure dyne_ros_msgs/srv/Configure \
  "{device: 1, config_json: '{\"ver\":1,\"gen\":1789700000,\"node\":{\"idx\":1}}', timeout: 5.0}"
# a command to one device (-1 = all); firmware-update and numbering commands are refused
ros2 service call /dyne_bridge/control dyne_ros_msgs/srv/Control "{device: 4, command_json: '{\"cmd\":\"report\"}'}"
# start, stop or report on all devices
ros2 service call /dyne_bridge/start std_srvs/srv/Trigger
```

Devices do not acknowledge commands; their effect shows in their status on `/diagnostics`.

## Trying it without devices

Start a broker, the bridge, and publish the test messages that come with the package (hand-written in the
firmware's format; the MAC address is a placeholder):

```sh
mosquitto -p 1883 -d
ros2 run dyne_ros bridge &
python3 - <<'EOF'
import json, sys
sys.path.insert(0, "dyne_ros/test")        # from the repository's top folder
import paho.mqtt.publish as publish
from test_readings import BME280, IMU
from test_shape import tile
publish.multiple([
    ("dyne/node/2/status", open("dyne_ros/test/data/status_online.json").read().strip(), 1, True),
    ("dyne/node/0/shape", tile(0, 0)),
    ("dyne/node/1/shape", tile(1, 2)),
    ("dyne/node/3/sensor", BME280),
    ("dyne/node/3/imu", json.dumps(IMU)),
], hostname="127.0.0.1", port=1883)
EOF
ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /dyne_bridge/room/occupancy
```

The occupancy grid is the 4 × 3 test room: `-1` unknown, `0` free, `100` occupied
(`[-1, 0, 0, 0, 0, 100, 100, 0, 0, 100, 0, -1]`). The map is published "transient local" (latched) and reliable, so a
late subscriber needs both QoS options, as above.

## RViz (not checked in CI)

1. `rviz2`, set **Fixed Frame** to `dyne_room` (the room messages are in that frame; no transform is needed).
2. Add **Map** on `/dyne_bridge/room/occupancy` and set its **Durability Policy** to *Transient Local*.
3. Add **PointCloud2** on `/dyne_bridge/room/sdf`; colour it by **Color Transformer** *Intensity* with **Channel
   Name** `phi` (or `w` to see which points are observed).
4. Sensor and IMU messages are in per-device frames (`dyne_node_<id>`, `dyne_node_<id>_imu`). Dyne's messages do not
   say where a device is, so give each a static transform, for example
   `ros2 run tf2_ros static_transform_publisher --x 1.2 --y 0.4 --frame-id dyne_room --child-frame-id dyne_node_3`.
