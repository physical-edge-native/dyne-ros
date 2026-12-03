# Design record: topics, message types and the Dyne version the bridge follows

- Date: 2026-12-01
- Issue: #2
- Status: **outline**. Options and a first recommendation per point; later runs fill in the details and checks.
  Nothing here is decided until the issue says so.
- This record was written by an AI assistant.

## Context

The bridge (`dyne_ros`) runs on a PC, subscribes to Dyne's MQTT broker, publishes ROS 2 topics and offers ROS 2
services that write Dyne's configuration and control topics
([pena-meta decision](https://github.com/physical-edge-native/pena-meta/blob/main/decisions/2026-12-01-ecosystem-extensions.md)).
Dyne's devices do not run ROS 2, and Dyne's messages are read as Dyne defines them.

Sources read, at dyne `c463b67` (2026-12-01):

- `docs/2026-09-14-mqtt-control-plane.md`: the control-plane topics (`dyne/cfg/<id>`, `dyne/cfg/<id>/ack`,
  `dyne/ctl/all`, `dyne/ctl/<id>`, `dyne/node/<id>/status`, `field`, `sensor`, `rssi`, `rt`,
  `dyne/iface/<id>/residual`), all JSON;
- `scripts/dyne_shape_msg.py`: the binary shape tile `dyne/node/<id>/shape` (`DSF1`, version 1: signed distance φ,
  distance d and weight w as f32 per grid point, with grid origin and spacing and a CRC-32);
- `docs/2026-11-13-firmware-nodes.md`: `dyne/node/<id>/imu` (raw IMU samples) and the `sense` status;
- `scripts/twin_live.py`, `scripts/twin_fake_nodes.py`: the PC side that assembles shape tiles into the room, and
  fake devices that publish them without hardware;
- `docs-site/connect.md`: the export frame (x, y of the shape grid, z up, metres).

## 1. ROS 2 distribution

Options: a long-term-support (LTS) release. Checked on 2026-12-03 against the ROS 2 release pages, the
`ros` container images on Docker Hub and the `ros/rosdistro` index (`distribution.yaml` of each release):

| Release | Released | End of life | Ubuntu | Container `ros:<release>-ros-base` | `grid_map` released |
|---|---|---|---|---|---|
| Humble Hawksbill | 2022-05-23 | May 2027 | 22.04 | yes | yes |
| Jazzy Jalisco | 2024-05-23 | May 2029 | 24.04 | yes | yes (2.2.2) |
| Lyrical Luth | 2026-05-22 | May 2031 | 26.04 | yes | **no** (listed for documentation only) |

What the bridge needs is available in both Jazzy and Lyrical: `rclpy`, `common_interfaces` (`sensor_msgs`,
`nav_msgs`, `diagnostic_msgs`), `launch_testing_ros`, and through rosdep the broker `mosquitto` and the MQTT client
`python3-paho-mqtt`.

- Humble is left out: it ends six months after work starts.
- Jazzy is what most current ROS 2 users have (Ubuntu 24.04) and has `grid_map`; it is supported to May 2029.
- Lyrical is supported two years longer but needs Ubuntu 26.04, and `grid_map` is not released for it yet.

Recommendation: **Jazzy as the primary target, with the same tests also run on Lyrical in CI**, and only packages
released for both. The bridge is pure Python with standard messages, so a second container job costs little, and
users on either LTS release can use it. A consequence for point 2: `grid_map_msgs/GridMap` is not used while it is
missing from Lyrical; the raw distance field uses `sensor_msgs/PointCloud2` or a custom message instead.
**Decided** (level 1, the coordinator, 2026-12-03 in #2): Jazzy as the primary target, the same tests also on
Lyrical in CI; only packages released for both. A package that exists for only one is raised in the issue first.

Sources: [ROS 2 releases](https://docs.ros.org/en/jazzy/Releases.html),
[Lyrical Luth release timeline](https://docs.ros.org/en/lyrical/Releases/lyrical/release-timeline.html),
[ROS 2 Lyrical Luth released](https://discourse.openrobotics.org/t/ros-2-lyrical-luth-released/55021),
[ros/rosdistro](https://github.com/ros/rosdistro).

Language: **Python (`rclpy`)** first, since Dyne's PC-side tools and the shape-tile reader are Python; the parsing
code can then be tested without ROS 2 on Linux, macOS and Windows. C++ only if a measured rate requires it.

## 2. Topics and message types

Standard types where they fit; custom messages (package `dyne_ros_msgs`) only where nothing fits.
Frame: one fixed frame `dyne_room` (x, y of the shape grid, z up, metres, as Dyne's export; this agrees with
ROS's convention REP 103). Header stamps: the PC's receive time; the device's own step and time stamp are kept in the
message where a field exists.

| Dyne topic | ROS 2 topic (draft) | Type (draft) | Open question |
|---|---|---|---|
| `dyne/node/<id>/status` (retained JSON) | `/diagnostics` | `diagnostic_msgs/DiagnosticArray`, one status per device, `hardware_id` = device number | Drop `mac` and `ip` by default? (no real MAC addresses on ROS 2 logs that may be shared) |
| `dyne/node/<id>/shape` (binary tiles) assembled into the room | `~/room/occupancy` | `nav_msgs/OccupancyGrid` (φ < 0 occupied, w = 0 unknown) | Threshold and how to treat partly observed cells |
| same, raw values | `~/room/sdf` | `sensor_msgs/PointCloud2` with fields x, y, phi, d, w **or** custom `dyne_ros_msgs/ShapeGrid` (`grid_map_msgs/GridMap` is not released for Lyrical; see point 1) | PointCloud2 is shown by RViz without plugins |
| `dyne/node/<id>/field` (JSON, region of the field) | `~/field` | `sensor_msgs/PointCloud2` (x, y, value) | Assemble across devices or one topic per device |
| `dyne/node/<id>/sensor` | `~/node_<id>/temperature`, `~/node_<id>/humidity`, `~/node_<id>/pressure` | `sensor_msgs/Temperature`, `RelativeHumidity`, `FluidPressure` | Device position for `frame_id` |
| `dyne/node/<id>/imu` (raw samples) | `~/node_<id>/imu` | `sensor_msgs/Imu` (scaled by `sa`, `sg`) | Time stamps from the synchronised clock |
| `dyne/node/<id>/rt`, `rssi`, `dyne/iface/<id>/residual` | `/diagnostics` (key-value pairs) | `diagnostic_msgs/DiagnosticArray` | Whether residuals deserve their own topic |

Bit-exactness: values copied from a message (f32 shape values, JSON numbers written with 17 significant digits)
must reach the ROS 2 message unchanged; the test compares them bit for bit. Derived values (occupancy) are tested
against a reference computed from the same input.

## 3. Services

| Service (draft) | Writes | Type |
|---|---|---|
| `~/configure` | `dyne/cfg/<id>` (retained), waits for `dyne/cfg/<id>/ack` | custom `dyne_ros_msgs/Configure`: device number, configuration as JSON text; returns ok, generation, CRC-32 or error |
| `~/control` | `dyne/ctl/all` or `dyne/ctl/<id>` | custom `dyne_ros_msgs/Control`: device number (or all), command (`start`, `stop`, `report`, `reboot`) |

The configuration is passed as Dyne's JSON text, unchanged, so the bridge does not define a second configuration
format. Typed fields can be added later if users need them.

## 4. Which Dyne version the bridge follows

The bridge reads Dyne's MQTT messages; it does not need Dyne's code. Options:

- (a) git submodule of dyne at a fixed commit, as erg does; the tests read Dyne's own `dyne_shape_msg.py` and fake
  devices;
- (b) a fixed commit recorded in a file (`DYNE_COMMIT`), the message formats re-implemented here, test messages
  generated once with Dyne's scripts at that commit and stored as files;
- (c) follow Dyne's main branch without a pin.

First recommendation: **(b)**, which keeps the bridge free of Dyne's build while making the followed version explicit;
moving the commit is its own issue and pull request (`cross-repo`), as for other pins.

Found while reading: **Dyne's MQTT topics and messages are not listed as a contract in pena-meta `contracts.md`**
(the table lists the device-to-device wire format, the envelope, the solver interface and the file formats). Once this
bridge depends on them, they are an interface used by two repositories. This should be proposed on pena-meta
(a new row, and a row in "Pinned commits" for dyne-ros) before the bridge depends on them; this record does not
change any contract. Draft: [`2026-12-04-proposal-mqtt-topics-as-contract.md`](2026-12-04-proposal-mqtt-topics-as-contract.md).

## 5. Tests without hardware

- **Unit tests without ROS 2** (Linux, macOS, Windows): parse recorded payloads (status, shape tiles, field,
  sensor, IMU) and check the converted values bit for bit, including a corrupted CRC that must be rejected.
- **Integration test in a ROS 2 container** (Linux only): start a broker (mosquitto), replay recorded or simulated
  messages with time stamps, launch the bridge, and check the ROS 2 topics and services with `launch_testing`.
  The configure service is checked against a fake device that answers `ack` as Dyne documents.
- Test messages come from Dyne's fake devices (`scripts/twin_fake_nodes.py`) at the followed commit, or from a
  recording with MAC and IP addresses replaced by placeholders before it is committed.

## Next steps

1. ~~Check the release and end-of-life dates and container images for Jazzy and Lyrical~~ (done; decided 2026-12-03).
2. Draft the pena-meta proposal for the MQTT topics as a contract (point 4): drafted in
   [`2026-12-04-proposal-mqtt-topics-as-contract.md`](2026-12-04-proposal-mqtt-topics-as-contract.md).
3. Fill in the table of point 2 (field names, units, rates) and decide the open questions (level 0 or 1).
4. Then a first implementation issue: status → `/diagnostics`, with the unit and replay tests.
