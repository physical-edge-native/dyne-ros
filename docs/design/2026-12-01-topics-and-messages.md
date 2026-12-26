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
| `dyne/node/<id>/shape` (binary tiles) assembled into the room | `~/room/occupancy` | `nav_msgs/OccupancyGrid` (φ < 0 occupied, w = 0 unknown) | settled in section 2.2 |
| same, raw values | `~/room/sdf` | `sensor_msgs/PointCloud2` with fields x, y, z, phi, d, w (`grid_map_msgs/GridMap` is not released for Lyrical; see point 1) | settled in section 2.2: no custom message needed |
| `dyne/node/<id>/field` (JSON, region of the field) | `~/field` | `sensor_msgs/PointCloud2` (x, y, value) | Assemble across devices or one topic per device |
| `dyne/node/<id>/sensor` | `~/node_<id>/temperature`, `~/node_<id>/humidity`, `~/node_<id>/pressure` | `sensor_msgs/Temperature`, `RelativeHumidity`, `FluidPressure` | settled in section 2.3 (device position left to a static transform) |
| `dyne/node/<id>/imu` (raw samples) | `~/node_<id>/imu` | `sensor_msgs/Imu` (scaled by `sa`, `sg`) | settled in section 2.3 |
| `dyne/node/<id>/rt`, `rssi`, `dyne/iface/<id>/residual` | `/diagnostics` (key-value pairs) | `diagnostic_msgs/DiagnosticArray` | Whether residuals deserve their own topic |

### 2.1 Topics the device firmware publishes, at the followed commit

Inventory from the firmware source (`node-esp32/main/*.c`, every `dyne_mqtt_pub` call; the prefix `dyne/` is added
in `dyne_mqtt.c`) at dyne `66bc71f` (2026-12-04). The control-plane document (`docs/2026-09-14-mqtt-control-plane.md`)
describes `status`, `cfg/<id>/ack`, `field`, `sensor`, `rssi`, `rt` and `iface/<id>/residual`; the others were added later and are described in the firmware comments and in
`docs/2026-11-13-firmware-nodes.md`, `docs/2026-11-11-timesync-ota.md` and `docs/2026-11-13-pc-pipeline-rl.md`.
For the bridge, **the firmware source at the followed commit is the reference**; where a document and the source
differ, the source wins and the difference is noted here.

| Topic under `dyne/` | QoS / retained | Published from | Bridge, first version |
|---|---|---|---|
| `node/<id>/status` | 1 / yes (also the broker's last-will message `offline`) | `dyne_mqtt.c`, `main.c`, `dyne_ops.c`, `dyne_node_id.c` | yes: `/diagnostics` |
| `node/<id>/health` (uptime, reset reason, heap, AP signal, clock) | 0 / no | `dyne_ops.c` | yes: `/diagnostics` |
| `cfg/<id>/ack` | 1 / no | `main.c`, `node_v2.c` | yes: answer of the configure service |
| `node/<id>/shape` (binary `DSF1`) | 0 / no | `node_v2.c` (when `shape_every` > 0) | yes: room occupancy and distance field |
| `node/<id>/sensor` (temperature, humidity, pressure) | 0 / no | `sensors.c` | yes: `sensor_msgs` |
| `node/<id>/imu` (raw samples) | 0 / no | `dyne_imu.c` | yes: `sensor_msgs/Imu` |
| `node/<id>/imu_fused` | 0 / no | `node_v2.c` | later |
| `node/<id>/field` (1D), `node/<id>/field2d` | 0 / no | `main.c`, `node_v2.c` | later: `PointCloud2` |
| `node/<id>/rt`, `node/<id>/perf` | 0 / no | `main.c`, `node_v2.c` | later: `/diagnostics` |
| `node/<id>/tsync` (clock synchronisation) | 0 / no | `dyne_timesync.c` | later: `/diagnostics` |
| `node/<id>/rssi` | 0 / no | `rssi.c` | no by default: carries other devices' MAC addresses |
| `node/<id>/range`, `node/<id>/range_fed` (distance-sensor frames) | 0 or 1 / no | `dyne_range.c` | later: `sensor_msgs/Range` or `LaserScan` |
| `node/<id>/sense`, `node/<id>/sense/ack` | 0, 1 / no | `dyne_range.c`, `dyne_imu.c` | later |
| `node/<id>/innov` (assimilation innovation) | 0 / no | `main.c` | later |
| `iface/<id>/residual` | 0 / no | `main.c` | later |
| `node/<id>/ota`, `node/<id>/id/ack` | 1 / no | `dyne_ops.c`, `dyne_node_id.c` | no: firmware update and numbering are left to Dyne's own tools |

The devices subscribe to `dyne/cfg/<id>`, `dyne/ctl/all` and `dyne/ctl/<id>` (`dyne_mqtt.c`).

Points to handle in the bridge (none needs a change in Dyne):

- **Which number is `<id>`.** Most topics use the device number (`dyne_node_id()`), but `field`, `field2d`, `rt`,
  `perf`, `shape` and `innov` use the region number from the configuration (`node.idx`). They are normally equal;
  the bridge keys devices by the topic's number and reports the `idx` field of `status` next to it.
- **`status` has more fields than documented.** The `online` message also carries the chip, firmware version, boot
  partition, reset reason, solver, `id_src` and `up_s`; the other states carry `up_s`. The bridge passes unknown
  fields through as key-value pairs instead of rejecting them.
- **MAC and IP addresses** appear in `status` (`online`) and `rssi`. The bridge drops them by default (a parameter
  can keep them on a private network), so recordings and logs made from ROS 2 do not carry them.

### 2.2 Room shape: tiles to an occupancy grid and a point cloud

Sources at dyne `66bc71f`: the tile format in `docs/2026-11-13-pc-pipeline-rl.md` §5.2 and `scripts/dyne_shape_msg.py`;
the firmware sender in `node-esp32/main/node_v2.c` (`mode.shape_every`, default every 15 steps, about once a second);
the PC-side assembly in `scripts/twin_live.py` (`assemble`); the solid/free rule in `crates/dyne-export/src/walls.rs`
(`SolidRule`).

**Reading a tile.** A `DSF1` message has a 52-byte little-endian header (version 1, encoding 1 = three f32 planes,
region number, step, synchronised time stamp in µs, region origin `ix0, iy0` and size `nx, ny` in grid points, whole
grid size `gnx, gny` or 0, spacing `h` and grid origin `x0, y0` in metres, CRC-32 of the body) and a body of
`φ`, `d`, `w` as `nx·ny` f32 each, point `k = j·nx + i`. The bridge rejects a tile whose magic, version, encoding,
header length, body length or CRC-32 does not match, and counts the rejections in `/diagnostics`.

**Assembling.** As `twin_live.py` does: keep the latest tile per region; the whole grid is the largest of `gnx`
(`gny`) and `ix0 + nx` (`iy0 + ny`) over the tiles; all tiles must share `h`, `x0`, `y0` (else the tile is
rejected and reported); points not covered by any tile have `w = 0`. The bridge also keeps each tile's step, time
stamp and arrival time, and reports a region as stale in `/diagnostics` when no tile arrived for a set time
(parameter, default 5 s).

**Occupancy (`nav_msgs/OccupancyGrid`, topic `~/room/occupancy`).** The same rule as Dyne's exports
(`SolidRule`): a point is *observed* when `w > min_weight` (default 0); an observed point is occupied when `φ < 0`.

| Point | Cell value |
|---|---|
| observed, `φ < 0` | 100 |
| observed, `φ ≥ 0` | 0 |
| not observed | -1 (unknown), or 100 with parameter `unobserved: occupied` (as Dyne's USD and MJCF exports do by default) |

Geometry: each grid point stands for the square cell of one spacing around it (as in `docs-site/connect.md`), so
`info.resolution = h`, `info.width = gnx`, `info.height = gny`, and `info.origin` = `(x0 − h/2, y0 − h/2, 0)`
with identity orientation, in frame `dyne_room`. Row-major data with x fastest matches `k = j·nx + i`. Published
with a transient-local ("latched") profile, as map servers do, at most once per `publish_period` (default 1 s) and
only when a new tile arrived.

Unknown by default (instead of occupied) because ROS 2 tools (RViz, navigation) distinguish unknown cells
themselves; a user who wants Dyne's export behaviour sets the parameter. Level-0 choice, recorded here.

**Raw values (`sensor_msgs/PointCloud2`, topic `~/room/sdf`).** One point per grid point with fields `x`, `y`, `z`
(= 0), `phi`, `d`, `w`, all `FLOAT32`. `phi`, `d`, `w` are the tile's f32 values copied without conversion, so they
are bit-exact with the MQTT message; `x = x0 + i·h`, `y = y0 + j·h` are computed in f64 and rounded to f32 (not
bit-exact by nature; within half an f32 unit of the f64 value). Points not covered by any tile are left out,
so the cloud holds no NaN values (`is_dense = true`, `height = 1`).

**Tests (without hardware).** Tiles made with the same layout as `dyne_shape_msg.pack` (written here, not imported
from Dyne): a corrupted byte is rejected; two tiles assemble into the expected grid; occupancy cells match the rule
above on a hand-made 4 × 3 grid; `phi`, `d`, `w` in the point cloud equal the tile's bytes.

### 2.3 Point sensors and IMU samples

Sources at dyne `66bc71f`: `node-esp32/main/sensors.c` and `dyne_imu.c` (what is sent), `docs/2026-11-13-firmware-nodes.md`
§5.3, `docs/2026-11-11-timesync-ota.md` (the synchronised clock), and `scripts/imu_log.py` (Dyne's own conversion of
IMU samples to SI units).

**Time stamps.** Devices carry a synchronised clock in µs since 1970-01-01, referenced to the PC's time server; it
reads 0 before the first synchronisation. ROS 2 time is also counted from 1970, so the bridge uses the device's
synchronised time as `header.stamp` when it is non-zero, and the PC's receive time otherwise (and counts such
messages in `/diagnostics`). Frames: `dyne_node_<id>` for point sensors and `dyne_node_<id>_imu` for the IMU; where a
device sits in `dyne_room` is not in its messages, so the transform is left to the user (a static transform) for now.

**`dyne/node/<id>/sensor`** — `{"t_ms","ts_us","kind":"dht20"|"bme280","temp_c","temp_c_raw","rh"[,"pres_hpa"]}`
with two decimals, or `{"t_ms","ts_us","kind","err"}` on a failed read; period `mode.sensor_period_ms`.

| Field | ROS 2 topic | Type and conversion |
|---|---|---|
| `temp_c` (calibrated) | `~/node_<id>/temperature` | `sensor_msgs/Temperature`, °C as given |
| `rh` [%] | `~/node_<id>/humidity` | `sensor_msgs/RelativeHumidity`, fraction = `rh / 100` |
| `pres_hpa` [hPa] | `~/node_<id>/pressure` | `sensor_msgs/FluidPressure`, Pa = `pres_hpa × 100` |
| `temp_c_raw`, `kind`, `t_ms`, `err` | `/diagnostics` | key-value pairs; a read error is a WARN entry |

Variances are 0 ("unknown"). The temperature is the float64 nearest to the decimal text, as any JSON reader gives;
humidity and pressure involve one division or multiplication in float64, so the test compares them with exactly that
operation on the same text.

**`dyne/node/<id>/imu`** — one message per FIFO read (default every 100 ms at 104 Hz, about ten samples):
`{"seq","odr","fs_g","fs_dps","sa","sg","synced","us_per_tick","fit_resid_us","ovr","orphan","s":[[t_us,t_loc,ax,ay,az,gx,gy,gz],…]}`,
where `ax…gz` are the sensor's raw signed 16-bit values, `sa` is g per unit and `sg` degrees per second per unit.

- One `sensor_msgs/Imu` per sample on `~/node_<id>/imu`, in the order of `s`.
- Conversion as Dyne's `scripts/imu_log.py`: acceleration = raw × (`sa` × 9.80665) m/s², angular velocity =
  raw × ((`sg` × π) / 180) rad/s, in float64 with the factor computed first and in this order (rule R3 in section 4.1).
  The bridge's values are therefore bit-exact with the values `imu_log.py` computes before it formats them; its CSV
  files hold them rounded to 6 (acceleration) and 7 (angular velocity) decimals. The test checks the unrounded values.
- No orientation: `orientation_covariance[0] = −1` (the ROS convention for "not provided"); other covariances 0.
- Stamp: `t_us` when non-zero; otherwise the receive time shifted back by the difference of `t_loc` to the batch's
  last sample, so that the spacing between samples is kept.
- `seq`, `odr`, ranges, `synced`, clock fit, `ovr` (FIFO overruns) and `orphan` go to `/diagnostics`.
- Axes are the sensor chip's own; Dyne's analysis assumes all boards mounted the same way, and the bridge does not
  rotate them.

**Tests (without hardware).** Hand-written payloads in the firmware's format: a DHT20 and a BME280 reading and a read
error; an IMU batch with synced and unsynced samples, compared with the `imu_log.py` formula and with the expected
stamps.

Bit-exactness: values copied from a message (f32 shape values, JSON numbers written with 17 significant digits)
must reach the ROS 2 message unchanged; the test compares them bit for bit. Derived values (occupancy) are tested
against a reference computed from the same input.

## 3. Services

Sources at dyne `66bc71f`: `docs/2026-09-14-mqtt-control-plane.md` §2.1–2.3 and §3.6 (generation number `gen`);
`node-esp32/main/main.c` (`on_cfg`, `on_ctl`) and `node_v2.c` (`dyne_v2_on_cfg`) for what the firmware actually
answers.

**What the devices do.** A device subscribes to `dyne/cfg/<id>` (retained, QoS 1), `dyne/ctl/all` and
`dyne/ctl/<id>` (QoS 1). For every configuration it receives it publishes `dyne/cfg/<id>/ack`:
`{"ok":true,"idx":…,"gen":…,"crc32":"0x…"}` (the newer solver path adds `"wire":2`) or
`{"ok":false,"idx":…,"err":"…"}`, and on acceptance also `status` = `configured` with `gen`. `crc32` is the CRC-32
of the payload bytes as received. `gen` is a generation number that Dyne's tools set (increasing; UNIX seconds) and
the device echoes; it is 0 when the configuration has none. Control commands get no acknowledgement of their own;
their effect shows in `status` (`start` → `running`, then `done`; `start` without a configuration → `err`;
`stop` ends the run). Commands the firmware accepts:
`start`, `stop`, `report`, `reboot`, `health`, `timesync`, `range`, `pan`, `imu`, `node_id`, `ota_fw`, `ota_actor`,
`actor_rollback`.

**Services** (types in a small package `dyne_ros_msgs`, since no standard service carries a JSON text and a device
number; the all-device commands use the standard `std_srvs/Trigger`):

| Service | Type | Writes | Returns when |
|---|---|---|---|
| `~/configure` | `dyne_ros_msgs/srv/Configure`: `int32 device`, `string config_json`, `float32 timeout` → `bool accepted`, `uint32 gen`, `string crc32`, `bool crc_matches`, `string error` | `dyne/cfg/<device>` retained, QoS 1, payload bytes exactly as given | the device's `ack` arrives (or the timeout, default 5 s, passes: `accepted = false`, `error = "timeout"`) |
| `~/control` | `dyne_ros_msgs/srv/Control`: `int32 device` (−1 = all), `string command_json` → `bool sent`, `string error` | `dyne/ctl/<device>` or `dyne/ctl/all`, QoS 1 | the broker has acknowledged the publish |
| `~/start`, `~/stop`, `~/report` | `std_srvs/srv/Trigger` | `dyne/ctl/all` with `{"cmd":"start"}` etc. | the broker has acknowledged the publish |

- **The payload is not rewritten.** The configuration and command are Dyne's JSON text, passed unchanged, so the
  bridge does not define a second configuration format, and `crc_matches` compares the device's `crc32` with the
  CRC-32 of the bytes the bridge sent. The bridge does not add `gen`; the caller sets it as Dyne's tools do.
- **Only the matching answer counts.** `~/configure` takes the first `ack` on `dyne/cfg/<device>/ack` after its
  publish; one call per device at a time (a second call for the same device waits).
- **Commands left out of `~/start`/`~/stop`/`~/report`:** `reboot` and the sensor commands need `~/control`.
  The firmware-update and numbering commands (`ota_fw`, `ota_actor`, `actor_rollback`, `node_id`) are refused by
  `~/control` (`error = "not offered by the bridge"`), as their topics are left to Dyne's own tools
  (section 2.1).
- **Off by default.** These services change real devices, so they are created only when the parameter
  `enable_services` is true; by default the bridge only reads. Level-0 choice, recorded here.
- **Waiting for an effect** (for example until every device reports `running` after `start`) is left to the caller,
  who sees `status` on `/diagnostics`; a helper can be added later if needed.

**Tests without hardware.** A fake device in the test (a small MQTT client) answers `ack` as the firmware does,
including a rejection and a silent device (timeout); the test checks the retained payload bytes, `crc_matches`,
the refusal of the firmware-update commands, and that no service exists when `enable_services` is false.

## 4. Which Dyne version the bridge follows

The bridge reads Dyne's MQTT messages; it does not need Dyne's code. Options:

- (a) git submodule of dyne at a fixed commit, as erg does; the tests read Dyne's own `dyne_shape_msg.py` and fake
  devices;
- (b) a fixed commit recorded in a file (`DYNE_COMMIT`), the message formats re-implemented here, test messages
  generated once with Dyne's scripts at that commit and stored as files;
- (c) follow Dyne's main branch without a pin.

First recommendation: **(b)**, which keeps the bridge free of Dyne's build while making the followed version explicit;
moving the commit is its own issue and pull request (`cross-repo`), as for other pins.

**Followed commit: dyne `2de05d4`** (`2de05d422e6817f8bfc007eae75c09200c2d2847`, 2026-12-25, the v0.3.0 release
commit), since #31. Before: `66bc71f` (2026-12-04), from the first implementation (#8) until #31; the changes between
the two are in section 4.2. The file `DYNE_COMMIT` holds the hash; pena-meta `contracts.md` lists it under
"Pinned commits" (pena-meta#54).

Found while reading: **Dyne's MQTT topics and messages are not listed as a contract in pena-meta `contracts.md`**
(the table lists the device-to-device wire format, the envelope, the solver interface and the file formats). Once this
bridge depends on them, they are an interface used by two repositories. This should be proposed on pena-meta
(a new row, and a row in "Pinned commits" for dyne-ros) before the bridge depends on them; this record does not
change any contract. Draft: [`2026-12-04-proposal-mqtt-topics-as-contract.md`](2026-12-04-proposal-mqtt-topics-as-contract.md).

### 4.1 Rules copied from Dyne's PC-side code

The bridge reads only what the device firmware sends, but four rules come from Dyne's PC-side code. That code is
expected to move to a separate repository for the digital twin (named biot; pena-meta decision
`2026-12-11-dyne-as-partitioning-library.md`), while the firmware stays in dyne. As the coordinator advised in #15,
the rules are written here with their source, so the bridge depends on dyne only; when biot exists, a follow-up issue
checks whether any of them changed. Source: dyne `66bc71f`; "blob" is the git object id of the file at that commit.

| Rule | Source file (blob) | The rule |
|---|---|---|
| R1 tile format | `scripts/dyne_shape_msg.py` (`9d028513d1ad`), `docs/2026-11-13-pc-pipeline-rl.md` §5.2 (`adbe219d8264`) | section 2.2, "Reading a tile"; the firmware (`node-esp32/main/node_v2.c`) sends the same layout |
| R2 assembly | `scripts/twin_live.py` `assemble` (`49191d4496bb`) | latest tile per region; whole grid = max(`gnx`, `ix0 + nx`) by max(`gny`, `iy0 + ny`); every tile's `h`, `x0`, `y0` within 1e-6 of the first; uncovered points have `w = 0` |
| R3 IMU units | `scripts/imu_log.py` (`6ea7142dbdd0`) | `sa_si = float(sa) * 9.80665`; `sg_si = float(sg) * math.pi / 180.0`; value = raw × factor |
| R4 solid or free | `crates/dyne-export/src/walls.rs` `Shape::solid`, `SolidRule` (`692a45d59aaa`) | observed = `w > min_weight` (default 0); observed → solid when `phi < 0.0`; not observed → `unobserved_solid` (default true in Dyne; the bridge maps it to "unknown" unless `unobserved_occupied`, section 2.2) |

R1 is defined by what the firmware sends and stays with dyne (the coordinator in #15; pena-meta#54 keeps dyne as
the owner of the MQTT messages). R4 belongs to the environment-export contract, whose owner is to move; when it
moves, this table names the new source.

**Checked on 2026-12-26 (#29), after the twin moved to biot.** dyne removed the twin's files from its main branch
(dyne#477); biot was exported from dyne `60671f2` (its `EXPORTED_FROM_DYNE.md`). At biot `bca5772` and dyne
`2de05d4` (the v0.3.0 release commit):

| Rule | Where it is now | Compared with the blob above |
|---|---|---|
| R1 | dyne `scripts/dyne_shape_msg.py` and `docs/2026-11-13-pc-pipeline-rl.md` (kept in dyne for the firmware's host test); a copy in biot | identical (same blobs) |
| R2 | biot `scripts/twin_live.py` (`0477f81864e8`) | only a path in a usage comment changed (`crates\dyne-sim2d` → `crates\biot-sim2d`); `assemble` is unchanged |
| R3 | dyne `scripts/imu_log.py` | identical |
| R4 | biot `crates/biot-export/src/walls.rs` | identical (same blob) |

So the bridge's copied rules hold as they are; it still depends on dyne only, as the coordinator advised in #15.
The environment-export contract's owner in pena-meta `contracts.md` changes when biot releases the export
(pena-meta `decisions/2026-12-13-dyne-twin-move-and-library-first.md`); R4's row is then updated again.

### 4.2 What dyne's firmware sends differently since the pin

Compared on 2026-12-26 between dyne `66bc71f` and `2de05d4` (`node-esp32/main`); the documents the bridge cites did not
change. None of this breaks the bridge. Followed in #31 with the pin move to `2de05d4`: a `running` status with `err` is a
WARN; energy reports go to `/diagnostics` (`dyne/node/<id>/energy`); an `offline` by last will within `off_s` + 30 s
of an announced radio-off (`{"radio":"going_off","off_s":N}`) is a WARN ("offline (radio off on purpose)") instead of
an ERROR. The new commands need nothing: `~/control` passes them on.

| Change | Where | Effect on the bridge |
|---|---|---|
| `status` while `running` can carry `"joined":{"iface","step"}`, `"left":{…}`, `"rejoined":{"step"}`, or `"err":"join_late"` with fields (leaving and rejoining, dyne#143) | `node_v2.c` | passed through as key-value pairs (`joined.iface`, …); a `running` status that carries `err` is shown as OK with message `running`, which could be a WARN |
| new commands `leave`, `join` (dyne#143) and `energy_send`, `energy_stop`, `energy_radio` (energy measurement, dyne#310, #466; `energy_radio` turns the radio off on purpose) | `node_v2.c`, `dyne_energy.c` | `~/control` passes them on; a device that turned its radio off goes `offline` by its last will, which the bridge shows as an ERROR although it was intended |
| new topic `dyne/node/<id>/energy` (QoS 1; `bytes`, `rate`, `seconds`, `sent`, `err`, `elapsed_ms`, `stopped`, and radio state) | `dyne_energy.c` | not read; could go to `/diagnostics` |
| MQTT keepalive 5 s (was the ESP-IDF default, 120 s), so the broker sends the last will within about 7.5 s | `dyne_mqtt.c` | `offline (lwt)` arrives sooner; nothing to change |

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
3. Fill in the table of point 2: inventory of the firmware topics done (section 2.1); field names, units and rates of
   the first-version topics remain.
4. Then a first implementation issue: status → `/diagnostics`, with the unit and replay tests.
