# Draft: Cross-repository proposal — Dyne's MQTT topics and messages as a contract

- Date: 2026-12-04
- Issue: #2 (point 4 of `2026-12-01-topics-and-messages.md`)
- Status: **draft for pena-meta**. dyne-ros does not open issues on pena-meta itself; the coordinator is asked in #2
  to file it (or to say that it is not needed). Nothing in pena-meta or dyne is changed by this file.
- This draft was written by an AI assistant.

## Proposed issue on pena-meta

**Title:** Cross-repository proposal: list Dyne's MQTT topics and messages in `contracts.md`, and dyne-ros's pin

**Background.** dyne-ros (created 2026-12-01, [decision](https://github.com/physical-edge-native/pena-meta/blob/main/decisions/2026-12-01-ecosystem-extensions.md))
will read Dyne's MQTT messages on a PC and turn them into ROS 2 topics and services. `contracts.md` lists the
device-to-device wire format, the envelope, the solver interface, the model file, the virtual network, the rules for
leaving and rejoining, and the environment export — but not the MQTT topics and messages between the devices and
the PC. Today only Dyne's own scripts read them, so a change to them affects only Dyne. Once dyne-ros reads them,
they are used by two repositories, and a change in Dyne would silently break the bridge.

**What the bridge reads** (definitions in dyne, as of `4dd4aff`, unchanged since `c463b67`):

| Messages | Defined in | Version marker |
|---|---|---|
| Control plane: `dyne/cfg/<id>`, `dyne/cfg/<id>/ack`, `dyne/ctl/all`, `dyne/ctl/<id>`, `dyne/node/<id>/status`, `field`, `sensor`, `rssi`, `rt`, `dyne/iface/<id>/residual` (JSON) | `docs/2026-09-14-mqtt-control-plane.md` | `"ver": 1` in the configuration only |
| Shape tile `dyne/node/<id>/shape` (binary, `DSF1`) | `scripts/dyne_shape_msg.py` (reference reader), source `docs/2026-11-13-pc-pipeline-rl.md` | version byte = 1 |
| IMU samples `dyne/node/<id>/imu` and `sense` status (JSON) | `docs/2026-11-13-firmware-nodes.md` | none |

**Proposal.**

1. Add a row to "Interfaces owned by dyne":
   `MQTT topics and messages between devices and the PC` — defined in the three documents above — current version
   `as of dyne <commit>` (control-plane `ver` 1, shape tile version 1) — used by dyne, dyne-ros.
2. Add a row to "Pinned commits": dyne-ros depends on dyne at `<commit>`, recorded in a file `DYNE_COMMIT` in
   dyne-ros; the test messages are generated with Dyne's scripts at that commit. Moving it is its own issue and pull
   request in dyne-ros, as for other pins.
3. No change to Dyne itself. In particular, the messages keep their present form; the bridge adapts to them.

**Options.**

- (a) Add both rows now, with the current dyne commit — **recommended**: Dyne is still changing its PC-side messages
  (room shape work is active), and the row makes such changes visible as cross-repository changes before the bridge
  is built on them.
- (b) Add the rows when the first bridge code that reads a message is merged, with the commit it was tested against.
  Less bookkeeping now; changes in Dyne until then are not flagged.
- (c) Do not list them: the bridge follows Dyne's main branch and fixes breakages as they come. Simplest, but
  conflicts with the rule that other repositories depend on Dyne at a fixed commit.

**Not proposed here.** A version number for the control-plane messages as a whole, or a machine-readable schema:
both would be changes to Dyne and are left to Dyne's maintainers if the need appears.

## Level

Adding a row to `contracts.md` is a change in pena-meta; whether it is needed is asked in #2 (`needs-coordinator`).
If the coordinator judges it a level-2 matter, it goes to the maintainer.
