# dyne-ros

A ROS 2 bridge for [Dyne](https://github.com/physical-edge-native/dyne): a package `dyne_ros` that runs on a PC,
turns Dyne's MQTT messages into ROS 2 topics (the room twin's shape and fields, and the status of each device) and
offers Dyne's configuration and control as ROS 2 services, so that the twin can be viewed in RViz and used from
other ROS 2 nodes. Part of the [Physical-Edge Native Architecture](https://physical-edge-native.github.io/) project.

**Status: just started. Nothing here yet.**

- The bridge runs on the PC only. Dyne's devices do not run ROS 2, and their messages stay as Dyne defines them.
- It does not claim to be better than other ways of connecting devices to ROS 2; it is one way to reach Dyne
  from ROS 2 tools.
- Why this repository exists: the pena-meta decision
  [PENA tools as extensions of ROS 2, preCICE and Isaac Sim](https://github.com/physical-edge-native/pena-meta/blob/main/decisions/2026-12-01-ecosystem-extensions.md).

This README was written with an AI assistant.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.
