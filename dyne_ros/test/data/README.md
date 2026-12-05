# Test messages

Synthetic payloads in the format Dyne's device firmware publishes at the commit in `DYNE_COMMIT`
(`node-esp32/main/dyne_mqtt.c`, `dyne_ops.c`, `main.c`). They are written by hand, not recorded from devices:
the MAC address is the placeholder `AA:BB:CC:DD:EE:FF` and the IP address is from the documentation range
`192.0.2.0/24`. File name: `<topic with / replaced by _>.json`.
