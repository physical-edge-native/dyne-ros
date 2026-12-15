"""Conversion of Dyne's device status messages, without ROS 2.

Reads the JSON payloads that Dyne's device firmware publishes on

- ``dyne/node/<id>/status`` (retained; ``state`` = online, configured, running, done, err, offline), and
- ``dyne/node/<id>/health`` (periodic: uptime, reset reason, heap, signal, clock),

as defined by the firmware at the Dyne commit in ``DYNE_COMMIT`` (``node-esp32/main/dyne_mqtt.c`` and
``dyne_ops.c``). The result is a plain :class:`DeviceStatus` that the ROS 2 node turns into a
``diagnostic_msgs/DiagnosticStatus``.

Numbers are kept as the exact text they had in the payload, so a value reaches ROS 2 unchanged.
MAC and IP addresses are dropped unless ``keep_addresses`` is set.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field

# Levels of diagnostic_msgs/DiagnosticStatus (as bytes values there; plain ints here).
OK = 0
WARN = 1
ERROR = 2
STALE = 3

# Keys that identify a device's network address. Dropped by default so that ROS 2 logs and bags
# made from the bridge do not carry them.
ADDRESS_KEYS = frozenset({"mac", "ip"})

_STATE_LEVEL = {
    "online": OK,
    "configured": OK,
    "running": OK,
    "done": OK,
    "err": ERROR,
}


class StatusError(ValueError):
    """A topic or payload that the bridge does not understand."""


@dataclass
class DeviceStatus:
    """One diagnostic entry for one device."""

    device: int
    kind: str  # "status", "health", "sensor", "imu", or "room" (the assembled room shape; device is then -1)
    level: int
    message: str
    values: list[tuple[str, str]] = field(default_factory=list)

    @property
    def name(self) -> str:
        if self.kind == "room":
            return "dyne/room"
        if self.kind == "status":
            return f"dyne/node/{self.device}"
        return f"dyne/node/{self.device}/{self.kind}"

    @property
    def hardware_id(self) -> str:
        if self.kind == "room":
            return "dyne-room"
        return f"dyne-node-{self.device}"


def parse_topic(topic: str, prefix: str = "dyne") -> tuple[int, str]:
    """Split ``<prefix>/node/<id>/<kind>`` into (device number, kind)."""
    parts = topic.split("/")
    if len(parts) != 4 or parts[0] != prefix or parts[1] != "node":
        raise StatusError(f"not a device topic: {topic!r}")
    try:
        device = int(parts[2])
    except ValueError as e:
        raise StatusError(f"device number is not an integer: {topic!r}") from e
    if parts[3] not in ("status", "health"):
        raise StatusError(f"unsupported kind: {topic!r}")
    return device, parts[3]


def _load(payload: bytes) -> dict:
    try:
        text = payload.decode("utf-8")
        # Keep numbers as their original text (bit-exact pass-through).
        obj = json.loads(text, parse_float=str, parse_int=str, parse_constant=str)
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        raise StatusError(f"payload is not UTF-8 JSON: {e}") from e
    if not isinstance(obj, dict):
        raise StatusError("payload is not a JSON object")
    return obj


def _flatten(obj, prefix: str, out: list[tuple[str, str]], keep_addresses: bool) -> None:
    if isinstance(obj, dict):
        for k, v in obj.items():
            if not keep_addresses and k in ADDRESS_KEYS:
                continue
            _flatten(v, f"{prefix}.{k}" if prefix else k, out, keep_addresses)
    elif isinstance(obj, list):
        for i, v in enumerate(obj):
            _flatten(v, f"{prefix}[{i}]", out, keep_addresses)
    elif obj is None:
        out.append((prefix, "null"))
    elif isinstance(obj, bool):
        out.append((prefix, "true" if obj else "false"))
    else:
        # str: either a JSON string or the original text of a number
        out.append((prefix, obj))


def parse(topic: str, payload: bytes, keep_addresses: bool = False, prefix: str = "dyne") -> DeviceStatus:
    """Convert one MQTT message on a status or health topic."""
    device, kind = parse_topic(topic, prefix)
    obj = _load(payload)
    values: list[tuple[str, str]] = []
    _flatten(obj, "", values, keep_addresses)

    if kind == "health":
        return DeviceStatus(device, kind, OK, "health", values)

    state = obj.get("state")
    if not isinstance(state, str):
        raise StatusError("status payload has no 'state'")
    if state == "offline":
        reason = obj.get("reason", "")
        # "lwt": the broker noticed a lost connection; other reasons are an announced leave.
        level = ERROR if reason == "lwt" else WARN
        message = f"offline ({reason})" if reason else "offline"
    elif state == "err":
        level = ERROR
        err = obj.get("err")
        message = f"err: {err}" if isinstance(err, str) else "err"
    else:
        level = _STATE_LEVEL.get(state, WARN)
        message = state
    return DeviceStatus(device, kind, level, message, values)
