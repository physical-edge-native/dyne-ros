"""Configuration and control of Dyne's devices, without ROS 2.

The checks and the waiting for a device's answer, used by the node's services. Formats at the Dyne
commit in ``DYNE_COMMIT``: ``dyne/cfg/<id>`` (retained) is answered on ``dyne/cfg/<id>/ack`` with
``{"ok":true,"idx":…,"gen":…,"crc32":"0x…"}`` or ``{"ok":false,"idx":…,"err":"…"}``
(``node-esp32/main/main.c`` and ``node_v2.c``); ``dyne/ctl/<id>`` and ``dyne/ctl/all`` take
``{"cmd":…}`` and are not answered. Design: section 3 of
``docs/design/2026-12-01-topics-and-messages.md``.

Payloads are passed unchanged: the bridge checks them but never rewrites them.
"""

from __future__ import annotations

import json
import threading
import zlib
from dataclasses import dataclass

# Commands the bridge does not send: firmware updates and device numbering are left to Dyne's own tools.
REFUSED_COMMANDS = frozenset({"ota_fw", "ota_actor", "actor_rollback", "node_id"})

DEFAULT_TIMEOUT = 5.0


class ServiceError(ValueError):
    """A request the bridge does not send."""


def crc32_text(payload: bytes) -> str:
    """CRC-32 as the firmware writes it in its answer ("0x%08X")."""
    return "0x%08X" % (zlib.crc32(payload) & 0xFFFFFFFF)


def _object(text: str, what: str) -> dict:
    try:
        obj = json.loads(text)
    except json.JSONDecodeError as e:
        raise ServiceError(f"{what} is not JSON: {e}") from e
    if not isinstance(obj, dict):
        raise ServiceError(f"{what} is not a JSON object")
    return obj


def check_config(config_json: str) -> bytes:
    """The configuration as the bytes to send (unchanged), after checking it is a JSON object."""
    _object(config_json, "configuration")
    return config_json.encode("utf-8")


def check_command(command_json: str) -> tuple[bytes, str]:
    """The command as the bytes to send (unchanged), and its name."""
    obj = _object(command_json, "command")
    cmd = obj.get("cmd")
    if not isinstance(cmd, str) or not cmd:
        raise ServiceError("command has no 'cmd'")
    if cmd in REFUSED_COMMANDS:
        raise ServiceError(f"command '{cmd}' is not offered by the bridge (use Dyne's own tools)")
    return command_json.encode("utf-8"), cmd


def control_topic(prefix: str, device: int) -> str:
    if device == -1:
        return f"{prefix}/ctl/all"
    if device < 0:
        raise ServiceError(f"device number {device} is not valid (-1 means all)")
    return f"{prefix}/ctl/{device}"


def config_topic(prefix: str, device: int) -> str:
    if device < 0:
        raise ServiceError(f"device number {device} is not valid")
    return f"{prefix}/cfg/{device}"


@dataclass
class Ack:
    accepted: bool
    gen: int = 0
    crc32: str = ""
    error: str = ""


def parse_ack(payload: bytes) -> Ack:
    try:
        obj = json.loads(payload.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        return Ack(False, error=f"answer is not JSON: {e}")
    if not isinstance(obj, dict) or not isinstance(obj.get("ok"), bool):
        return Ack(False, error="answer has no 'ok'")
    if not obj["ok"]:
        return Ack(False, error=str(obj.get("err", "rejected")))
    gen = obj.get("gen", 0)
    return Ack(True, gen=gen if isinstance(gen, int) and gen >= 0 else 0, crc32=str(obj.get("crc32", "")))


class AckWaiter:
    """Waits for one device's answer; one configuration per device at a time."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._device_locks: dict[int, threading.Lock] = {}
        self._pending: dict[int, tuple[threading.Event, list]] = {}

    def device_lock(self, device: int) -> threading.Lock:
        with self._lock:
            return self._device_locks.setdefault(device, threading.Lock())

    def expect(self, device: int) -> None:
        """Call before publishing, so an answer that arrives at once is not lost."""
        with self._lock:
            self._pending[device] = (threading.Event(), [])

    def deliver(self, device: int, payload: bytes) -> bool:
        """An answer arrived; True if someone was waiting for it."""
        with self._lock:
            slot = self._pending.get(device)
            if slot is None or slot[0].is_set():
                return False
            slot[1].append(parse_ack(payload))
            slot[0].set()
            return True

    def wait(self, device: int, timeout: float) -> Ack:
        with self._lock:
            event, box = self._pending[device]
        got = event.wait(timeout)
        with self._lock:
            self._pending.pop(device, None)
        return box[0] if got else Ack(False, error="timeout")


def crc_matches(ack: Ack, sent: bytes) -> bool:
    return ack.accepted and ack.crc32.upper() == crc32_text(sent).upper()
