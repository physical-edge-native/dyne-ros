"""Point-sensor readings and IMU samples from Dyne's devices, without ROS 2.

Reads the JSON payloads that Dyne's device firmware publishes on

- ``dyne/node/<id>/sensor`` (``node-esp32/main/sensors.c``): temperature, humidity, pressure, or a read error;
- ``dyne/node/<id>/imu`` (``node-esp32/main/dyne_imu.c``): one batch of raw IMU samples,

at the Dyne commit in ``DYNE_COMMIT``. Design: section 2.3 of
``docs/design/2026-12-01-topics-and-messages.md``; the IMU conversion is rule R3 of section 4.1
(Dyne's ``scripts/imu_log.py``).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

# Standard gravity, as in Dyne's scripts/imu_log.py.
G0 = 9.80665


class ReadingError(ValueError):
    """A payload that the bridge does not understand."""


def _load(payload: bytes) -> dict:
    try:
        obj = json.loads(payload.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as e:
        raise ReadingError(f"payload is not UTF-8 JSON: {e}") from e
    if not isinstance(obj, dict):
        raise ReadingError("payload is not a JSON object")
    return obj


def _text(v) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    return str(v)


@dataclass
class SensorReading:
    time_us: int  # synchronised clock (µs since 1970); 0 when the device is not synchronised
    temperature_c: float | None = None  # calibrated
    humidity: float | None = None  # fraction 0..1
    pressure_pa: float | None = None
    error: str | None = None
    values: list[tuple[str, str]] = field(default_factory=list)  # for /diagnostics


def parse_sensor(payload: bytes) -> SensorReading:
    obj = _load(payload)
    try:
        time_us = int(obj.get("ts_us", 0))
    except (TypeError, ValueError) as e:
        raise ReadingError("ts_us is not an integer") from e
    values = [(k, _text(obj[k])) for k in ("kind", "t_ms", "ts_us", "temp_c_raw") if k in obj]
    r = SensorReading(max(time_us, 0), values=values)
    if "err" in obj:
        r.error = _text(obj["err"])
        return r
    try:
        if "temp_c" in obj:
            r.temperature_c = float(obj["temp_c"])
        if "rh" in obj:
            r.humidity = float(obj["rh"]) / 100.0
        if "pres_hpa" in obj:
            r.pressure_pa = float(obj["pres_hpa"]) * 100.0
    except (TypeError, ValueError) as e:
        raise ReadingError(f"reading is not a number: {e}") from e
    if r.temperature_c is None and r.humidity is None and r.pressure_pa is None:
        raise ReadingError("no reading and no error")
    return r


@dataclass
class ImuSample:
    stamp_us: int  # synchronised time, or receive time shifted by the device's local clock
    synced: bool
    acceleration: tuple[float, float, float]  # m/s², sensor axes
    angular_velocity: tuple[float, float, float]  # rad/s, sensor axes


@dataclass
class ImuBatch:
    samples: list[ImuSample]
    values: list[tuple[str, str]]  # for /diagnostics


IMU_INFO_KEYS = ("seq", "odr", "fs_g", "fs_dps", "sa", "sg", "synced", "us_per_tick", "fit_resid_us",
                 "ovr", "orphan")


def parse_imu(payload: bytes, receive_us: int) -> ImuBatch:
    """Convert one IMU batch. ``receive_us`` is the PC's receive time (µs since 1970).

    Units as Dyne's imu_log.py: acceleration = raw * (sa * G0), angular velocity = raw * (sg * pi / 180).
    A sample with t_us == 0 (device not synchronised) is stamped with the receive time minus the
    difference of its local time t_loc to the batch's last sample, so the spacing is kept.
    """
    obj = _load(payload)
    try:
        sa = float(obj["sa"]) * G0
        sg = float(obj["sg"]) * math.pi / 180.0
        rows = obj["s"]
    except (KeyError, TypeError, ValueError) as e:
        raise ReadingError(f"IMU batch lacks sa, sg or s: {e}") from e
    if not isinstance(rows, list):
        raise ReadingError("IMU samples 's' is not a list")
    parsed = []
    for row in rows:
        if not isinstance(row, list) or len(row) != 8:
            raise ReadingError(f"IMU sample is not [t_us, t_loc, ax, ay, az, gx, gy, gz]: {row!r}")
        try:
            t_us, t_loc = int(row[0]), int(row[1])
            raw = [int(x) for x in row[2:8]]
        except (TypeError, ValueError) as e:
            raise ReadingError(f"IMU sample has a non-integer value: {row!r}") from e
        parsed.append((t_us, t_loc, raw))
    last_loc = parsed[-1][1] if parsed else 0
    samples = []
    for t_us, t_loc, raw in parsed:
        synced = t_us > 0
        stamp = t_us if synced else receive_us - (last_loc - t_loc)
        samples.append(ImuSample(stamp, synced,
                                 tuple(x * sa for x in raw[0:3]),
                                 tuple(x * sg for x in raw[3:6])))
    values = [(k, _text(obj[k])) for k in IMU_INFO_KEYS if k in obj]
    values.append(("samples", str(len(samples))))
    values.append(("unsynced_samples", str(sum(not s.synced for s in samples))))
    return ImuBatch(samples, values)
