"""Tests of the point-sensor and IMU conversion; they need neither ROS 2 nor a broker."""

import json
import math
import struct
import unittest

from dyne_ros import readings as rd


def bits(x: float) -> bytes:
    return struct.pack("<d", x)


# Payloads in the format of node-esp32/main/sensors.c and dyne_imu.c (hand-written, not recorded).
DHT20 = b'{"t_ms":123456,"ts_us":1765000000123456,"kind":"dht20","temp_c":25.40,"temp_c_raw":25.30,"rh":48.20}'
BME280 = b'{"t_ms":5000,"ts_us":0,"kind":"bme280","temp_c":25.10,"temp_c_raw":25.10,"rh":47.90,"pres_hpa":1013.25}'
FAILED = b'{"t_ms":5000,"ts_us":0,"kind":"dht20","err":"i2c read"}'

IMU = {
    "seq": 7, "odr": 104.0, "fs_g": 4, "fs_dps": 500, "sa": 1.220000e-04, "sg": 1.750000e-02, "synced": True,
    "us_per_tick": 25.00012, "fit_resid_us": 3, "ovr": 0, "orphan": 0,
    "s": [[1765000000100000, 9000000, 120, -45, 8196, 3, -2, 1],
          [1765000000109615, 9009615, 118, -44, 8199, 2, -2, 0]],
}
IMU_UNSYNCED = dict(IMU, synced=False, s=[[0, 9000000, 1, 2, 3, 4, 5, 6], [0, 9009615, 1, 2, 3, 4, 5, 6]])


class SensorTest(unittest.TestCase):
    def test_dht20(self):
        r = rd.parse_sensor(DHT20)
        self.assertEqual(r.time_us, 1765000000123456)
        self.assertEqual(bits(r.temperature_c), bits(float("25.40")))
        self.assertEqual(bits(r.humidity), bits(float("48.20") / 100.0))
        self.assertIsNone(r.pressure_pa)
        self.assertIsNone(r.error)
        self.assertEqual(dict(r.values)["temp_c_raw"], "25.3")

    def test_bme280(self):
        r = rd.parse_sensor(BME280)
        self.assertEqual(r.time_us, 0)
        self.assertEqual(bits(r.pressure_pa), bits(float("1013.25") * 100.0))

    def test_read_error(self):
        r = rd.parse_sensor(FAILED)
        self.assertEqual(r.error, "i2c read")
        self.assertIsNone(r.temperature_c)

    def test_bad(self):
        for p in (b"nope", b"[]", b'{"ts_us":0,"kind":"dht20"}', b'{"temp_c":"warm"}'):
            with self.assertRaises(rd.ReadingError, msg=p):
                rd.parse_sensor(p)


class ImuTest(unittest.TestCase):
    def test_units_match_dyne_imu_log(self):
        """Bit-exact with Dyne's scripts/imu_log.py at the followed commit (rule R3)."""
        b = rd.parse_imu(json.dumps(IMU).encode(), receive_us=1765000000200000)
        sa = float(IMU["sa"]) * 9.80665
        sg = float(IMU["sg"]) * math.pi / 180.0
        for sample, row in zip(b.samples, IMU["s"]):
            self.assertEqual([bits(v) for v in sample.acceleration], [bits(x * sa) for x in row[2:5]])
            self.assertEqual([bits(v) for v in sample.angular_velocity], [bits(x * sg) for x in row[5:8]])
            self.assertTrue(sample.synced)
            self.assertEqual(sample.stamp_us, row[0])
        v = dict(b.values)
        self.assertEqual((v["seq"], v["samples"], v["unsynced_samples"], v["synced"]), ("7", "2", "0", "true"))

    def test_order_of_operations(self):
        # sg * pi / 180 (left to right) and sg * (pi / 180) differ for some inputs; the bridge uses the former.
        sg = 0.02625183354820275  # one of about 29 % of values in [0.001, 0.1] where the orders differ
        self.assertNotEqual(bits(sg * math.pi / 180.0), bits(sg * (math.pi / 180.0)))
        b = rd.parse_imu(json.dumps(dict(IMU, sg=sg, s=[[1, 0, 0, 0, 0, 1, 0, 0]])).encode(), 0)
        self.assertEqual(bits(b.samples[0].angular_velocity[0]), bits(sg * math.pi / 180.0))

    def test_unsynced_stamps_keep_spacing(self):
        b = rd.parse_imu(json.dumps(IMU_UNSYNCED).encode(), receive_us=2000000)
        self.assertEqual([s.stamp_us for s in b.samples], [2000000 - 9615, 2000000])
        self.assertFalse(any(s.synced for s in b.samples))
        self.assertEqual(dict(b.values)["unsynced_samples"], "2")

    def test_bad(self):
        for obj in ({"sa": 1, "sg": 1}, dict(IMU, s=[[1, 2, 3]]), dict(IMU, s=[[1, 2, 3, 4, 5, 6, 7, "x"]]),
                    dict(IMU, s="none")):
            with self.assertRaises(rd.ReadingError, msg=obj):
                rd.parse_imu(json.dumps(obj).encode(), 0)


if __name__ == "__main__":
    unittest.main()
