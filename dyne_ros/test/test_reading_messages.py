"""Tests of the point-sensor and IMU messages; they need ROS 2 (skipped without it) but no broker."""

import json
import unittest

try:
    from sensor_msgs.msg import FluidPressure, RelativeHumidity, Temperature

    from dyne_ros.bridge_node import stamp_from_us, to_imu_messages, to_sensor_messages
except ImportError:  # no ROS 2 in this environment
    Temperature = None

from dyne_ros import readings as rd

from test_readings import BME280, FAILED, IMU, IMU_UNSYNCED


@unittest.skipIf(Temperature is None, "ROS 2 is not available")
class ReadingMessagesTest(unittest.TestCase):
    def test_stamp(self):
        t = stamp_from_us(1765000000123456)
        self.assertEqual((t.sec, t.nanosec), (1765000000, 123456000))

    def test_sensor(self):
        r = rd.parse_sensor(BME280)
        msgs = dict(to_sensor_messages(r, "dyne_node_3", stamp_from_us(5)))
        self.assertEqual(sorted(msgs), ["humidity", "pressure", "temperature"])
        self.assertIsInstance(msgs["temperature"], Temperature)
        self.assertIsInstance(msgs["humidity"], RelativeHumidity)
        self.assertIsInstance(msgs["pressure"], FluidPressure)
        self.assertEqual(msgs["temperature"].temperature, r.temperature_c)
        self.assertEqual(msgs["humidity"].relative_humidity, r.humidity)
        self.assertEqual(msgs["pressure"].fluid_pressure, r.pressure_pa)
        self.assertEqual(msgs["pressure"].header.frame_id, "dyne_node_3")
        self.assertEqual(to_sensor_messages(rd.parse_sensor(FAILED), "f", stamp_from_us(0)), [])

    def test_imu(self):
        b = rd.parse_imu(json.dumps(IMU).encode(), 0)
        msgs = to_imu_messages(b, "dyne_node_3_imu")
        self.assertEqual(len(msgs), 2)
        m = msgs[1]
        self.assertEqual(m.header.frame_id, "dyne_node_3_imu")
        self.assertEqual((m.header.stamp.sec, m.header.stamp.nanosec), (1765000000, 109615000))
        self.assertEqual(m.orientation_covariance[0], -1.0)
        self.assertEqual((m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z),
                         b.samples[1].acceleration)
        self.assertEqual((m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z),
                         b.samples[1].angular_velocity)
        u = to_imu_messages(rd.parse_imu(json.dumps(IMU_UNSYNCED).encode(), 3_000_000), "x")
        self.assertEqual([(x.header.stamp.sec, x.header.stamp.nanosec) for x in u], [(2, 990385000), (3, 0)])


if __name__ == "__main__":
    unittest.main()
