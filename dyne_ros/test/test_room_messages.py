"""Tests of the room messages; they need ROS 2 (skipped without it) but no broker."""

import unittest

try:
    from sensor_msgs.msg import PointField

    from dyne_ros.bridge_node import to_occupancy_grid, to_point_cloud
except ImportError:  # no ROS 2 in this environment
    PointField = None

from dyne_ros import shape as sh

from test_shape import assembled


@unittest.skipIf(PointField is None, "ROS 2 is not available")
class RoomMessagesTest(unittest.TestCase):
    def test_occupancy_grid(self):
        _, g = assembled()
        msg = to_occupancy_grid(g, sh.occupancy(g), "dyne_room")
        self.assertEqual(msg.header.frame_id, "dyne_room")
        self.assertEqual((msg.info.width, msg.info.height), (4, 3))
        self.assertAlmostEqual(msg.info.resolution, 0.5)
        self.assertEqual((msg.info.origin.position.x, msg.info.origin.position.y), (0.75, -2.25))
        self.assertEqual(msg.info.origin.orientation.w, 1.0)
        self.assertEqual(list(msg.data), sh.occupancy(g))

    def test_point_cloud(self):
        _, g = assembled()
        msg = to_point_cloud(g, "dyne_room")
        self.assertEqual([f.name for f in msg.fields], ["x", "y", "z", "phi", "d", "w"])
        self.assertTrue(all(f.datatype == PointField.FLOAT32 for f in msg.fields))
        self.assertEqual((msg.height, msg.width, msg.point_step, msg.row_step), (1, 12, 24, 288))
        self.assertEqual(bytes(msg.data), sh.cloud_points(g)[1])


if __name__ == "__main__":
    unittest.main()
