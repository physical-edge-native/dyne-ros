"""Tests of the ROS 2 message building; they need ROS 2 (skipped without it) but no broker."""

import pathlib
import unittest

try:
    from diagnostic_msgs.msg import DiagnosticStatus

    from dyne_ros.bridge_node import to_diagnostic_array
except ImportError:  # no ROS 2 in this environment
    DiagnosticStatus = None

from dyne_ros import status as st

DATA = pathlib.Path(__file__).parent / "data"


@unittest.skipIf(DiagnosticStatus is None, "ROS 2 is not available")
class DiagnosticArrayTest(unittest.TestCase):
    def test_status_and_health(self):
        a = st.parse("dyne/node/3/status", (DATA / "status_offline_lwt.json").read_bytes())
        b = st.parse("dyne/node/3/health", (DATA / "health.json").read_bytes())
        msg = to_diagnostic_array([a, b])
        self.assertEqual(len(msg.status), 2)
        s0, s1 = msg.status
        self.assertEqual(s0.level, DiagnosticStatus.ERROR)
        self.assertEqual((s0.name, s0.hardware_id, s0.message), ("dyne/node/3", "dyne-node-3", "offline (lwt)"))
        self.assertEqual(s1.level, DiagnosticStatus.OK)
        self.assertEqual(s1.name, "dyne/node/3/health")
        self.assertEqual({kv.key: kv.value for kv in s1.values}["sync.drift_ppm"], "3.250")

    def test_levels_match_ros(self):
        self.assertEqual(DiagnosticStatus.OK, bytes([st.OK]))
        self.assertEqual(DiagnosticStatus.WARN, bytes([st.WARN]))
        self.assertEqual(DiagnosticStatus.ERROR, bytes([st.ERROR]))
        self.assertEqual(DiagnosticStatus.STALE, bytes([st.STALE]))


if __name__ == "__main__":
    unittest.main()
