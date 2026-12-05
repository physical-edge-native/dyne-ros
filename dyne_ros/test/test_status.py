"""Tests of the status conversion; they need neither ROS 2 nor a broker.

Run with pytest (colcon test) or with `python -m unittest` from the package directory.
"""

import pathlib
import re
import unittest

from dyne_ros import status as st

DATA = pathlib.Path(__file__).parent / "data"


def load(name: str) -> bytes:
    return (DATA / name).read_bytes().strip()


class TopicTest(unittest.TestCase):
    def test_device_and_kind(self):
        self.assertEqual(st.parse_topic("dyne/node/7/status"), (7, "status"))
        self.assertEqual(st.parse_topic("dyne/node/12/health"), (12, "health"))
        self.assertEqual(st.parse_topic("lab/node/3/status", prefix="lab"), (3, "status"))

    def test_rejects_other_topics(self):
        for t in ("dyne/node/x/status", "dyne/node/1/shape", "dyne/cfg/1", "other/node/1/status",
                  "dyne/node/1/status/extra"):
            with self.assertRaises(st.StatusError, msg=t):
                st.parse_topic(t)


class StatusTest(unittest.TestCase):
    def test_levels_and_messages(self):
        cases = {
            "status_online.json": (st.OK, "online"),
            "status_running.json": (st.OK, "running"),
            "status_done.json": (st.OK, "done"),
            "status_err.json": (st.ERROR, "err: start without configuration"),
            "status_offline_lwt.json": (st.ERROR, "offline (lwt)"),
            "status_offline_reboot.json": (st.WARN, "offline (reboot)"),
        }
        for name, (level, message) in cases.items():
            s = st.parse("dyne/node/2/status", load(name))
            self.assertEqual((s.level, s.message), (level, message), name)
            self.assertEqual(s.name, "dyne/node/2")
            self.assertEqual(s.hardware_id, "dyne-node-2")

    def test_unknown_state_is_a_warning(self):
        s = st.parse("dyne/node/1/status", b'{"state":"sleeping"}')
        self.assertEqual((s.level, s.message), (st.WARN, "sleeping"))

    def test_addresses_dropped_by_default(self):
        s = st.parse("dyne/node/2/status", load("status_online.json"))
        keys = dict(s.values)
        self.assertNotIn("mac", keys)
        self.assertNotIn("ip", keys)
        self.assertEqual(keys["id_src"], "config")
        kept = dict(st.parse("dyne/node/2/status", load("status_online.json"), keep_addresses=True).values)
        self.assertEqual(kept["mac"], "AA:BB:CC:DD:EE:FF")
        self.assertEqual(kept["ip"], "192.0.2.12")

    def test_numbers_pass_through_as_text(self):
        """Every number reaches the key-value list as exactly the text it had in the payload."""
        raw = load("status_done.json")
        values = dict(st.parse("dyne/node/2/status", raw).values)
        self.assertEqual(values["l2"], "1.2345678901234567e-4")
        self.assertEqual(values["linf"], "3.4000000000000002e-4")
        self.assertEqual(values["up_s"], "400")
        # all numeric tokens of the payload appear unchanged
        tokens = re.findall(rb':(-?[0-9][0-9.eE+-]*)', raw)
        self.assertEqual(sorted(t.decode() for t in tokens),
                         sorted(v for k, v in values.items() if re.fullmatch(r'-?[0-9][0-9.eE+-]*', v)))

    def test_health_is_flattened(self):
        s = st.parse("dyne/node/5/health", load("health.json"))
        self.assertEqual((s.kind, s.level, s.name), ("health", st.OK, "dyne/node/5/health"))
        v = dict(s.values)
        self.assertEqual(v["ts_us"], "1764950000123456")
        self.assertEqual(v["busy"], "false")
        self.assertEqual(v["sync.drift_ppm"], "3.250")
        self.assertEqual(v["sync.pps.en"], "false")
        self.assertEqual(v["hist[2]"], "3")

    def test_bad_payloads(self):
        for payload in (b"not json", b"[1,2]", b"\xff\xfe", b'{"idx":1}'):
            with self.assertRaises(st.StatusError, msg=payload):
                st.parse("dyne/node/1/status", payload)


if __name__ == "__main__":
    unittest.main()
