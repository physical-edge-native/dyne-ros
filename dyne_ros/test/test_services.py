"""Tests of the configuration and control checks; they need neither ROS 2 nor a broker."""

import threading
import unittest
import zlib

from dyne_ros import services as sv

CONFIG = '{"ver":1,"gen":1789700000,"cluster":{"n_nodes":2,"dt":1e-4},"node":{"idx":1}}'


class CheckTest(unittest.TestCase):
    def test_config_unchanged(self):
        self.assertEqual(sv.check_config(CONFIG), CONFIG.encode())
        for bad in ("not json", "[1]", '"text"'):
            with self.assertRaises(sv.ServiceError, msg=bad):
                sv.check_config(bad)

    def test_command(self):
        self.assertEqual(sv.check_command('{"cmd":"start"}'), (b'{"cmd":"start"}', "start"))
        self.assertEqual(sv.check_command('{"cmd":"imu","odr":104}')[1], "imu")
        for refused in ("ota_fw", "ota_actor", "actor_rollback", "node_id"):
            with self.assertRaises(sv.ServiceError, msg=refused):
                sv.check_command('{"cmd":"%s"}' % refused)
        for bad in ("{}", '{"cmd":""}', '{"cmd":3}', "start"):
            with self.assertRaises(sv.ServiceError, msg=bad):
                sv.check_command(bad)

    def test_topics(self):
        self.assertEqual(sv.control_topic("dyne", -1), "dyne/ctl/all")
        self.assertEqual(sv.control_topic("dyne", 4), "dyne/ctl/4")
        self.assertEqual(sv.config_topic("dyne", 4), "dyne/cfg/4")
        with self.assertRaises(sv.ServiceError):
            sv.control_topic("dyne", -2)
        with self.assertRaises(sv.ServiceError):
            sv.config_topic("dyne", -1)

    def test_crc_text(self):
        self.assertEqual(sv.crc32_text(b"abc"), "0x%08X" % zlib.crc32(b"abc"))


class AckTest(unittest.TestCase):
    def test_parse(self):
        a = sv.parse_ack(b'{"ok":true,"idx":1,"gen":1789700000,"crc32":"0x5A2B1C3D","wire":2}')
        self.assertEqual((a.accepted, a.gen, a.crc32), (True, 1789700000, "0x5A2B1C3D"))
        r = sv.parse_ack(b'{"ok":false,"idx":1,"err":"bad bc key: robin"}')
        self.assertEqual((r.accepted, r.error), (False, "bad bc key: robin"))
        self.assertFalse(sv.parse_ack(b"garbage").accepted)
        self.assertFalse(sv.parse_ack(b'{"idx":1}').accepted)

    def test_crc_matches(self):
        sent = CONFIG.encode()
        good = sv.Ack(True, crc32=sv.crc32_text(sent).lower())
        self.assertTrue(sv.crc_matches(good, sent))
        self.assertFalse(sv.crc_matches(sv.Ack(True, crc32="0x00000000"), sent))
        self.assertFalse(sv.crc_matches(sv.Ack(False, crc32=sv.crc32_text(sent)), sent))

    def test_waiter(self):
        w = sv.AckWaiter()
        self.assertFalse(w.deliver(1, b'{"ok":true}'))  # nobody waiting
        w.expect(1)
        threading.Timer(0.05, w.deliver, args=(1, b'{"ok":true,"gen":7,"crc32":"0x1"}')).start()
        a = w.wait(1, 2.0)
        self.assertEqual((a.accepted, a.gen), (True, 7))
        w.expect(2)
        self.assertEqual(w.wait(2, 0.05).error, "timeout")
        # only the first answer counts
        w.expect(3)
        self.assertTrue(w.deliver(3, b'{"ok":false,"err":"first"}'))
        self.assertFalse(w.deliver(3, b'{"ok":true}'))
        self.assertEqual(w.wait(3, 0.1).error, "first")


if __name__ == "__main__":
    unittest.main()
