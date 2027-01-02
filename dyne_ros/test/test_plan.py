"""Tests of the plan reader; they need neither ROS 2 nor a broker."""

import json
import pathlib
import tempfile
import unittest

from dyne_ros import plan as pl
from dyne_ros import status as st

HEAT3 = pathlib.Path(__file__).parent / "data" / "plans" / "heat3"


class PlanTest(unittest.TestCase):
    def test_heat3(self):
        """The plan of dyne's guide, as `dyne partition` printed it (data/plans/README.md)."""
        p = pl.load_plan(HEAT3)
        self.assertEqual((p.version, p.kind, p.mode, p.task), (1, "exact_partition", "exact", "infer"))
        self.assertEqual([(q.id, q.device, q.units) for q in p.parts], [(0, "desk", 99), (1, "lab", 83), (2, "shelf", 10)])
        self.assertEqual(sum(q.units for q in p.parts), 16 * 12)
        self.assertEqual([q.target_class for q in p.parts], ["cpu", "cpu", "mcu"])
        self.assertEqual(p.parts[2].artifact, "parts/part-0002.wasm")
        self.assertEqual([(i.id, i.a, i.b, i.bytes) for i in p.interfaces], [(0, 0, 1, 72), (1, 0, 2, 40), (2, 1, 2, 48)])
        self.assertEqual(p.interfaces[0].link, ("desk", "lab"))
        self.assertEqual((p.equivalence, p.stability), ("bit_exact", "verified"))
        self.assertEqual(p.fallbacks, ["desk", "lab", "shelf"])

    def test_statuses(self):
        out = pl.plan_statuses(pl.load_plan(HEAT3))
        self.assertEqual([s.name for s in out], ["dyne/plan", "dyne/plan/part_0", "dyne/plan/part_1", "dyne/plan/part_2"])
        self.assertTrue(all(s.level == st.OK and s.hardware_id == "dyne-plan" for s in out))
        self.assertEqual(out[0].message, "3 parts on 3 devices, bit_exact")
        v = dict(out[0].values)
        self.assertEqual((v["parts"], v["interfaces"], v["fallbacks"]), ("3", "3", "desk,lab,shelf"))
        self.assertEqual(v["interface_1"], "part 0 - part 2, 40 bytes at 1000/1 Hz")
        self.assertEqual(out[3].message, "on shelf: 10 units")
        self.assertEqual(dict(out[3].values)["class"], "mcu")

    def test_units(self):
        self.assertEqual(pl.count_units([[0, 7], [16, 16]]), 9)
        for bad in ([[3, 2]], [[1]], [["a", 2]], ["x"]):
            with self.assertRaises(pl.PlanError, msg=bad):
                pl.count_units(bad)

    def test_refusals(self):
        good = json.loads((HEAT3 / "plan.json").read_text())
        cases = {
            "not json": "{",
            "not an object": "[1]",
            "other version": json.dumps(dict(good, version=2)),
            "no parts": json.dumps({k: v for k, v in good.items() if k != "parts"}),
            "part without device": json.dumps(dict(good, parts=[{"id": 0, "units": [[0, 1]]}])),
        }
        for name, text in cases.items():
            with self.assertRaises(pl.PlanError, msg=name):
                pl.parse_plan(text)
        with self.assertRaises(pl.PlanError) as e:
            pl.parse_plan(json.dumps(dict(good, version=2)))
        self.assertIn("version 2 is not supported", str(e.exception))

    def test_missing_folder(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(pl.PlanError) as e:
                pl.load_plan(d)
        self.assertIn("cannot read", str(e.exception))
        self.assertEqual(pl.error_status("x").name, "dyne/plan")
        self.assertEqual(pl.error_status("x").level, st.ERROR)

    def test_extra_fields_are_ignored(self):
        good = json.loads((HEAT3 / "plan.json").read_text())
        good["a_field_from_a_newer_dyne"] = {"anything": 1}
        self.assertEqual(len(pl.parse_plan(json.dumps(good)).parts), 3)


class DevicesTest(unittest.TestCase):
    def test_parse(self):
        self.assertEqual(pl.parse_devices("desk=1, lab=2,shelf=3"), {"desk": 1, "lab": 2, "shelf": 3})
        self.assertEqual(pl.parse_devices(""), {})
        for bad in ("desk", "desk=x", "=1", "desk=1,desk=2", "desk=-1"):
            with self.assertRaises(pl.PlanError, msg=bad):
                pl.parse_devices(bad)

    def test_unknown(self):
        p = pl.load_plan(HEAT3)
        self.assertEqual(pl.unknown_devices(p, {"desk": 1, "kitchen": 9}), ["kitchen"])

    def test_part_states(self):
        p = pl.load_plan(HEAT3)
        states = {
            1: pl.DeviceState(st.OK, "running", (("state", "running"), ("idx", "0"), ("step", "500"), ("mac", "-"))),
            3: pl.DeviceState(st.OK, "done", (("state", "done"), ("idx", "2"), ("crc32", "0xE834131E"))),
        }
        out = pl.part_statuses(p, {"desk": 1, "lab": 2, "shelf": 3}, states)
        self.assertEqual([s.name for s in out], ["dyne/plan/part_0", "dyne/plan/part_1", "dyne/plan/part_2"])
        self.assertEqual((out[0].level, out[0].message), (st.OK, "on desk: 99 units; device 1: running"))
        v0 = dict(out[0].values)
        self.assertEqual((v0["device_number"], v0["device.state"], v0["device.step"]), ("1", "running", "500"))
        self.assertNotIn("device.mac", v0)  # only the state's own keys are copied
        self.assertEqual((out[1].level, out[1].message), (st.STALE, "on lab: 83 units; no status from dyne/node/2 yet"))
        v2 = dict(out[2].values)
        self.assertEqual(v2["reported_crc32"], "0xE834131E")
        self.assertNotIn("correct", out[2].message)  # reported, never judged
        none = pl.part_statuses(p, {}, states)
        self.assertTrue(all(s.level == st.WARN and "no device number given" in s.message for s in none))

    def test_state_level_is_kept(self):
        p = pl.load_plan(HEAT3)
        out = pl.part_statuses(p, {"desk": 1}, {1: pl.DeviceState(st.ERROR, "offline (lwt)", ())})
        self.assertEqual((out[0].level, out[0].message), (st.ERROR, "on desk: 99 units; device 1: offline (lwt)"))


if __name__ == "__main__":
    unittest.main()
