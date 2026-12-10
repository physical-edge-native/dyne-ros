"""Tests of the room shape conversion; they need neither ROS 2 nor a broker."""

import struct
import unittest
import zlib

from dyne_ros import shape as sh

# A hand-made 4 x 3 room in two tiles (regions 0 and 1, each 2 x 3 points), spacing 0.5 m, origin (1, -2).
#   j=2:  free   wall   | free   unobs
#   j=1:  free   wall   | wall   free
#   j=0:  unobs  free   | free   free
PHI = {  # (i, j): phi
    (0, 0): 0.3, (1, 0): 0.2, (2, 0): 0.4, (3, 0): 0.6,
    (0, 1): 0.25, (1, 1): -0.05, (2, 1): -0.1, (3, 1): 0.5,
    (0, 2): 0.1, (1, 2): -0.2, (2, 2): 0.15, (3, 2): 0.7,
}
UNOBSERVED = {(0, 0), (3, 2)}


def tile(region, ix0):
    phi, d, w = [], [], []
    for j in range(3):
        for i in range(ix0, ix0 + 2):
            phi.append(PHI[(i, j)])
            d.append(abs(PHI[(i, j)]) + 0.001 * i)
            w.append(0.0 if (i, j) in UNOBSERVED else 1.5 + j)
    return sh.pack_tile(region, 120 + region, 1765000000000000 + region, ix0, 0, 2, 3, 4, 3,
                        0.5, 1.0, -2.0, phi, d, w)


def assembled():
    a = sh.Assembler()
    a.add(sh.parse_tile(tile(0, 0)), now=10.0)
    a.add(sh.parse_tile(tile(1, 2)), now=10.5)
    return a, a.assemble()


class TileTest(unittest.TestCase):
    def test_round_trip(self):
        t = sh.parse_tile(tile(1, 2))
        self.assertEqual((t.region, t.step, t.ix0, t.nx, t.ny, t.gnx, t.gny), (1, 121, 2, 2, 3, 4, 3))
        self.assertEqual(t.time_us, 1765000000000001)
        self.assertEqual((t.h, t.x0, t.y0), (0.5, 1.0, -2.0))
        self.assertEqual(struct.unpack("<f", t.phi[4:8])[0], struct.unpack("<f", struct.pack("<f", 0.6))[0])

    def test_rejections(self):
        good = tile(0, 0)
        body = good[52:]
        cases = {
            "corrupted byte": good[:60] + bytes([good[60] ^ 1]) + good[61:],
            "short": good[:40],
            "magic": b"DSF2" + good[4:],
            "version": good[:4] + b"\x02" + good[5:],
            "encoding": good[:5] + b"\x02" + good[6:],
            "header length": good[:6] + struct.pack("<H", 48) + good[8:],
            "body length": good + b"\x00\x00\x00\x00",
        }
        for name, payload in cases.items():
            with self.assertRaises(sh.ShapeError, msg=name):
                sh.parse_tile(payload)
        # truncated body with a matching CRC is still rejected by its length
        cut = body[:-4]
        head = bytearray(good[:52])
        head[48:52] = struct.pack("<I", zlib.crc32(cut))
        with self.assertRaises(sh.ShapeError):
            sh.parse_tile(bytes(head) + cut)

    def test_different_grid_rejected(self):
        a = sh.Assembler()
        a.add(sh.parse_tile(tile(0, 0)), now=0.0)
        other = sh.pack_tile(1, 1, 0, 2, 0, 2, 3, 4, 3, 0.25, 1.0, -2.0, [0.0] * 6, [0.0] * 6, [1.0] * 6)
        with self.assertRaises(sh.ShapeError):
            a.add(sh.parse_tile(other), now=0.0)
        # a newer tile of the same region with a new grid replaces it
        a.add(sh.parse_tile(sh.pack_tile(0, 2, 0, 0, 0, 2, 3, 4, 3, 0.25, 1.0, -2.0,
                                         [0.0] * 6, [0.0] * 6, [1.0] * 6)), now=1.0)
        self.assertEqual(a.tiles[0].h, 0.25)


class AssembleTest(unittest.TestCase):
    def test_grid_and_bytes(self):
        _, g = assembled()
        self.assertEqual((g.nx, g.ny, g.h, g.x0, g.y0), (4, 3, 0.5, 1.0, -2.0))
        self.assertTrue(all(g.covered))
        for (i, j), v in PHI.items():
            k = j * 4 + i
            self.assertEqual(g.phi[4 * k:4 * k + 4], struct.pack("<f", v), (i, j))

    def test_uncovered_points_are_unobserved(self):
        a = sh.Assembler()
        a.add(sh.parse_tile(tile(1, 2)), now=0.0)
        g = a.assemble()
        self.assertEqual((g.nx, g.ny), (4, 3))
        self.assertEqual(g.covered[:2], [False, False])
        self.assertEqual(sh.occupancy(g)[:2], [sh.UNKNOWN, sh.UNKNOWN])

    def test_stale(self):
        a, _ = assembled()
        self.assertEqual(a.stale(now=14.0, after=5.0), [])
        self.assertEqual(a.stale(now=15.2, after=5.0), [0])


class OccupancyTest(unittest.TestCase):
    def test_rule(self):
        _, g = assembled()
        U, F, O = sh.UNKNOWN, sh.FREE, sh.OCCUPIED
        self.assertEqual(sh.occupancy(g), [U, F, F, F,
                                           F, O, O, F,
                                           F, O, F, U])
        self.assertEqual(sh.occupancy(g, unobserved_occupied=True)[0], O)
        # a weight threshold above 1.5 makes row 0 unobserved
        self.assertEqual(sh.occupancy(g, min_weight=1.5)[:4], [U, U, U, U])


class CloudTest(unittest.TestCase):
    def test_points_bit_exact(self):
        _, g = assembled()
        n, data = sh.cloud_points(g)
        self.assertEqual((n, len(data)), (12, 12 * 24))
        for idx in range(n):
            x, y, z = struct.unpack_from("<fff", data, 24 * idx)
            i, j = idx % 4, idx // 4
            self.assertEqual((x, y, z), (1.0 + 0.5 * i, -2.0 + 0.5 * j, 0.0))
            k = j * 4 + i
            self.assertEqual(data[24 * idx + 12:24 * idx + 24],
                             bytes(g.phi[4 * k:4 * k + 4] + g.d[4 * k:4 * k + 4] + g.w[4 * k:4 * k + 4]))


if __name__ == "__main__":
    unittest.main()
