"""Room shape tiles from Dyne's devices, without ROS 2.

Reads the binary ``DSF1`` tiles that Dyne's devices publish on ``dyne/node/<region>/shape``
(format at the Dyne commit in ``DYNE_COMMIT``: ``docs/2026-11-13-pc-pipeline-rl.md`` §5.2 and
``scripts/dyne_shape_msg.py``), assembles the latest tile of each region into the whole grid as
``scripts/twin_live.py`` does, and derives an occupancy grid with the rule of Dyne's exports
(``SolidRule`` in ``crates/dyne-export/src/walls.rs``).

The values ``phi``, ``d`` and ``w`` are kept as the tile's own 4-byte f32 values, so they reach
ROS 2 bit for bit. Design: section 2.2 of ``docs/design/2026-12-01-topics-and-messages.md``.
"""

from __future__ import annotations

import struct
import zlib
from dataclasses import dataclass

MAGIC = b"DSF1"
VERSION = 1
ENC_F32 = 1
HEADER = struct.Struct("<4sBBHHHIQHHHHHHfffI")
assert HEADER.size == 52

# Tolerance for "same grid" between tiles, as in Dyne's scripts/twin_live.py.
GRID_TOLERANCE = 1e-6

OCCUPIED = 100
FREE = 0
UNKNOWN = -1


class ShapeError(ValueError):
    """A tile that the bridge does not accept."""


@dataclass(frozen=True)
class Tile:
    region: int
    step: int
    time_us: int  # synchronised clock (µs since 1970), 0 before synchronisation
    ix0: int
    iy0: int
    nx: int
    ny: int
    gnx: int
    gny: int
    h: float
    x0: float
    y0: float
    phi: bytes  # nx*ny little-endian f32, point k = j*nx + i
    d: bytes
    w: bytes


def parse_tile(payload: bytes) -> Tile:
    """Read and check one ``DSF1`` message."""
    if len(payload) < HEADER.size:
        raise ShapeError(f"tile shorter than its header ({len(payload)} bytes)")
    (magic, ver, enc, hlen, region, _res, step, time_us, ix0, iy0, nx, ny, gnx, gny,
     h, x0, y0, crc) = HEADER.unpack_from(payload)
    if magic != MAGIC:
        raise ShapeError(f"not a DSF1 tile (magic {magic!r})")
    if ver != VERSION:
        raise ShapeError(f"unsupported tile version {ver}")
    if enc != ENC_F32:
        raise ShapeError(f"unsupported value encoding {enc}")
    if hlen != HEADER.size:
        raise ShapeError(f"unexpected header length {hlen}")
    n = nx * ny
    if n == 0:
        raise ShapeError("empty tile")
    body = payload[HEADER.size:]
    if len(body) != 12 * n:
        raise ShapeError(f"body is {len(body)} bytes, expected {12 * n}")
    if zlib.crc32(body) & 0xFFFFFFFF != crc:
        raise ShapeError("CRC-32 of the body does not match")
    if not h > 0:
        raise ShapeError(f"grid spacing is not positive ({h})")
    return Tile(region, step, time_us, ix0, iy0, nx, ny, gnx, gny, h, x0, y0,
                bytes(body[:4 * n]), bytes(body[4 * n:8 * n]), bytes(body[8 * n:]))


def pack_tile(region: int, step: int, time_us: int, ix0: int, iy0: int, nx: int, ny: int,
              gnx: int, gny: int, h: float, x0: float, y0: float,
              phi, d, w) -> bytes:
    """Build a ``DSF1`` message (used by tests and replay tools; same layout as Dyne's ``pack``)."""
    n = nx * ny
    if not (len(phi) == len(d) == len(w) == n):
        raise ValueError("phi, d, w must have nx*ny values")
    body = struct.pack(f"<{n}f", *phi) + struct.pack(f"<{n}f", *d) + struct.pack(f"<{n}f", *w)
    head = HEADER.pack(MAGIC, VERSION, ENC_F32, HEADER.size, region, 0, step, time_us,
                       ix0, iy0, nx, ny, gnx, gny, h, x0, y0, zlib.crc32(body) & 0xFFFFFFFF)
    return head + body


@dataclass
class Grid:
    """The assembled room: planes of gnx*gny little-endian f32, point k = j*gnx + i."""

    nx: int
    ny: int
    h: float
    x0: float
    y0: float
    phi: bytearray
    d: bytearray
    w: bytearray
    covered: list  # bool per point: inside some tile

    def values(self, plane: bytearray) -> tuple:
        return struct.unpack(f"<{self.nx * self.ny}f", plane)


class Assembler:
    """Keeps the latest tile of each region and assembles them."""

    def __init__(self) -> None:
        self.tiles: dict[int, Tile] = {}
        self.arrival: dict[int, float] = {}

    def add(self, tile: Tile, now: float) -> None:
        for other in self.tiles.values():
            if other.region == tile.region:
                continue
            if (abs(other.h - tile.h) > GRID_TOLERANCE or abs(other.x0 - tile.x0) > GRID_TOLERANCE
                    or abs(other.y0 - tile.y0) > GRID_TOLERANCE):
                raise ShapeError(
                    f"region {tile.region}: grid (h={tile.h}, origin {tile.x0},{tile.y0}) differs from "
                    f"region {other.region} (h={other.h}, origin {other.x0},{other.y0})")
            break
        self.tiles[tile.region] = tile
        self.arrival[tile.region] = now

    def stale(self, now: float, after: float) -> list[int]:
        return sorted(r for r, t in self.arrival.items() if now - t > after)

    def assemble(self) -> Grid | None:
        if not self.tiles:
            return None
        ts = [self.tiles[r] for r in sorted(self.tiles)]
        gnx = max(max(t.gnx for t in ts), max(t.ix0 + t.nx for t in ts))
        gny = max(max(t.gny for t in ts), max(t.iy0 + t.ny for t in ts))
        g = Grid(gnx, gny, ts[0].h, ts[0].x0, ts[0].y0,
                 bytearray(4 * gnx * gny), bytearray(4 * gnx * gny), bytearray(4 * gnx * gny),
                 [False] * (gnx * gny))
        for t in ts:
            for j in range(t.ny):
                src = 4 * j * t.nx
                k0 = (t.iy0 + j) * gnx + t.ix0
                dst = 4 * k0
                for plane, data in ((g.phi, t.phi), (g.d, t.d), (g.w, t.w)):
                    plane[dst:dst + 4 * t.nx] = data[src:src + 4 * t.nx]
                g.covered[k0:k0 + t.nx] = [True] * t.nx
        return g


def occupancy(grid: Grid, min_weight: float = 0.0, unobserved_occupied: bool = False) -> list[int]:
    """Cell values for nav_msgs/OccupancyGrid, row-major with x fastest.

    Observed (w > min_weight) and phi < 0: occupied; observed otherwise: free;
    not observed: unknown, or occupied when ``unobserved_occupied``.
    """
    phi = grid.values(grid.phi)
    w = grid.values(grid.w)
    unobserved = OCCUPIED if unobserved_occupied else UNKNOWN
    out = []
    for k in range(grid.nx * grid.ny):
        if w[k] > min_weight:
            out.append(OCCUPIED if phi[k] < 0 else FREE)
        else:
            out.append(unobserved)
    return out


POINT = struct.Struct("<ff4s4s4s4s")  # x, y, z, phi, d, w
ZERO_F32 = struct.pack("<f", 0.0)


def cloud_points(grid: Grid) -> tuple[int, bytes]:
    """Points for sensor_msgs/PointCloud2 (fields x, y, z, phi, d, w; float32; little-endian).

    Only points inside a tile are included. phi, d and w are the tiles' own bytes.
    """
    out = bytearray()
    count = 0
    for j in range(grid.ny):
        y = grid.y0 + j * grid.h
        for i in range(grid.nx):
            k = j * grid.nx + i
            if not grid.covered[k]:
                continue
            x = grid.x0 + i * grid.h
            b = 4 * k
            out += POINT.pack(x, y, ZERO_F32, grid.phi[b:b + 4], grid.d[b:b + 4], grid.w[b:b + 4])
            count += 1
    return count, bytes(out)
