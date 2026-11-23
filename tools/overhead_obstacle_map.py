#!/usr/bin/env python3
"""Ground-truth-assisted overhead-obstacle map for one Gazebo world (simulation evaluation only).

Not perception: it reads the world's collision mesh, which no robot sensor provides. It marks the
static geometry that intersects Ridgeback's vertical envelope but never crosses the plane of the
two 2D LiDARs, so neither LiDAR can map it (tabletops, shelves). Every such triangle is clipped to
the envelope, projected to the floor and rasterised conservatively (any cell it touches), then
dilated by an allowance for the SLAM map's misalignment with the world (0.06-0.11 m measured in
the RoboCup arena on 2026-11-21). Geometry the LiDARs see is left to SLAM, and so is invisible
geometry lying entirely within COVERED_M of it (a 0.10 m baseboard 0.01 m proud of its wall, a
cabinet's top above its own walls): the 0.05 m margin kept to the visible face covers it, and
dilating it would only narrow every doorway. Edges and centroid are sampled, so a tabletop on
corner legs stays marked.

SLAM's ``map`` frame starts at the robot's spawn pose, so the geometry is moved into that frame
(``--spawn x y yaw``, world origin by default) before it is rasterised; the provenance records the
spawn and the mission launch refuses any other. Two images are written: ``<world>.pgm`` (marked
cells occupied, the rest free) for a costmap layer combined by maximum, and ``<world>.keepout.pgm``
(marked cells occupied, the rest unknown) for Nav2's KeepoutFilter, which keeps the marked cells
lethal where SLAM has not mapped the floor yet without ever making an unknown cell free.

    python3 tools/overhead_obstacle_map.py --world robocup_hcc_arena
"""
import argparse
import hashlib
import json
import math
import os
import re
import struct

import numpy as np
from matplotlib.path import Path as MPath

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORLDS = os.path.join(ROOT, 'src/ridgeback_autonomy_gz/sim/worlds')
OUT = os.path.join(ROOT, 'src/ridgeback_autonomy_gz/sim/overhead_obstacles')
# docs/robot/geometry.md: base_link 0.02617 m above the wheel-contact plane; both 2D LiDARs at
# +0.2264 m in base_link; the mast with the D455 tops out at +1.095 m.
FLOOR_TO_BASE = 0.02617
LIDAR_PLANE_M = FLOOR_TO_BASE + 0.2264
ENVELOPE_M = (0.03, FLOOR_TO_BASE + 1.095 + 0.03)       # above floor contact; mast top + 0.03 m
LIDAR_BAND_M = 0.005                                       # a triangle this near the plane is seen
RESOLUTION = 0.05
DILATION_M = 0.10
COVERED_M = 0.03                                           # below the 0.05 m navigation margin


def world_to_map(triangles, spawn):
    """World-frame triangles in the SLAM map frame, which starts at the spawn pose (x, y, yaw)."""
    x, y, yaw = spawn
    c, s = math.cos(-yaw), math.sin(-yaw)
    out = triangles.copy()
    dx, dy = triangles[..., 0] - x, triangles[..., 1] - y
    out[..., 0], out[..., 1] = c * dx - s * dy, s * dx + c * dy
    return out


def write_map(base, image_name, cells, lo, shape, other):
    """A trinary map_server image and YAML: ``cells`` occupied, everything else ``other``."""
    image = np.where(cells, 0, other).astype(np.uint8)[::-1]       # PGM row 0 is the top
    with open(base + '.pgm', 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (shape[1], shape[0]))
        f.write(image.tobytes())
    with open(base + '.yaml', 'w') as f:
        f.write(f'image: {image_name}\nmode: trinary\nresolution: {RESOLUTION:.4f}\n'
                f'origin: [{lo[0]:.4f}, {lo[1]:.4f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


def stl_triangles(path):
    data = open(path, 'rb').read()
    if data[:5] == b'solid' and b'facet' in data[:300]:
        v = np.array(re.findall(rb'vertex\s+(\S+)\s+(\S+)\s+(\S+)', data), float)
        return v.reshape(-1, 3, 3)
    n = struct.unpack('<I', data[80:84])[0]
    rec = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return rec['v'].reshape(-1, 3, 3).astype(float)


def clip(triangle, z0, z1):
    """The triangle's part with z0 <= z <= z1, projected to xy, or None."""
    poly = list(triangle)
    for z, keep in ((z0, lambda p: p[2] >= z0), (z1, lambda p: p[2] <= z1)):
        out = []
        for i, a in enumerate(poly):
            c = poly[i - 1]
            if keep(a):
                if not keep(c):
                    out.append(c + (a - c) * (z - c[2]) / (a[2] - c[2]))
                out.append(a)
            elif keep(c):
                out.append(c + (a - c) * (z - c[2]) / (a[2] - c[2]))
        poly = out
        if not poly:
            return None
    return np.array(poly)[:, :2]


def samples(piece, step=0.05):
    """Points along the outline's edges every ``step``, and its centroid."""
    out = [piece.mean(0)]
    for a, b in zip(piece, np.roll(piece, -1, 0)):
        n = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
        out += [a + (b - a) * k / n for k in range(n)]
    return np.array(out)


def segment_distance(points, segments):
    """Distance from each point to the nearest of ``segments`` (N, 2, 2)."""
    a, b = segments[:, 0], segments[:, 1]
    ab = b - a
    length2 = np.maximum((ab * ab).sum(1), 1e-12)
    best = np.full(len(points), np.inf)
    for i, p in enumerate(points):
        t = np.clip(((p - a) * ab).sum(1) / length2, 0.0, 1.0)
        best[i] = np.hypot(*(p - (a + t[:, None] * ab)).T).min()
    return best


def invisible_pieces(triangles):
    """Envelope-clipped xy outlines of the triangles that never cross the LiDAR plane and are not
    within COVERED_M of what the LiDARs see; also the number skipped as covered."""
    zmin, zmax = triangles[:, :, 2].min(1), triangles[:, :, 2].max(1)
    seen = (zmin <= LIDAR_PLANE_M + LIDAR_BAND_M) & (zmax >= LIDAR_PLANE_M - LIDAR_BAND_M)
    in_envelope = (zmax > ENVELOPE_M[0]) & (zmin < ENVELOPE_M[1])
    visible = []
    for tri in triangles[seen]:
        cut = clip(tri, LIDAR_PLANE_M - 1e-4, LIDAR_PLANE_M + 1e-4)
        if cut is not None and len(cut) >= 2:
            visible.append((cut.min(0), cut.max(0)) if np.ptp(cut[:, 0]) < 1e-9 or np.ptp(cut[:, 1]) < 1e-9
                           else (cut[0], cut[np.argmax(np.linalg.norm(cut - cut[0], axis=1))]))
    visible = np.array(visible)
    pieces, covered = [], 0
    for tri in triangles[in_envelope & ~seen]:
        piece = clip(tri, *ENVELOPE_M)
        if piece is None or not len(piece):
            continue
        pts = samples(piece)
        near = visible[(np.minimum(visible[:, 0], visible[:, 1]) <= pts.max(0) + 0.1).all(1)
                       & (np.maximum(visible[:, 0], visible[:, 1]) >= pts.min(0) - 0.1).all(1)]
        if len(near) and segment_distance(pts, near).max() <= COVERED_M:
            covered += 1
            continue
        pieces.append(piece)
    return pieces, covered


def rasterise(pieces, lo, shape):
    """Cells any piece touches (cell squares, not only centres)."""
    occupied = np.zeros(shape, bool)
    half = RESOLUTION * math.sqrt(0.5)
    for piece in pieces:
        c0, r0 = np.floor((piece.min(0) - lo) / RESOLUTION).astype(int) - 1
        c1, r1 = np.ceil((piece.max(0) - lo) / RESOLUTION).astype(int) + 1
        rows, cols = np.mgrid[max(r0, 0):min(r1, shape[0] - 1) + 1, max(c0, 0):min(c1, shape[1] - 1) + 1]
        centres = np.stack([lo[0] + (cols.ravel() + 0.5) * RESOLUTION, lo[1] + (rows.ravel() + 0.5) * RESOLUTION], 1)
        if np.ptp(piece[:, 0]) < 1e-9 or np.ptp(piece[:, 1]) < 1e-9 or len(piece) < 3:
            # A vertical face seen from above: a segment.
            a, b = piece[0], piece[-1] if len(piece) > 1 else piece[0]
            ab = b - a
            t = np.clip(((centres - a) @ ab) / max(ab @ ab, 1e-12), 0, 1)
            inside = np.hypot(*(centres - (a + t[:, None] * ab)).T) <= half
        else:
            inside = MPath(piece).contains_points(centres, radius=half) | \
                MPath(piece[::-1]).contains_points(centres, radius=half)
        occupied[rows.ravel()[inside], cols.ravel()[inside]] = True
    return occupied


def dilate(occupied, radius_m):
    from scipy import ndimage
    free_distance = ndimage.distance_transform_edt(~occupied) * RESOLUTION
    return free_distance <= radius_m


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--world', default='robocup_hcc_arena')
    parser.add_argument('--out', default=OUT)
    parser.add_argument('--spawn', type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=('X', 'Y', 'YAW'),
                        help='robot spawn pose in the world (m, m, rad): the SLAM map frame')
    args = parser.parse_args()
    sdf_path = os.path.join(WORLDS, f'{args.world}.sdf')
    sdf = open(sdf_path).read()
    mesh = re.search(r'<collision.*?<uri>([^<]+\.stl)</uri>', sdf, re.S).group(1)
    mesh_path = os.path.join(WORLDS, mesh)
    triangles = world_to_map(stl_triangles(mesh_path), args.spawn)
    pieces, covered = invisible_pieces(triangles)
    xy = triangles[:, :, :2].reshape(-1, 2)
    lo = np.floor((xy.min(0) - 1.0) / RESOLUTION) * RESOLUTION
    hi = np.ceil((xy.max(0) + 1.0) / RESOLUTION) * RESOLUTION
    shape = tuple(np.round((hi - lo)[::-1] / RESOLUTION).astype(int))
    raw = rasterise(pieces, lo, shape)
    occupied = dilate(raw, DILATION_M)
    os.makedirs(args.out, exist_ok=True)
    base = os.path.join(args.out, args.world)
    write_map(base, f'{args.world}.pgm', occupied, lo, shape, 254)                       # rest free
    write_map(base + '.keepout', f'{args.world}.keepout.pgm', occupied, lo, shape, 205)  # rest unknown
    provenance = {
        'what': 'ground-truth-assisted overhead-obstacle map for simulation evaluation; not a perception result',
        'world': args.world, 'source_mesh': os.path.relpath(mesh_path, ROOT),
        'source_mesh_sha256': hashlib.sha256(open(mesh_path, 'rb').read()).hexdigest(),
        'frame': 'SLAM map: the world moved to the robot spawn below',
        'valid_spawn_xyyaw': [float(v) for v in args.spawn],
        'envelope_m': [round(v, 4) for v in ENVELOPE_M], 'lidar_plane_m': round(LIDAR_PLANE_M, 4),
        'resolution_m': RESOLUTION, 'dilation_m': DILATION_M,
        'covered_by_visible_m': COVERED_M, 'triangles_covered': covered, 'triangles_marked': len(pieces), 'cells_raw': int(raw.sum()), 'cells_marked': int(occupied.sum()),
        'generator': 'tools/overhead_obstacle_map.py',
    }
    with open(base + '.provenance.json', 'w') as f:
        json.dump(provenance, f, indent=2)
    print(json.dumps(provenance, indent=2))


if __name__ == '__main__':
    main()
