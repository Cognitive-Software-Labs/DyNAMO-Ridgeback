"""Planar scene geometry for scenario checks and independent clearance evaluation.

APPROXIMATE geometric assessment (no simulator contact information exists, see the
infrastructure report): obstacles are the oriented collision boxes of the Gazebo world
SDF and of the scenario objects, sliced to a height band; the robot is the planner's
parking footprint (Nav2 outline plus basket hull); G1's lower body is a disc. Distances
are SIGNED: negative values are penetration depths (separating-axis test), so an
intersection is never reported as a non-negative clearance. All values are in the world
frame. Nothing here is used by the robot software.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

import common  # noqa: F401  (sys.path, bytecode)
from common import GZ_ASSETS, GZ_WORLDS, NAV2_PARAMS

G1_LOWER_BODY_RADIUS_M = 0.19   # parking_planner.G1_LOWER_BODY_RADIUS_M (envelope of feet and shins)


@dataclass(frozen=True)
class Box:
    name: str
    cx: float
    cy: float
    yaw: float
    sx: float
    sy: float
    z0: float
    z1: float

    def polygon(self):
        return rect(self.cx, self.cy, self.yaw, self.sx, self.sy)


def rect(cx, cy, yaw, sx, sy):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([(cx + c * x - s * y, cy + s * x + c * y)
                     for x, y in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))])


def transform(points, x, y, yaw):
    p = np.asarray(points, float)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack((x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]))


def _pose(el):
    p = el.find('pose')
    return [float(v) for v in p.text.split()] if p is not None and p.text and p.text.strip() else [0.0] * 6


def _compose(parent, child):
    """Planar pose composition (x, y, z, yaw) of parent then child."""
    c, s = math.cos(parent[3]), math.sin(parent[3])
    return (parent[0] + c * child[0] - s * child[1], parent[1] + s * child[0] + c * child[1],
            parent[2] + child[2], parent[3] + child[3])


# Worlds that are the same building as a Gazebo world. Isaac's parking_demo_s2.usda only sublayers
# parking_demo.usda (it names the south-east room's workstation), and the collision boxes of the Isaac
# parking_demo stage equal those of Gazebo's parking_demo.sdf (31 of 31 boxes, no x/y difference;
# verified 2026-12-06 with pxr, isaac_eval_2026-12-06/work/usd_boxes.py).
WORLD_ALIAS = {'parking_demo_s2': 'parking_demo'}


# Isaac-only worlds without a Gazebo SDF: their collision boxes, from the USD (floor top z 0.05).
# parking_room.usda: interior x, y in [-5, 5], walls 0.20 thick and 2.0 tall.
ISAAC_ONLY_WORLDS = {
    'parking_room': (('walls/north', 0.0, 5.1, 10.4, 0.2), ('walls/south', 0.0, -5.1, 10.4, 0.2),
                     ('walls/east', 5.1, 0.0, 0.2, 10.0), ('walls/west', -5.1, 0.0, 0.2, 10.0)),
}


def world_boxes(world: str, *, skip=('floor',)):
    """Oriented collision boxes of a Gazebo world SDF (models -> links -> collisions)."""
    if world in ISAAC_ONLY_WORLDS:
        return [Box(n, cx, cy, 0.0, sx, sy, 0.05, 2.05) for n, cx, cy, sx, sy in ISAAC_ONLY_WORLDS[world]]
    root = ET.parse(Path(GZ_WORLDS) / f'{WORLD_ALIAS.get(world, world)}.sdf').getroot()
    out = []
    for model in root.iter('model'):
        mp = _pose(model)
        m = (mp[0], mp[1], mp[2], mp[5])
        for link in model.iter('link'):
            lp = _pose(link)
            lk = _compose(m, (lp[0], lp[1], lp[2], lp[5]))
            for col in link.iter('collision'):
                size = col.find('geometry/box/size')
                if size is None:
                    continue
                cp = _pose(col)
                cx, cy, cz, yaw = _compose(lk, (cp[0], cp[1], cp[2], cp[5]))
                sx, sy, sz = map(float, size.text.split())
                name = f"{model.get('name')}/{col.get('name')}"
                if any(k in name for k in skip):
                    continue
                out.append(Box(name, cx, cy, yaw, sx, sy, cz - sz / 2, cz + sz / 2))
    return out


def object_boxes(layout, floor_z=0.0):
    """Collision boxes of the scenario objects (world_layout objects), as scenario_metrics.py."""
    catalog = yaml.safe_load(open(GZ_ASSETS))['objects']
    out = []
    for item in layout['objects']:
        sdf = ET.parse(Path(GZ_ASSETS).parent / catalog[item['asset']]['resource']).getroot()
        yaw = math.radians(item['yaw_deg'])
        for col in sdf.iter('collision'):
            box, cyl = col.find('geometry/box/size'), col.find('geometry/cylinder')
            if box is not None:
                sx, sy, sz = map(float, box.text.split())
            elif cyl is not None:
                sx = sy = 2 * float(cyl.find('radius').text)
                sz = float(cyl.find('length').text)
            else:
                continue
            px, py, pz = map(float, col.find('pose').text.split()[:3]) if col.find('pose') is not None else (0, 0, 0)
            ox = item['x'] + px * math.cos(yaw) - py * math.sin(yaw)
            oy = item['y'] + px * math.sin(yaw) + py * math.cos(yaw)
            out.append(Box(f"object:{item['name']}", ox, oy, yaw, sx, sy, floor_z + pz - sz / 2, floor_z + pz + sz / 2))
    return out


def parking_footprint():
    """The planner's footprint (Nav2 outline + basket hull), base_link frame."""
    from ridgeback_autonomy.mission.parking_geometry import load_nav2_footprint, parking_footprint as pf
    return np.asarray(pf(load_nav2_footprint(str(NAV2_PARAMS))), float)


def _axes(poly):
    e = np.roll(poly, -1, axis=0) - poly
    n = np.column_stack((-e[:, 1], e[:, 0]))
    return n / np.linalg.norm(n, axis=1)[:, None]


def _seg_dist(p, a, b):
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-18), 0.0, 1.0)
    return float(np.linalg.norm(p - (a + t * ab)))


def _points_to_edges(points, poly):
    """Minimum distance from each point to the closed polygon's edges (vectorized)."""
    a = poly
    ab = np.roll(poly, -1, axis=0) - a
    ap = points[:, None, :] - a[None, :, :]
    t = np.clip((ap * ab[None]).sum(-1) / np.maximum((ab * ab).sum(-1), 1e-18)[None], 0.0, 1.0)
    d = ap - t[..., None] * ab[None]
    return np.sqrt((d * d).sum(-1)).min(axis=1)


def convex_signed_distance(p, q):
    """Signed distance between convex polygons: >0 gap, <0 penetration depth (SAT)."""
    p, q = np.asarray(p, float), np.asarray(q, float)
    axes = np.vstack((_axes(p), _axes(q)))
    a, b = p @ axes.T, q @ axes.T                      # projections, one column per axis
    sep = np.maximum(b.min(0) - a.max(0), a.min(0) - b.max(0))
    worst = float(sep.max())
    if worst < 0:
        return worst                                   # overlapping on every axis: minimum penetration depth
    return float(min(_points_to_edges(p, q).min(), _points_to_edges(q, p).min()))


def polygon_disc_signed_distance(poly, centre, radius):
    """Signed distance from a convex polygon to a disc: <0 when the disc reaches inside."""
    poly, c = np.asarray(poly, float), np.asarray(centre, float)
    inside = all(np.cross(poly[(i + 1) % len(poly)] - poly[i], c - poly[i]) >= 0 for i in range(len(poly))) or \
        all(np.cross(poly[(i + 1) % len(poly)] - poly[i], c - poly[i]) <= 0 for i in range(len(poly)))
    edge = min(_seg_dist(c, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))
    return float((-edge if inside else edge) - radius)


def robot_clearance(pose, boxes, *, g1_xy=None, z_band=(0.0, 1.2), footprint=None):
    """Smallest signed clearance of the robot footprint at ``pose`` (world x, y, yaw) to the
    boxes overlapping ``z_band`` and to G1's lower-body disc; returns (distance, name)."""
    fp = parking_footprint() if footprint is None else footprint
    poly = transform(fp, *pose)
    reach = float(np.max(np.hypot(fp[:, 0], fp[:, 1])))
    best = (math.inf, None)
    for b in boxes:
        if b.z1 <= z_band[0] or b.z0 >= z_band[1]:
            continue
        # bounding circles: a box that cannot be nearer than the current best is skipped exactly
        if math.hypot(b.cx - pose[0], b.cy - pose[1]) - reach - math.hypot(b.sx, b.sy) / 2 > best[0]:
            continue
        d = convex_signed_distance(poly, b.polygon())
        if d < best[0]:
            best = (d, b.name)
    if g1_xy is not None:
        d = polygon_disc_signed_distance(poly, g1_xy, G1_LOWER_BODY_RADIUS_M)
        if d < best[0]:
            best = (d, 'G1 lower-body disc')
    return best


def basket_centre_world(pose, task_point=(-0.28, 0.0)):
    x, y, yaw = pose
    return (x + math.cos(yaw) * task_point[0] - math.sin(yaw) * task_point[1],
            y + math.sin(yaw) * task_point[0] + math.cos(yaw) * task_point[1])
