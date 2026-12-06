#!/usr/bin/env python3
"""Static geometry check of evaluation scenarios (no simulator, no robot software changed).

For each scenario of a scenario file, in the Gazebo hospital world (whose walls and
furniture the Isaac layer shares):

1. Overlaps: every scenario object against every world collision box and G1's
   lower-body disc (signed distances; negative = intersection).
2. Passages: the narrowest gap between scenario objects and world boxes (robot width
   0.80 m; a turning robot needs about 1.05 m).
3. IDEALIZED planner prediction: the deployed plan_parking() on a perfect occupancy grid
   (every cell whose centre lies in a box reaching 0.0-1.2 m height, G1's shins as two
   occupied discs), with G1's true pose and heading. It shows which direction classes
   have geometrically valid candidates. It is a design check, not a prediction of
   mission outcomes, and must never be used to accept or exclude runs.

Usage: validate_scenarios.py [--scenarios FILE] [--world parking_demo] [--backend gz|isaac] [--names a,b] [--json OUT]
"""
from __future__ import annotations

import argparse
import collections
import json
import math
import sys

import numpy as np

import common
from common import DRAFT_SCENARIOS
import scene_geometry as sg

PASSAGE_WARN_M = 1.05
SHIN_LATERAL_M, SHIN_RADIUS_M = 0.15, 0.06   # outer shin surface 0.21 m (parking_planner.G1_LEG_LATERAL_M)


def ideal_grid(boxes, g1, *, resolution=0.05, half=5.0, z_band=(0.0, 1.2)):
    from ridgeback_autonomy.mission.parking_planner import GridSnapshot
    n = int(round(2 * half / resolution))
    ox, oy = g1['x'] - half, g1['y'] - half
    cols, rows = np.meshgrid(np.arange(n), np.arange(n))
    cx, cy = ox + (cols + 0.5) * resolution, oy + (rows + 0.5) * resolution
    occ = np.zeros((n, n), bool)
    for b in boxes:
        if b.z1 <= z_band[0] or b.z0 >= z_band[1]:
            continue
        c, s = math.cos(b.yaw), math.sin(b.yaw)
        u = c * (cx - b.cx) + s * (cy - b.cy)
        v = -s * (cx - b.cx) + c * (cy - b.cy)
        occ |= (np.abs(u) <= b.sx / 2) & (np.abs(v) <= b.sy / 2)
    yaw = math.radians(g1['yaw_deg'])
    for side in (1, -1):
        lx = g1['x'] - math.sin(yaw) * SHIN_LATERAL_M * side
        ly = g1['y'] + math.cos(yaw) * SHIN_LATERAL_M * side
        occ |= np.hypot(cx - lx, cy - ly) <= SHIN_RADIUS_M
    data = np.where(occ, 100, 0).astype(np.int16)
    return GridSnapshot('world', 0, resolution, n, n, ox, oy, 0.0, data)


def predict(boxes, g1):
    from ridgeback_autonomy.mission import parking_planner as pp
    footprint = sg.parking_footprint()
    config = pp.PlannerConfig(footprint=tuple(map(tuple, footprint)), reach_allowance_m=0.06,
                              min_obstacle_clearance_m=0.08)
    target = pp.TargetReference(g1['x'], g1['y'], 'world', 0, pp.GENERIC_TARGET_REFERENCE, False,
                                'ideal', facing_yaw_rad=math.radians(g1['yaw_deg']))
    plan = pp.plan_parking(ideal_grid(boxes, g1), target, config, None, rays=False)
    valid = [c for c in plan.candidates if c.status in ('valid', 'selected')]
    classes = collections.Counter(pp.preference(c.task_x, c.task_y, target, None)[1] for c in valid)
    reasons = collections.Counter(c.reason for c in plan.candidates if c.status not in ('valid', 'selected'))
    return {'valid_total': len(valid), 'valid_by_class': dict(classes), 'rejections': dict(reasons),
            'reach_range_m': ([round(min(c.reach_m for c in valid), 4), round(max(c.reach_m for c in valid), 4)]
                              if valid else None)}


def segment_hits_box(a, b, box, steps=400):
    """Whether the segment a-b passes through the box's footprint (sampled every ~1 cm per 4 m)."""
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    for i in range(steps + 1):
        f = i / steps
        x, y = a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
        u, v = c * (x - box.cx) + s * (y - box.cy), -s * (x - box.cx) + c * (y - box.cy)
        if abs(u) <= box.sx / 2 and abs(v) <= box.sy / 2:
            return True
    return False


def occluded_from(start, g1, boxes, *, min_top_z=1.5, g1_half_width=0.25):
    """Whether walls (boxes reaching above min_top_z) block every sight line from the start to G1's
    centre and both shoulders: a design check that G1 must be searched for, not a visibility model."""
    yaw = math.radians(g1['yaw_deg'])
    pts = [(g1['x'] + k * -math.sin(yaw) * g1_half_width, g1['y'] + k * math.cos(yaw) * g1_half_width) for k in (-1, 0, 1)]
    tall = [b for b in boxes if b.z1 >= min_top_z]
    return all(any(segment_hits_box(start, p, b) for b in tall) for p in pts)


def check(data, name, world, backend='gz'):
    from ridgeback_autonomy.mission import parking_scenarios as ps
    layout = ps.world_layout(data, name, backend, world)
    g1 = layout['g1']
    floor = float(layout['workstation']['floor_z'])
    world_b = sg.world_boxes(world)
    objs = sg.object_boxes(layout, floor)
    overlaps, near = [], []
    for o in objs:
        for w in world_b:
            if o.z1 <= w.z0 or o.z0 >= w.z1:
                continue
            d = sg.convex_signed_distance(o.polygon(), w.polygon())
            if d < 0:
                overlaps.append({'object': o.name, 'world': w.name, 'signed_m': round(d, 3)})
            elif d < PASSAGE_WARN_M:
                near.append({'object': o.name, 'world': w.name, 'gap_m': round(d, 3)})
        dg = sg.polygon_disc_signed_distance(o.polygon(), (g1['x'], g1['y']), sg.G1_LOWER_BODY_RADIUS_M)
        if dg < 0:
            overlaps.append({'object': o.name, 'world': 'G1 lower-body disc', 'signed_m': round(dg, 3)})
    # merge object parts by object for readability
    near_min = {}
    for n in near:
        key = (n['object'].split('/')[0], n['world'])
        near_min[key] = min(near_min.get(key, math.inf), n['gap_m'])
    fixed_near_g1 = sorted((round(sg.polygon_disc_signed_distance(w.polygon(), (g1['x'], g1['y']), 0.0), 3), w.name)
                           for w in world_b if w.z0 < 1.2)[:3]
    return {'scenario': name, 'world': world, 'backend': backend, 'g1': g1,
            'objects': [{'name': o.name, 'centre': [round(o.cx, 3), round(o.cy, 3)], 'yaw_deg': round(math.degrees(o.yaw)),
                         'size': [o.sx, o.sy], 'z': [round(o.z0, 3), round(o.z1, 3)]} for o in objs],
            'overlaps': overlaps,
            'narrow_gaps_below_1_05_m': [{'object': k[0], 'world': k[1], 'gap_m': v} for k, v in sorted(near_min.items())],
            'nearest_fixed_world_geometry_to_g1_axis_m': fixed_near_g1,
            'g1_hidden_from_robot_start_by_walls': occluded_from(
                (data['robot_start']['x'], data['robot_start']['y']), g1, world_b),
            'idealized_planner': predict(world_b + objs, g1)}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--scenarios', default=str(DRAFT_SCENARIOS))
    ap.add_argument('--world', default='parking_demo')
    ap.add_argument('--backend', default='gz', choices=('gz', 'isaac'))
    ap.add_argument('--allow-overlap', default='wall_left', help='comma-separated scenarios kept only as documented rejections')
    ap.add_argument('--names', default='open_space,standard,wall_left,wall_rear,right_blocked,right_blocked_clutter')
    ap.add_argument('--json')
    args = ap.parse_args()
    from ridgeback_autonomy.mission import parking_scenarios as ps
    data = ps.load(args.scenarios)
    results = [check(data, n, args.world, args.backend) for n in args.names.split(',')]
    for r in results:
        p = r['idealized_planner']
        print(f"{r['scenario']:22s} overlaps {len(r['overlaps'])}  narrow gaps {len(r['narrow_gaps_below_1_05_m'])}  "
              f"ideal valid {p['valid_total']:3d} {p['valid_by_class']}  hidden {r['g1_hidden_from_robot_start_by_walls']}")
        for o in r['overlaps']:
            print(f"    OVERLAP {o['object']} x {o['world']}: {o['signed_m']} m")
        for g in r['narrow_gaps_below_1_05_m']:
            print(f"    gap {g['object']} - {g['world']}: {g['gap_m']} m")
    if args.json:
        json.dump(results, open(args.json, 'w'), indent=1, default=float)
    return 1 if any(r['overlaps'] for r in results if r['scenario'] not in args.allow_overlap.split(',')) else 0


if __name__ == '__main__':
    sys.exit(main())
