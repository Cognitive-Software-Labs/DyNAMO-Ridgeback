#!/usr/bin/env python3
"""Randomized single-room parking trials (post-meeting experiment design, 2026-12-10).

World: Isaac `parking_room` (usd/worlds/parking_room.usda): one enclosed room, interior
x, y in [-5, 5] m, floor top z = 0.05. The workstation of `parking_room` is the room centre
with yaw 0, so every generated scene's `g1_*` and object `forward/left/yaw_deg` values are
plain world coordinates.

Per trial, drawn from one reproducible generator (numpy PCG64, seed = set seed):
  * G1: position uniform in the central square |x|, |y| <= G1_HALF_M, yaw uniform.
  * Scenario category (S1-S4) and mirror (R/L) from the balanced matrix; the category's
    objects are placed in G1's own frame (forward = G1's heading, left = G1's left), so the
    intended blocked side follows G1's orientation, not the world axes.
  * Robot: one of 8 boundary regions (4 edges, 4 corners) from the balanced matrix; position
    uniform in that region of the boundary band (robot centre 0.8-1.6 m from the nearest
    wall(s)); yaw uniform.
  * Odometry-noise seed.
Every draw that violates a validity rule is rejected, recorded with its reason, and redrawn
from the same stream (never chosen by mission outcome). Nothing here is passed to the mission:
the scenes become `room_<set>_<nnn>` entries in parking_scenarios.yaml (spawned by the
simulator startup, read by the evaluator) and the start pose goes to the launch's x/y/yaw.

Usage:
  room_trials.py SET N SEED OUT_DIR [--scenario-yaml path]     # writes OUT_DIR/trials_SET.{csv,json}
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scene_geometry import convex_signed_distance, rect  # noqa: E402

ROOM_HALF_M = 5.0                 # interior half-size (walls 0.20 thick outside it)
G1_HALF_M = 1.0                   # G1 spawn square: 2.0 x 2.0 m about the room centre
BAND_M = (0.8, 1.6)               # robot-centre distance to the nearest wall(s) in the boundary band
REGIONS = ('north', 'south', 'east', 'west', 'north_east', 'north_west', 'south_east', 'south_west')
ROBOT_CLEARANCE_M = 0.30          # spawn: robot outline to G1, objects and walls
OBJECT_WALL_CLEARANCE_M = 0.30    # scenario objects to the walls
OBJECT_G1_CLEARANCE_M = 0.05      # scenario objects to G1's box
MIN_START_DISTANCE_M = 2.0        # robot centre to G1 at spawn

# Plan rectangles (length along the asset's local x, width along local y), from the Isaac USD
# bounds (post_meeting/m2_room/asset_bounds.txt); G1's box in its own frame (pelvis origin).
ASSET_SIZE = {'table': (1.2, 0.7), 'privacy_curtain': (0.06, 1.7), 'cabinet': (0.5, 0.9),
              'cabinet_tall': (0.6, 0.6), 'iv_pole': (0.45, 0.45), 'table_low': (0.6, 0.6)}
G1_BOX = (-0.079, 0.389, -0.192, 0.192)

# Scenario categories in G1's frame for mirror 'R' (forward, left, yaw_deg relative to G1);
# mirror 'L' negates left and yaw. Purposes (expected, never read by the mission):
# Version 2 (2026-12-10): S4's rear clutter is a cabinet instead of an IV pole. The pole's 0.45 m base is
# 0.05 m high, below the 2D LiDAR plane (0.226 m): room_dev_004 a01 drove the chassis into it unseen
# (development evidence kept; the dev set keeps version 1). Benchmark clutter must lie in the sensed geometry.
SCENARIO_VERSION = 2
SCENARIOS = {
    'S1': ('G1 standing without nearby obstacles', 'both lateral sides free', []),
    'S2': ('table along G1\'s right side (left when mirrored)', 'one lateral side blocked by a table',
           [('table', 'table', 0.15, -0.80, 0.0)]),
    'S3': ('wall panel along G1\'s left side (right when mirrored)', 'one lateral side blocked by a wall',
           [('wall', 'privacy_curtain', 0.0, 0.65, 90.0)]),
    'S4': ('table on G1\'s right plus clutter on its left (mirrored: swapped)',
           'one lateral side blocked; the other narrowed by clutter in front and behind',
           [('table', 'table', 0.15, -0.80, 0.0), ('cabinet', 'cabinet_tall', 0.95, 1.00, 0.0),
            ('cabinet_low', 'cabinet', -0.95, 1.05, 90.0)]),
    # Development-only demonstration (V3 non-lateral fallback); not in the benchmark matrix.
    'S5': ('table on G1\'s right and wall panel on its left', 'both lateral sides blocked',
           [('table', 'table', 0.15, -0.80, 0.0), ('wall', 'privacy_curtain', 0.0, 0.65, 90.0)]),
    # Development-only (V3 non-lateral fallback, added after room_dev_000 a01 showed S5 encloses G1 in a U with
    # no room in front or behind): both sides blocked, objects shifted back so G1's front stays open.
    'S6': ('table on G1\'s right and wall panel on its left, both behind G1\'s front', 'both lateral sides blocked, front open',
           [('table', 'table', -0.40, -0.80, 0.0), ('wall', 'privacy_curtain', -0.55, 0.65, 90.0)]),
}


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def robot_outline():
    from scene_geometry import parking_footprint
    return parking_footprint()


def place(px, py, pyaw, forward, left, yaw_rel_deg):
    c, s = math.cos(pyaw), math.sin(pyaw)
    return px + c * forward - s * left, py + s * forward + c * left, wrap_deg(math.degrees(pyaw) + yaw_rel_deg)


def g1_polygon(x, y, yaw):
    x0, x1, y0, y1 = G1_BOX
    return rect(x + math.cos(yaw) * (x0 + x1) / 2 - math.sin(yaw) * (y0 + y1) / 2,
                y + math.sin(yaw) * (x0 + x1) / 2 + math.cos(yaw) * (y0 + y1) / 2, yaw, x1 - x0, y1 - y0)


def object_polygon(o):
    sx, sy = ASSET_SIZE[o['asset']]
    return rect(o['x'], o['y'], math.radians(o['yaw_deg']), sx, sy)


def wall_polygons():
    h = ROOM_HALF_M
    return [rect(0, h + 0.1, 0, 2 * h + 0.4, 0.2), rect(0, -h - 0.1, 0, 2 * h + 0.4, 0.2),
            rect(h + 0.1, 0, 0, 0.2, 2 * h), rect(-h - 0.1, 0, 0, 0.2, 2 * h)]


def robot_polygon(outline, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack((x + c * outline[:, 0] - s * outline[:, 1], y + s * outline[:, 0] + c * outline[:, 1]))


def sample_region(rng, region):
    lo, hi = ROOM_HALF_M - BAND_M[1], ROOM_HALF_M - BAND_M[0]
    band = lambda: rng.uniform(lo, hi)                       # noqa: E731
    along = lambda: rng.uniform(-lo, lo)                     # noqa: E731
    if region in ('north', 'south'):
        return along(), band() * (1 if region == 'north' else -1)
    if region in ('east', 'west'):
        return band() * (1 if region == 'east' else -1), along()
    sx = 1 if 'east' in region else -1
    sy = 1 if 'north' in region else -1
    return sx * band(), sy * band()


def draw_trial(rng, outline, category, mirror, region, rejections, trial):
    while True:   # G1 and scenario objects
        gx, gy = rng.uniform(-G1_HALF_M, G1_HALF_M, 2)
        gyaw = rng.uniform(-math.pi, math.pi)
        objects = []
        for name, asset, fwd, left, yaw in SCENARIOS[category][2]:
            if mirror == 'L':
                left, yaw = -left, -yaw
            x, y, ydeg = place(gx, gy, gyaw, fwd, left, yaw)
            objects.append({'name': name, 'asset': asset, 'x': round(x, 4), 'y': round(y, 4), 'yaw_deg': round(ydeg, 3),
                            'size_m': list(ASSET_SIZE[asset]), 'g1_frame': [fwd, left, yaw]})
        why = None
        g1p = g1_polygon(gx, gy, gyaw)
        for o in objects:
            op = object_polygon(o)
            if convex_signed_distance(op, g1p) < OBJECT_G1_CLEARANCE_M:
                why = f'object {o["name"]} within {OBJECT_G1_CLEARANCE_M} m of G1'
            elif min(convex_signed_distance(op, w) for w in wall_polygons()) < OBJECT_WALL_CLEARANCE_M:
                why = f'object {o["name"]} within {OBJECT_WALL_CLEARANCE_M} m of a wall'
            if why:
                break
        if why is None:
            break
        rejections.append({'trial': trial, 'stage': 'g1_scene', 'reason': why})
    while True:   # robot start
        rx, ry = sample_region(rng, region)
        ryaw = rng.uniform(-math.pi, math.pi)
        rp = robot_polygon(outline, rx, ry, ryaw)
        dists = {'g1': convex_signed_distance(rp, g1p),
                 'walls': min(convex_signed_distance(rp, w) for w in wall_polygons())}
        for o in objects:
            dists[o['name']] = convex_signed_distance(rp, object_polygon(o))
        why = None
        worst = min(dists, key=dists.get)
        if dists[worst] < ROBOT_CLEARANCE_M:
            why = f'robot outline {dists[worst]:.3f} m from {worst} (< {ROBOT_CLEARANCE_M})'
        elif math.hypot(rx - gx, ry - gy) < MIN_START_DISTANCE_M:
            why = f'start within {MIN_START_DISTANCE_M} m of G1'
        if why is None:
            break
        rejections.append({'trial': trial, 'stage': 'robot_start', 'reason': why})
    return {'g1': {'x': round(gx, 4), 'y': round(gy, 4), 'yaw_deg': round(math.degrees(gyaw), 3)},
            'objects': objects,
            'robot_start': {'x': round(rx, 4), 'y': round(ry, 4), 'yaw_rad': round(ryaw, 5),
                            'yaw_deg': round(math.degrees(ryaw), 3), 'region': region,
                            'min_clearance_m': round(min(dists.values()), 4),
                            'distance_to_g1_m': round(math.hypot(rx - gx, ry - gy), 3)}}


def matrix(n, rng, categories=('S1', 'S2', 'S3', 'S4')):
    """Balanced (category, mirror, region) rows in a seeded random order: categories equal, mirrors equal
    within each category, regions as equal as n allows; never conditioned on any outcome."""
    if n == len(categories) * len(REGIONS) * 2:
        # Fully crossed (proposed final design): every category x boundary region x mirror once
        # (S1 has no mirror: its two rows per region differ only in the random draws).
        rows = [[c, m, reg] for c in categories for reg in REGIONS for m in ('R', 'L')]
        order = rng.permutation(len(rows))
        return [rows[i] for i in order]
    rows = []
    per = n // len(categories)
    for c in categories:
        for k in range(per):
            rows.append([c, 'R' if k % 2 == 0 else 'L'])
    regions = [REGIONS[k % len(REGIONS)] for k in range(len(rows))]
    rng.shuffle(regions)
    for r, reg in zip(rows, regions):
        r.append(reg)
    order = rng.permutation(len(rows))
    return [rows[i] for i in order]


def generate(set_name, n, seed, categories=('S1', 'S2', 'S3', 'S4')):
    rng = np.random.default_rng(seed)
    outline = robot_outline()
    rows = matrix(n, rng, categories)
    rejections, trials = [], []
    for k, (cat, mirror, region) in enumerate(rows):
        t = draw_trial(rng, outline, cat, mirror, region, rejections, k)
        t.update({'trial_id': f'room_{set_name}_{k:03d}', 'index': k, 'set': set_name, 'category': cat,
                  'mirror': mirror if cat != 'S1' else '-', 'description': SCENARIOS[cat][0],
                  'purpose': SCENARIOS[cat][1], 'noise_seed': int(rng.integers(1, 2**31 - 1))})
        trials.append(t)
    return {'schema': 'ridgeback_room_trials/1', 'set': set_name, 'seed': seed, 'n': len(trials),
            'scenario_version': SCENARIO_VERSION,
            'room': {'interior_half_m': ROOM_HALF_M, 'g1_square_half_m': G1_HALF_M, 'band_m': list(BAND_M),
                     'regions': list(REGIONS), 'robot_clearance_m': ROBOT_CLEARANCE_M,
                     'object_wall_clearance_m': OBJECT_WALL_CLEARANCE_M,
                     'object_g1_clearance_m': OBJECT_G1_CLEARANCE_M, 'min_start_distance_m': MIN_START_DISTANCE_M},
            'scenarios': {k: {'description': v[0], 'purpose': v[1],
                              'objects_g1_frame_R': [list(o) for o in v[2]]} for k, v in SCENARIOS.items()},
            'trials': trials, 'rejections': rejections}


def scenario_entries(doc):
    out = {}
    for t in doc['trials']:
        out[t['trial_id']] = {
            'description': f"{t['category']}{t['mirror'] if t['mirror'] != '-' else ''}: {t['description']}",
            'purpose': f"single-room {doc['set']} trial (room_trials.py seed {doc['seed']})",
            'expected': t['purpose'], 'worlds': ['parking_room'],
            'g1_forward': float(t['g1']['x']), 'g1_left': float(t['g1']['y']), 'g1_turn_deg': float(t['g1']['yaw_deg']),
            'objects': [{'name': o['name'], 'asset': o['asset'], 'forward': float(o['x']), 'left': float(o['y']),
                         'yaw_deg': float(o['yaw_deg'])} for o in t['objects']]}
    return out


BEGIN = '# >>> generated single-room trials (tools/final_evaluation/room/room_trials.py) - do not edit by hand'
END = '# <<< generated single-room trials'


def write_scenarios(yaml_path, docs):
    """Replace the generated block (scenarios of every given set) at the end of parking_scenarios.yaml."""
    import yaml
    text = Path(yaml_path).read_text()
    if BEGIN in text:
        text = text[:text.index(BEGIN)].rstrip('\n') + '\n'
    entries = {}
    for d in docs:
        entries.update(scenario_entries(d))
    block = yaml.safe_dump({'scenarios': entries}, sort_keys=False, default_flow_style=None, width=140)
    body = '\n'.join(block.splitlines()[1:])     # already indented under scenarios: (the file's last key)
    Path(yaml_path).write_text(text + BEGIN + '\n' + body + '\n' + END + '\n')
    loaded = yaml.safe_load(Path(yaml_path).read_text())
    missing = [k for k in entries if k not in loaded['scenarios']]
    if missing:
        raise RuntimeError(f'generated scenarios not under scenarios: {missing[:3]}')


def write_outputs(doc, out_dir):
    out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    (out / f"trials_{doc['set']}.json").write_text(json.dumps(doc, indent=1))
    with open(out / f"trials_{doc['set']}.csv", 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['trial_id', 'category', 'mirror', 'g1_x', 'g1_y', 'g1_yaw_deg', 'robot_region', 'robot_x', 'robot_y',
                    'robot_yaw_rad', 'robot_yaw_deg', 'start_distance_to_g1_m', 'start_min_clearance_m', 'noise_seed',
                    'objects'])
        for t in doc['trials']:
            r = t['robot_start']
            w.writerow([t['trial_id'], t['category'], t['mirror'], t['g1']['x'], t['g1']['y'], t['g1']['yaw_deg'],
                        r['region'], r['x'], r['y'], r['yaw_rad'], r['yaw_deg'], r['distance_to_g1_m'],
                        r['min_clearance_m'], t['noise_seed'],
                        ';'.join(f"{o['name']}:{o['asset']}@{o['x']},{o['y']},{o['yaw_deg']}" for o in t['objects'])])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--set', action='append', nargs=3, metavar=('NAME', 'N', 'SEED'), default=[],
                    help='trial set (repeatable); categories S1-S4, or S1-S5 for a set named dev*')
    ap.add_argument('--out', required=True)
    ap.add_argument('--scenario-yaml')
    ap.add_argument('--keep', action='append', default=[], help='existing trials_SET.json kept unchanged in the yaml block')
    a = ap.parse_args()
    docs = [json.load(open(k)) for k in a.keep]
    for name, n, seed in a.set:
        cats = (('S6',) if name == 'devfallback' else ('S1', 'S2', 'S3', 'S4', 'S5') if name.startswith('dev')
                else ('S1', 'S2', 'S3', 'S4'))
        doc = generate(name, int(n), int(seed), cats)
        write_outputs(doc, a.out)
        docs.append(doc)
        print(f"{name}: {doc['n']} trials, {len(doc['rejections'])} rejected draws")
    if a.scenario_yaml:
        write_scenarios(a.scenario_yaml, docs)


if __name__ == '__main__':
    main()
