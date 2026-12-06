#!/usr/bin/env python3
"""Draw the predefined Ridgeback start poses once, with a recorded seed, and validate each
oriented robot footprint against the world and every evaluation scenario's objects.

Acceptance is purely geometric and fixed in advance: signed clearance of the full parking
footprint (Nav2 outline + basket hull) to every collision box reaching 0-1.2 m height is at
least --min-clearance (default 0.15 m), and to G1's lower-body disc at least 1.0 m. Mission
performance is never consulted. Every draw, accepted or rejected, is written out.

Usage: start_poses.py --seed 20261205 --count 10 --out start_poses.csv
       [--x -0.3 0.3] [--y -0.2 0.2] [--scenarios FILE] [--names a,b,...] [--world parking_demo] [--backend gz|isaac]
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys

import numpy as np

import common
from common import DRAFT_SCENARIOS
import scene_geometry as sg


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--count', type=int, default=10)
    ap.add_argument('--x', type=float, nargs=2, default=(-0.3, 0.3))
    ap.add_argument('--y', type=float, nargs=2, default=(-0.2, 0.2))
    ap.add_argument('--min-clearance', type=float, default=0.15)
    ap.add_argument('--scenarios', default=str(DRAFT_SCENARIOS))
    ap.add_argument('--names', default='open_space,standard,wall_left_short,right_blocked_clutter_b')
    ap.add_argument('--world', default='parking_demo')
    ap.add_argument('--backend', default='gz', choices=('gz', 'isaac'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--max-draws', type=int, default=1000)
    args = ap.parse_args(argv)
    from ridgeback_autonomy.mission import parking_scenarios as ps
    data = ps.load(args.scenarios)
    boxes = sg.world_boxes(args.world)
    g1 = None
    for name in args.names.split(','):
        layout = ps.world_layout(data, name, args.backend, args.world)
        boxes += sg.object_boxes(layout, float(layout['workstation']['floor_z']))
        g1 = (layout['g1']['x'], layout['g1']['y'])
    fp = sg.parking_footprint()
    rng = np.random.default_rng(args.seed)
    rows, accepted = [], 0
    for draw in range(args.max_draws):
        x, y = rng.uniform(*args.x), rng.uniform(*args.y)
        yaw = rng.uniform(-math.pi, math.pi)
        d, near = sg.robot_clearance((x, y, yaw), boxes, footprint=fp)
        dg = sg.polygon_disc_signed_distance(sg.transform(fp, x, y, yaw), g1, sg.G1_LOWER_BODY_RADIUS_M)
        ok = d >= args.min_clearance and dg >= 1.0
        rows.append({'draw': draw, 'accepted': int(ok), 'start_index': accepted if ok else '',
                     'x': round(x, 4), 'y': round(y, 4), 'yaw_rad': round(yaw, 4), 'yaw_deg': round(math.degrees(yaw), 2),
                     'min_clearance_m': round(d, 3), 'nearest': near, 'g1_disc_clearance_m': round(dg, 3)})
        accepted += ok
        if accepted == args.count:
            break
    if accepted < args.count:
        print(f'only {accepted} of {args.count} poses accepted in {args.max_draws} draws', file=sys.stderr)
        return 1
    with open(args.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)
    meta = {k: v for k, v in vars(args).items()}
    meta.update(draws=len(rows), accepted=accepted, footprint='parking footprint (Nav2 outline + basket hull)',
                rule=f'signed clearance >= {args.min_clearance} m to boxes reaching 0-1.2 m; >= 1.0 m to the G1 disc')
    json.dump(meta, open(args.out + '.json', 'w'), indent=1)
    for r in rows:
        if r['accepted']:
            print(f"start {r['start_index']}: x={r['x']:+.4f} y={r['y']:+.4f} yaw={r['yaw_deg']:+7.2f} deg  "
                  f"clearance {r['min_clearance_m']:.3f} m ({r['nearest']})")
    print(f'{accepted} accepted of {len(rows)} draws (seed {args.seed})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
