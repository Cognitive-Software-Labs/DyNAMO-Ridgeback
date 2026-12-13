#!/usr/bin/env python3
"""Documentation views of one evaluation room/scenario in Isaac Sim, centred on G1 (not the workstation).

    isaac_scene_views.py views   SCENARIO WORLD OUT.json           write the view-camera list
    isaac_scene_views.py capture SCENARIO WORLD VIEWS.json OUT_DIR  save every view (and the robot camera)

The views come from the Isaac runner's opt-in fixed world cameras (RIDGEBACK_ISAAC_VIEW_CAMERAS,
sensors.attach_view_cameras): real simulator renders, never composed or retouched. They are taken
in separate plan-only sessions (capture_isaac_scenes.sh), never during a pilot or benchmark
execution, so the extra cameras cannot affect any evaluated run. Every image is checked (not
blank, not flat) and listed in OUT_DIR/manifest.json with its camera, world and scenario.
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / 'src/ridgeback_autonomy'))
sys.path.insert(0, str(ROOT / 'tools/parking_scenarios'))
SCENARIO_FILE = ROOT / 'src/ridgeback_autonomy/config/parking_scenarios.yaml'
# Rooms (x0, x1, y0, y1) of the hospital stage, for the room overview.
ROOMS = {'parking_demo': (-6.0, 6.9, -7.9, -1.7), 'parking_demo_s2': (7.1, 15.9, -7.9, -1.7),
         'parking_room': (-5.0, 5.0, -5.0, 5.0)}
# The robot's start (the room trials set it per trial: ISAAC_VIEW_START="x,y,yaw_rad").
START = tuple(float(v) for v in os.environ.get('ISAAC_VIEW_START', '0,0,0').split(','))[:2]
START_YAW = float((os.environ.get('ISAAC_VIEW_START', '0,0,0').split(',') + ['0'])[2])


def views(scenario, world):
    from ridgeback_autonomy.mission import parking_scenarios as ps
    layout = ps.world_layout(ps.load(str(SCENARIO_FILE)), scenario, 'isaac', world)
    g = layout['g1']
    gx, gy, h = g['x'], g['y'], math.radians(g['yaw_deg'])
    fx, fy = math.cos(h), math.sin(h)
    lx, ly = -fy, fx

    def at(forward, left, z):
        return [round(gx + forward * fx + left * lx, 3), round(gy + forward * fy + left * ly, 3), z]

    x0, x1, y0, y1 = ROOMS[world]
    rx, ry = (x0 + x1) / 2, (y0 + y1) / 2
    span = max(x1 - x0, (y1 - y0) * 1.6) + (0.4 if world == 'parking_room' else 1.0)
    room_top = round(span / 2 / math.tan(math.radians(35.0)), 2)
    tx, ty = (START[0] + gx) / 2, (START[1] + gy) / 2
    task_span = max(abs(gx - START[0]) + 2.4, (abs(gy - START[1]) + 2.4) * 1.6)
    task_top = round(task_span / 2 / math.tan(math.radians(35.0)), 2)
    north = [0.0, 1.0, 0.0]
    return [
        {'name': 'room_overview', 'eye': [rx, ry, room_top], 'target': [rx, ry, 0.0], 'up': north,
         'hfov_deg': 70, 'width': 1600, 'height': 1000},
        {'name': 'start_and_room', 'eye': [round(tx, 3), round(ty, 3), task_top], 'target': [round(tx, 3), round(ty, 3), 0.0],
         'up': north, 'hfov_deg': 70, 'width': 1600, 'height': 1000},
        {'name': 'g1_topdown', 'eye': [gx, gy, 5.5], 'target': [gx, gy, 0.0], 'up': [fx, fy, 0.0],
         'hfov_deg': 62, 'width': 1600, 'height': 1000},
        {'name': 'g1_angled', 'eye': at(-2.4, 2.2, 3.0), 'target': at(-0.3, 0.0, 0.5),
         'hfov_deg': 70, 'width': 1600, 'height': 1000},
        {'name': 'g1_angled_right', 'eye': at(-2.4, -2.2, 3.0), 'target': at(-0.3, 0.0, 0.5),
         'hfov_deg': 70, 'width': 1600, 'height': 1000},
    ]


def robot_views():
    """Views of the robot at its start pose (basket and support documentation): side (from the robot's
    left), rear, top-down and rear three-quarter, all aimed at the basket."""
    x, y = START
    c, s = math.cos(START_YAW), math.sin(START_YAW)

    def at(forward, left, z):
        return [round(x + forward * c - left * s, 3), round(y + forward * s + left * c, 3), z]
    basket = at(-0.27, 0.0, 0.55)
    return [
        {'name': 'robot_side', 'eye': at(-0.27, 2.6, 0.65), 'target': basket, 'hfov_deg': 40, 'width': 1600, 'height': 1000},
        {'name': 'robot_rear', 'eye': at(-2.9, 0.0, 0.65), 'target': basket, 'hfov_deg': 40, 'width': 1600, 'height': 1000},
        {'name': 'robot_top', 'eye': at(-0.05, 0.0, 3.4), 'target': at(-0.05, 0.0, 0.0), 'up': [c, s, 0.0],
         'hfov_deg': 40, 'width': 1600, 'height': 1000},
        {'name': 'robot_three_quarter', 'eye': at(-2.0, 1.7, 1.75), 'target': at(-0.2, 0.0, 0.55), 'hfov_deg': 45,
         'width': 1600, 'height': 1000},
    ]


def capture(scenario, world, views_file, out_dir):
    import capture_scene_views as csv_
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    manifest_path = out / 'manifest.json'
    manifest = json.load(open(manifest_path)) if manifest_path.exists() else []
    jobs = [(v['name'], v) for v in json.load(open(views_file))] + [('robot_camera', None)]
    for name, view in jobs:
        topic = 'sensors/camera_0/color/image' if view is None else f'views/{name}/image'
        try:
            rgb = csv_.ros_image(topic)
        except Exception as exc:
            print(f'{name}: FAILED {exc}', flush=True)
            manifest.append({'view': name, 'ok': False, 'reason': str(exc), 'scenario': scenario, 'world': world})
            continue
        ok, reason = csv_.check(rgb)
        filename = f'isaac_{world}_{scenario}_{name}.png'
        csv_.save_png(str(out / filename), rgb)
        manifest.append({'view': name, 'file': filename, 'ok': ok, 'check': reason, 'scenario': scenario, 'world': world,
                         'source': ('Isaac runner fixed view camera (RIDGEBACK_ISAAC_VIEW_CAMERAS), plan-only session'
                                    if view else 'robot camera topic sensors/camera_0/color/image at the start pose'),
                         'time': time.time(), 'camera': None if view is None else
                         {k: view[k] for k in ('eye', 'target', 'hfov_deg')}})
        print(f'{name}: {"ok" if ok else "REJECTED"} ({reason}) -> {filename}', flush=True)
    json.dump(manifest, open(manifest_path, 'w'), indent=1)
    return 0 if all(m.get('ok') for m in manifest if m.get('scenario') == scenario and m.get('world') == world) else 1


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if len(argv) == 4 and argv[0] == 'views':
        extra = robot_views() if os.environ.get('ISAAC_VIEW_ROBOT') == '1' else []
        json.dump(views(argv[1], argv[2]) + extra, open(argv[3], 'w'), indent=1)
        return 0
    if len(argv) == 5 and argv[0] == 'capture':
        return capture(*argv[1:])
    print(__doc__, file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main())
