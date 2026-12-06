"""Readers for one execution folder and its extracted bag data (pure Python, read only)."""
from __future__ import annotations

import csv
import json
import math
import statistics
from pathlib import Path

import frames as fr
from frames import Series

GZ_ROBOT_MODEL = 'r100_0001/robot'
GZ_G1_MODEL = 'bench_parking_demo_g1'
# Rigid offset model frame -> base_link (x, y, yaw) and its provenance, per simulator.
MODEL_ORIGIN = {
    'gz': ((0.0, 0.0, 0.0), 'identity: URDF root link is base_link (clearpath r100.urdf.xacro:31); '
                            'assumed, not verified by the alignment'),
    'isaac': ((0.0, 0.0, 0.0), 'identity: ground_truth/pose is the base_link rig pose (robot_rig.ground_truth); '
                               'not verified by the alignment'),
}


def read_csv(path):
    path = Path(path)
    return list(csv.DictReader(open(path))) if path.exists() else []


def read_jsonl(path):
    out = []
    path = Path(path)
    if path.exists():
        for line in open(path):
            try:
                out.append(json.loads(line))
            except ValueError:
                out.append({'unparsed': True})
    return out


def load_json(path):
    try:
        return json.load(open(path))
    except (OSError, ValueError):
        return None


def _f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def truth(run_dir, extracted, simulator):
    """(robot Series in simulation time, G1 tuple or None, source, timebase, notes)."""
    run_dir = Path(run_dir)
    notes = []
    offset, origin = MODEL_ORIGIN.get(simulator, ((0.0, 0.0, 0.0), 'identity (unknown simulator)'))
    gz = run_dir / 'gz_truth.csv'
    if gz.exists():
        rows = read_csv(gz)
        robot = [r for r in rows if r.get('name') == GZ_ROBOT_MODEL]
        src = 'dynamic_pose' if any(r['source'] == 'dynamic_pose' for r in robot) else 'pose'
        # recording order is kept so that timestamp resets are detected
        series = Series([(int(_f(r['sim_ns'])) if math.isfinite(_f(r['sim_ns'])) else math.nan,
                          _f(r['x']), _f(r['y']), _f(r['yaw'])) for r in robot if r['source'] == src])
        g = [r for r in rows if r.get('name') == GZ_G1_MODEL]
        g1 = None
        if g:
            g1 = (statistics.median(_f(r['x']) for r in g), statistics.median(_f(r['y']) for r in g),
                  fr.circular_median([_f(r['yaw']) for r in g]), 'measured: gazebo model pose')
        return fr.base_from_model(series, offset), g1, f'gz_truth.csv/{src}', 'sim', notes, origin
    if extracted and (Path(extracted) / 'isaac_truth.csv').exists():
        rows = read_csv(Path(extracted) / 'isaac_truth.csv')
        series = Series([(int(r['stamp_ns']), _f(r['x']), _f(r['y']), _f(r['yaw'])) for r in rows])
        g1 = isaac_g1(run_dir)
        if g1 is None:
            notes.append('no Isaac G1 stage pose (isaac_entities.csv); the configured scenario pose is used (not measured)')
        return fr.base_from_model(series, offset), g1, 'isaac /ground_truth/pose', 'sim', notes, origin
    legacy = run_dir / 'truth_track.csv'
    if legacy.exists():
        rows = [r for r in csv.reader(open(legacy)) if len(r) >= 7 and r[1]]
        series = Series([(int(_f(r[0]) * 1e9), _f(r[1]), _f(r[2]), _f(r[3])) for r in rows])
        g1 = (_f(rows[0][4]), _f(rows[0][5]), _f(rows[0][6]), 'measured: gazebo model pose (legacy CLI poll)') if rows else None
        notes.append('legacy truth: host-clock stamps, about 0.4 Hz; no alignment possible')
        return series, g1, 'legacy truth_track.csv (host clock)', 'wall', notes, origin
    return Series([]), None, None, None, notes, origin


def isaac_g1(run_dir, name=GZ_G1_MODEL):
    """Median G1 stage pose from isaac_entities.csv (isaac_truth_logger.py), or None.

    The value is the world transform of the spawned, fixed-base G1 prim read from the simulator
    (simulation_interfaces GetEntitiesStates); it is independent of the configured scenario pose
    and of the robot's perception, and it does not show arm or link motion."""
    rows = [r for r in read_csv(Path(run_dir) / 'isaac_entities.csv') if r.get('name') == name]
    vals = [(_f(r['x']), _f(r['y']), _f(r['yaw'])) for r in rows]
    vals = [v for v in vals if all(math.isfinite(c) for c in v)]
    if not vals:
        return None
    return (statistics.median(v[0] for v in vals), statistics.median(v[1] for v in vals),
            fr.circular_median([v[2] for v in vals]),
            f'measured: isaac stage pose (fixed-base articulation, GetEntitiesStates, {len(vals)} samples)')


def g1_spread(run_dir, simulator):
    """Max deviation of the G1 samples from their median (m, rad): a moving G1 would show here."""
    path = Path(run_dir) / ('isaac_entities.csv' if simulator == 'isaac' else 'gz_truth.csv')
    rows = [r for r in read_csv(path) if r.get('name') == GZ_G1_MODEL]
    vals = [(_f(r['x']), _f(r['y']), _f(r['yaw'])) for r in rows]
    vals = [v for v in vals if all(math.isfinite(c) for c in v)]
    if not vals:
        return None
    mx, my = statistics.median(v[0] for v in vals), statistics.median(v[1] for v in vals)
    myaw = fr.circular_median([v[2] for v in vals])
    return {'samples': len(vals), 'max_xy_m': max(math.hypot(v[0] - mx, v[1] - my) for v in vals),
            'max_yaw_rad': max(abs(fr.wrap(v[2] - myaw)) for v in vals)}


def commanded_spawn(manifest):
    """The commanded start pose (x, y, yaw) from the manifest's protocol entry, or None."""
    entry = (manifest or {}).get('protocol_entry') or {}
    sp = entry.get('start_pose')
    try:
        return tuple(float(v) for v in sp) if sp is not None and len(sp) == 3 else None
    except (TypeError, ValueError):
        return None


def tf_rows(extracted):
    return [(int(r['stamp_ns']), r['parent'], r['child'], _f(r['x']), _f(r['y']), _f(r['yaw']))
            for r in read_csv(Path(extracted) / 'tf.csv')] if extracted else []


def odom(extracted):
    """Series of (vx, vy, wz) and the pose series, in header (simulation) time."""
    rows = read_csv(Path(extracted) / 'odom_filtered.csv') if extracted else []
    vel = Series([(int(r['stamp_ns']), _f(r['vx']), _f(r['vy']), _f(r['wz'])) for r in rows])
    return vel


def commands(extracted):
    out = {}
    for n in ('nav', 'smoothed', 'final'):
        rows = read_csv(Path(extracted) / f'cmd_{n}.csv') if extracted else []
        out[n] = [(int(r['stamp_ns'] or 0), math.hypot(_f(r['vx']), _f(r['vy'])), _f(r['wz'])) for r in rows]
    return out


def diagnostics(extracted):
    return read_jsonl(Path(extracted) / 'diagnostics.jsonl') if extracted else []


def planning_grids(extracted):
    """{md5_int8: info} of the planning-grid snapshots extracted from the bag."""
    out = {}
    root = Path(extracted) / 'planning_grids' if extracted else None
    if root and root.exists():
        for p in root.glob('*.npz'):
            out[p.stem] = p
    return out
