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


CONTACT_REQUIRED = ('basket_support', 'basket_floor', 'basket_front_wall', 'basket_rear_wall', 'basket_left_wall',
                    'basket_right_wall', 'chassis')


def load_contacts(run_dir, window_s=None):
    """(rows, reason). ``rows`` = robot contacts with G1 or scene objects from <run_dir>/isaac_contacts.csv,
    or None ("not evaluable") with the reason, whenever the recording's health is not established:
    no recording, health file missing or not 'complete', not subscribed, a required collider (basket
    walls and floor, chassis) not monitored, callback errors, CSV missing/modified/truncated (SHA-256 and
    row count), malformed rows, or a recorded interval that does not cover ``window_s`` (sim s). An
    empty CSV counts as "no contact" only when all of this holds."""
    import hashlib, json
    path = Path(run_dir) / 'isaac_contacts.csv'
    health_path = Path(str(path) + '.health.json')
    if not health_path.exists():
        return None, 'no contact recording (health file missing)'
    try:
        h = json.loads(health_path.read_text())
    except (OSError, ValueError) as exc:
        return None, f'contact health unreadable: {exc}'
    note = None
    if h.get('status') == 'recording' and h.get('heartbeat_sim_s') is not None and window_s is not None:
        # Strict (final method): without a clean detach the recording counts only if its start precedes the
        # evaluated interval and its last heartbeat (CSV flushed, rows hashed) is at or after the interval's
        # end, i.e. the mission's terminal state. A heartbeat before that end leaves the tail uncovered.
        t0, t1 = window_s
        if h.get('start_sim_s') is None or h['start_sim_s'] > t0 + 1e-6:
            return None, f"contact recording started at {h.get('start_sim_s')} s, after the evaluated interval start {t0:.2f} s"
        if h['heartbeat_sim_s'] < t1 - 1e-6:
            return None, (f"contact recording ended without detach; last heartbeat {h['heartbeat_sim_s']:.2f} s precedes "
                          f'the end of the evaluated interval {t1:.2f} s: coverage not established')
        if not path.exists():
            return None, 'contact CSV missing'
        rows_all = read_csv(path)
        if len(rows_all) < h.get('heartbeat_rows', 0):
            return None, 'contact CSV shorter than at the last heartbeat'
        note = (f"accepted without clean detach: heartbeat at {h['heartbeat_sim_s']:.2f} s covers the evaluated interval "
                f'{t0:.2f}-{t1:.2f} s')
        h = dict(h, status='complete', rows=len(rows_all), csv_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                 end_sim_s=h['heartbeat_sim_s'])
    elif h.get('status') == 'recording':
        return None, 'contact recording without clean detach and no evaluated interval to check its coverage'
    if h.get('status') != 'complete':
        return None, f"contact recording {h.get('status')}: {h.get('last_error')}"
    if not h.get('subscribed') or not h.get('monitored_bodies'):
        return None, 'contact subscription or monitored bodies missing'
    missing = [c for c in CONTACT_REQUIRED if not (h.get('coverage') or {}).get(c)]
    if missing:
        return None, f'contact coverage incomplete: {missing}'
    if h.get('callback_errors'):
        return None, f"{h['callback_errors']} contact callback errors: {h.get('last_error')}"
    if not path.exists():
        return None, 'contact CSV missing'
    if hashlib.sha256(path.read_bytes()).hexdigest() != h.get('csv_sha256'):
        return None, 'contact CSV modified or truncated (SHA-256 mismatch)'
    try:
        rows = read_csv(path)
        for r in rows:
            float(r['sim_time_s']); r['category']; r['other_path']
    except (KeyError, ValueError, TypeError) as exc:
        return None, f'contact CSV malformed: {exc}'
    if len(rows) != h.get('rows'):
        return None, f"contact CSV has {len(rows)} rows, health {h.get('rows')}"
    if window_s is not None:
        t0, t1 = window_s
        if h.get('start_sim_s') is None or h.get('end_sim_s') is None or h['start_sim_s'] > t0 + 1e-6 \
                or h['end_sim_s'] < t1 - 1e-6:
            return None, (f"contact recording {h.get('start_sim_s')}-{h.get('end_sim_s')} s does not cover "
                          f'the evaluated interval {t0:.1f}-{t1:.1f} s')
    return [r for r in rows if r.get('category') in ('robot_g1', 'robot_object')], note
