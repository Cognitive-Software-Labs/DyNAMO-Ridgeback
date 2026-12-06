"""Planar frames, interpolation and the map-to-world alignment used by the evaluator (pure).

Conventions: a planar pose is (x, y, yaw); compose(a, b) is a∘b; T_world_map maps map-frame
poses into the world frame: world = compose(T_world_map, map). Angles are wrapped to [-pi, pi).

Primary alignment (fixed for a run): synchronized simulator ground truth of base_link in the
world and the mission's own map-frame base_link pose (TF map->odom ∘ odom->base_link, the
map->odom sample being fresh) BEFORE mission motion: T = truth ∘ inverse(map pose), median over
the pre-motion pairs, accepted only with small translational AND rotational spread. Later
stationary (non-rotating) intervals give separate drift diagnostics and never replace it.

Model origin: ground truth is the pose of the simulator's model frame. The evaluator applies an
explicit rigid offset model->base_link (default identity) and records where that offset comes
from. A small alignment spread does NOT show that the offset is right: a constant offset is
absorbed into T_world_map and only shows up as a rotation-dependent error once the robot turns.
"""
from __future__ import annotations

import bisect
import math
from dataclasses import dataclass, field

import numpy as np


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def relative(a, b):
    """b expressed relative to a: inverse(a)∘b."""
    return compose(inverse(a), b)


def circular_median(angles):
    """Angle minimising the summed absolute wrapped distance among the samples (robust)."""
    angles = list(angles)
    return min(angles, key=lambda a: sum(abs(wrap(b - a)) for b in angles))


class Series:
    """Time-stamped planar poses (or vectors) in recording order.

    Rows with nonfinite values are dropped and counted (``dropped_nonfinite``); a stamp lower
    than its predecessor in recording order is a timestamp reset (``resets``), e.g. a restarted
    simulation clock. Data are then sorted by stamp; consumers must refuse series with resets.
    """

    def __init__(self, rows):
        rows = list(rows)
        finite = [r for r in rows if all(math.isfinite(float(v)) for v in r)]
        self.dropped_nonfinite = len(rows) - len(finite)
        self.resets = sum(1 for a, b in zip(finite, finite[1:]) if int(b[0]) < int(a[0]))
        finite = sorted(finite, key=lambda r: int(r[0]))
        self.t = [int(r[0]) for r in finite]
        self.p = [tuple(map(float, r[1:4])) for r in finite]

    def __len__(self):
        return len(self.t)

    def at(self, t, max_gap_ns=100_000_000):
        """Pose at t (interpolated), or None outside the data or inside a gap > max_gap_ns."""
        if not self.t or t < self.t[0] or t > self.t[-1]:
            return None
        i = bisect.bisect_left(self.t, t)
        if i < len(self.t) and self.t[i] == t:
            return self.p[i]
        t0, t1 = self.t[i - 1], self.t[i]
        if t1 - t0 > max_gap_ns:
            return None
        a, b, f = self.p[i - 1], self.p[i], (t - t0) / (t1 - t0)
        return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), wrap(a[2] + f * wrap(b[2] - a[2])))

    def latest(self, t):
        """(stamp, pose) of the newest sample at or before t, or None."""
        i = bisect.bisect_right(self.t, t) - 1
        return None if i < 0 else (self.t[i], self.p[i])

    def window(self, t0, t1):
        i, j = bisect.bisect_left(self.t, t0), bisect.bisect_right(self.t, t1)
        return list(zip(self.t[i:j], self.p[i:j]))

    def coverage(self, t0, t1):
        """Largest gap [s] inside [t0, t1], counting the edges; inf without samples."""
        pts = [t0] + [t for t in self.t if t0 <= t <= t1] + [t1]
        if len(pts) == 2:
            return math.inf
        return max(b - a for a, b in zip(pts, pts[1:])) * 1e-9


def map_pose_series(tf_rows, *, map_frame='map', odom_frame='odom', base_frame='base_link',
                    max_map_odom_age_ns=500_000_000):
    """base_link in the map frame at every odom->base_link stamp, composed with the newest
    map->odom at or before it if that sample is at most ``max_map_odom_age_ns`` old.
    tf_rows: (stamp_ns, parent, child, x, y, yaw)."""
    strip = lambda f: f.split('/')[-1]
    m2o = Series([(t, x, y, yaw) for t, p, c, x, y, yaw in tf_rows if strip(p) == map_frame and strip(c) == odom_frame])
    o2b = Series([(t, x, y, yaw) for t, p, c, x, y, yaw in tf_rows if strip(p) == odom_frame and strip(c) == base_frame])
    out, stale = [], 0
    for t, pose in zip(o2b.t, o2b.p):
        m = m2o.latest(t)
        if m is None:
            continue
        if t - m[0] > max_map_odom_age_ns:
            stale += 1
            continue
        out.append((t,) + compose(m[1], pose))
    s = Series(out)
    s.stale_map_odom = stale
    s.map_odom = m2o
    s.resets = m2o.resets + o2b.resets
    s.dropped_nonfinite = m2o.dropped_nonfinite + o2b.dropped_nonfinite
    return s


# Predefined alignment criteria (fixed before the Isaac scenario pilots, 2026-12-06; POST_PILOT_ANALYSIS §4.3).
ALIGN = {
    'motion_xy_m': 0.01, 'motion_yaw_rad': 0.01,        # first true motion (unchanged)
    'guard_ns': 200_000_000,                            # window ends 0.2 s before first true motion
    'stable_map_odom_xy_m': 0.001, 'stable_map_odom_yaw_rad': 0.001,   # map->odom "unchanged"
    'min_stable_ns': 2_000_000_000,                     # stable window at least 2 s
    'truth_still_xy_m': 0.002, 'truth_still_yaw_rad': 0.002,           # truth stationary inside the window
    'sync_ns': 50_000_000, 'min_pairs': 5,
    'max_spread_m': 0.01, 'max_spread_rad': 0.01,       # acceptance limits (unchanged)
    # Statistic the limits apply to. Owner decision 2026-12-06 after Isaac pilot 1: 'median' (median
    # absolute pair deviation from the median transform). In Isaac, slam_toolbox's map->odom alternates by
    # one 1 cm map cell while the robot stands still, so the maximum deviation equals the cell size (10.005 mm)
    # although the transform is right; the maximum and p95 stay reported as alignment uncertainty.
    'accept_statistic': 'median',
    'max_map_odom_age_ns': 500_000_000,                 # freshness (unchanged, map_pose_series)
    'cross_check_xy_m': 0.05, 'cross_check_yaw_rad': 0.05,   # gross-error check against the expected transform
}


@dataclass
class Alignment:
    status: str                      # 'ok' or 'unavailable: <reason>'
    T_world_map: tuple | None = None
    pairs: int = 0
    window_ns: tuple | None = None
    spread_xy_m: float | None = None
    spread_yaw_rad: float | None = None
    model_origin: str = 'identity (assumed; not verified by the alignment)'
    drift: list = field(default_factory=list)
    method: str | None = None        # 'stable_window' | 'full_pre_motion' (no stable window of the minimum length)
    robust: dict = field(default_factory=dict)        # p95 / MAD of the pair deviations
    cross_check: dict = field(default_factory=dict)   # against the expected transform and the commanded spawn
    sensitivity: dict = field(default_factory=dict)   # shift to the all-pre-motion median (uncertainty indicator)

    def to_world(self, pose):
        return None if self.T_world_map is None or pose is None else compose(self.T_world_map, pose)

    def summary(self):
        return {'status': self.status, 'method': self.method, 'T_world_map': self.T_world_map, 'pairs': self.pairs,
                'window_ns': self.window_ns, 'spread_xy_m': self.spread_xy_m, 'spread_yaw_rad': self.spread_yaw_rad,
                'robust': self.robust, 'cross_check': self.cross_check, 'sensitivity': self.sensitivity,
                'model_origin': self.model_origin}


def base_from_model(truth, offset=(0.0, 0.0, 0.0)):
    """Ground truth of base_link from model-frame truth and the rigid offset model->base_link."""
    if offset == (0.0, 0.0, 0.0):
        return truth
    s = Series([(t,) + compose(p, offset) for t, p in zip(truth.t, truth.p)])
    s.resets, s.dropped_nonfinite = truth.resets, truth.dropped_nonfinite
    return s


def first_motion_ns(truth, *, xy_m=0.01, yaw_rad=0.01):
    """First stamp at which the ground-truth base pose left its initial pose."""
    if not len(truth):
        return None
    p0 = truth.p[0]
    for t, p in zip(truth.t, truth.p):
        if math.hypot(p[0] - p0[0], p[1] - p0[1]) > xy_m or abs(wrap(p[2] - p0[2])) > yaw_rad:
            return t
    return None


def stable_map_odom_window(map_odom, t_end, *, xy_m, yaw_rad, min_ns):
    """Longest interval [t0, t1] ending at or before t_end in which map->odom stays within xy_m AND yaw_rad of
    its first sample; (t0, t1) or None if shorter than min_ns. An interval ends at the first changed sample
    (or at t_end); the last sample before t_end holds until t_end."""
    if map_odom is None or not len(map_odom):
        return None
    idx = [i for i, t in enumerate(map_odom.t) if t < t_end]
    if not idx:
        return None
    best, i = None, 0
    while i < len(idx):
        a = map_odom.p[idx[i]]
        j = i
        while (j + 1 < len(idx) and math.hypot(map_odom.p[idx[j + 1]][0] - a[0], map_odom.p[idx[j + 1]][1] - a[1]) <= xy_m
               and abs(wrap(map_odom.p[idx[j + 1]][2] - a[2])) <= yaw_rad):
            j += 1
        t0 = map_odom.t[idx[i]]
        t1 = map_odom.t[idx[j + 1]] if j + 1 < len(idx) else t_end
        if best is None or t1 - t0 > best[1] - best[0]:
            best = (t0, t1)
        i = j + 1
    return best if best and best[1] - best[0] >= min_ns else None


def _pairs(truth, map_series, t0, t1, sync_ns):
    out = []
    for t, p in zip(map_series.t, map_series.p):
        if t < t0:
            continue
        if t >= t1:
            break
        g = truth.at(t, max_gap_ns=sync_ns)
        if g is not None:
            out.append((t, compose(g, inverse(p))))
    return out


def _median_T(pairs):
    xs, ys, yaws = zip(*(q for _, q in pairs))
    return (float(np.median(xs)), float(np.median(ys)), circular_median(yaws))


def _deviations(pairs, T):
    dxy = np.array([math.hypot(q[0] - T[0], q[1] - T[1]) for _, q in pairs])
    dyaw = np.array([abs(wrap(q[2] - T[2])) for _, q in pairs])
    return dxy, dyaw


def initial_alignment(truth, map_series, *, expected_T=None, expected_spawn=None, criteria=None,
                      model_origin='identity (assumed; not verified by the alignment)', **legacy):
    """The fixed primary T_world_map from stationary pre-motion pairs (module docstring, ALIGN criteria).

    Window: the longest interval before (first true motion - guard) in which map->odom is unchanged, at least
    ALIGN['min_stable_ns'] long ('stable_window'); without such an interval, all pairs before the guard
    ('full_pre_motion'). Acceptance: the median pair deviation from the median transform (ALIGN['accept_statistic'];
    'max' for the earlier maximum) <= max_spread_m and max_spread_rad (unchanged limits), the maximum
    reported as spread_xy_m/spread_yaw_rad, truth stationary inside the window, at least min_pairs synchronized pairs, and, if given,
    agreement with ``expected_T`` (the transform implied by the backend's frame conventions and the commanded
    spawn) and of the first true pose with ``expected_spawn`` within the gross-error cross-check limits.
    The transform is never re-estimated later; drift is reported separately (drift_diagnostics)."""
    c = dict(ALIGN, **(criteria or {}))
    for k in ('min_pairs', 'sync_ns', 'max_spread_m', 'max_spread_rad'):
        if k in legacy:
            c[k] = legacy[k]
    if not len(truth):
        return Alignment('unavailable: no ground truth', model_origin=model_origin)
    if getattr(truth, 'resets', 0):
        return Alignment(f'unavailable: {truth.resets} ground-truth timestamp reset(s)', model_origin=model_origin)
    if not len(map_series):
        return Alignment('unavailable: no fresh map-frame robot pose (TF map->odom or odom->base_link missing or stale)',
                         model_origin=model_origin)
    if getattr(map_series, 'resets', 0):
        return Alignment(f'unavailable: {map_series.resets} TF timestamp reset(s)', model_origin=model_origin)
    motion = first_motion_ns(truth, xy_m=c['motion_xy_m'], yaw_rad=c['motion_yaw_rad'])
    end = (motion - c['guard_ns']) if motion is not None else truth.t[-1]
    stable = stable_map_odom_window(getattr(map_series, 'map_odom', None), end, xy_m=c['stable_map_odom_xy_m'],
                                    yaw_rad=c['stable_map_odom_yaw_rad'], min_ns=c['min_stable_ns'])
    full = _pairs(truth, map_series, truth.t[0], end, c['sync_ns'])
    if stable:
        method, pairs = 'stable_window', _pairs(truth, map_series, stable[0], stable[1], c['sync_ns'])
    else:
        method, pairs = 'full_pre_motion', full
    if len(pairs) < c['min_pairs']:
        return Alignment(f"unavailable: {len(pairs)} synchronized pre-motion pairs (< {c['min_pairs']})",
                         pairs=len(pairs), model_origin=model_origin, method=method)
    T = _median_T(pairs)
    dxy, dyaw = _deviations(pairs, T)
    spread, spread_yaw = float(dxy.max()), float(dyaw.max())
    robust = {'p95_xy_m': float(np.percentile(dxy, 95)), 'p95_yaw_rad': float(np.percentile(dyaw, 95)),
              'mad_xy_m': float(np.median(dxy)), 'mad_yaw_rad': float(np.median(dyaw)),
              'window_s': (pairs[-1][0] - pairs[0][0]) * 1e-9, 'first_motion_ns': motion, 'guard_ns': c['guard_ns']}
    still = truth.window(pairs[0][0], pairs[-1][0])
    if still:
        p0 = still[0][1]
        robust['truth_motion_in_window_xy_m'] = max(math.hypot(p[0] - p0[0], p[1] - p0[1]) for _, p in still)
        robust['truth_motion_in_window_yaw_rad'] = max(abs(wrap(p[2] - p0[2])) for _, p in still)
    sensitivity = {}
    if len(full) >= c['min_pairs']:
        Tf = _median_T(full)
        d = relative(T, Tf)
        sensitivity = {'all_pre_motion_pairs': len(full), 'shift_xy_m': math.hypot(d[0], d[1]), 'shift_yaw_rad': d[2]}
    problems = []
    if c['accept_statistic'] == 'median':
        acc_xy, acc_yaw, kind = robust['mad_xy_m'], robust['mad_yaw_rad'], ' (median deviation)'
    else:
        acc_xy, acc_yaw, kind = spread, spread_yaw, ''
    robust['accept_statistic'] = c['accept_statistic']
    if acc_xy > c['max_spread_m']:
        problems.append(f"translational spread{kind} {acc_xy:.4f} m > {c['max_spread_m']}")
    if acc_yaw > c['max_spread_rad']:
        problems.append(f"rotational spread{kind} {acc_yaw:.4f} rad > {c['max_spread_rad']}")
    if robust.get('truth_motion_in_window_xy_m', 0.0) > c['truth_still_xy_m'] or \
            robust.get('truth_motion_in_window_yaw_rad', 0.0) > c['truth_still_yaw_rad']:
        problems.append('ground truth not stationary inside the alignment window')
    cross = {}
    if expected_T is not None:
        d = relative(tuple(expected_T), T)
        cross['expected_T_world_map'] = tuple(expected_T)
        cross['delta_xy_m'], cross['delta_yaw_rad'] = math.hypot(d[0], d[1]), d[2]
        if cross['delta_xy_m'] > c['cross_check_xy_m'] or abs(d[2]) > c['cross_check_yaw_rad']:
            problems.append(f"transform disagrees with the expected one by {cross['delta_xy_m']:.3f} m / {d[2]:.3f} rad")
    if expected_spawn is not None:
        d = relative(tuple(expected_spawn), truth.p[0])
        cross['commanded_spawn'] = tuple(expected_spawn)
        cross['spawn_delta_xy_m'], cross['spawn_delta_yaw_rad'] = math.hypot(d[0], d[1]), d[2]
        if cross['spawn_delta_xy_m'] > c['cross_check_xy_m'] or abs(d[2]) > c['cross_check_yaw_rad']:
            problems.append(f"initial true pose differs from the commanded spawn by {cross['spawn_delta_xy_m']:.3f} m / {d[2]:.3f} rad")
    status = 'ok' if not problems else 'unavailable: ' + '; '.join(problems)
    return Alignment(status, T if not problems else None, len(pairs), (pairs[0][0], pairs[-1][0]),
                     spread, spread_yaw, model_origin, method=method, robust=robust, cross_check=cross,
                     sensitivity=sensitivity)


def expected_T_world_map(simulator, spawn):
    """T_world_map implied by the backend's frame conventions (cross-check only, never used as the alignment).

    Gazebo: odometry starts at zero at the spawn pose and the SLAM map starts at odom, so T = spawn.
    Isaac: the rig's odometry is seeded with the true spawn pose (odom == world at start; robot_rig.py), and
    the SLAM map starts at odom, so T = identity."""
    if spawn is None:
        return None
    if simulator == 'gz':
        return tuple(spawn)
    if simulator == 'isaac':
        return (0.0, 0.0, 0.0)
    return None


def stationary_intervals(truth, *, min_ns=1_000_000_000, xy_m=0.002, yaw_rad=0.002, max_gap_ns=200_000_000):
    """[(t0, t1)] where the true base pose stays within xy_m AND yaw_rad (no in-place rotation)
    for at least min_ns, with no sample gap above max_gap_ns."""
    out, i = [], 0
    while i < len(truth.t):
        j = i
        while (j + 1 < len(truth.t) and truth.t[j + 1] - truth.t[j] <= max_gap_ns
               and math.hypot(truth.p[j + 1][0] - truth.p[i][0], truth.p[j + 1][1] - truth.p[i][1]) <= xy_m
               and abs(wrap(truth.p[j + 1][2] - truth.p[i][2])) <= yaw_rad):
            j += 1
        if truth.t[j] - truth.t[i] >= min_ns:
            out.append((truth.t[i], truth.t[j]))
        i = j + 1
    return out


def rest_onset(truth, t0, t1, *, xy_m=0.001, yaw_rad=0.001, min_ns=1_000_000_000, max_gap_ns=200_000_000):
    """First stamp in [t0, t1) from which the true pose stays within xy_m AND yaw_rad for at least min_ns
    (inside [t0, t1]), with no sample gap above max_gap_ns; None if the robot never came to rest.
    Definition fixed before the Isaac pilots (POST_PILOT_ANALYSIS: 1 mm for >= 1 s)."""
    w = truth.window(t0, t1)
    for i, (ti, pi) in enumerate(w):
        if t1 - ti < min_ns:
            return None
        for j in range(i + 1, len(w)):
            tj, pj = w[j]
            if tj - w[j - 1][0] > max_gap_ns or math.hypot(pj[0] - pi[0], pj[1] - pi[1]) > xy_m \
                    or abs(wrap(pj[2] - pi[2])) > yaw_rad:
                break
            if tj - ti >= min_ns:
                return ti
    return None


def drift_diagnostics(alignment, truth, map_series):
    """Discrepancy of the map-to-world transform at later stationary intervals (diagnostic only)."""
    if alignment.T_world_map is None:
        return []
    out = []
    for t0, t1 in stationary_intervals(truth):
        if alignment.window_ns and t1 <= alignment.window_ns[1]:
            continue
        mid = (t0 + t1) // 2
        m, g = map_series.at(mid), truth.at(mid)
        if m is None or g is None:
            continue
        T = compose(g, inverse(m))
        d = relative(alignment.T_world_map, T)
        out.append({'t0_ns': t0, 't1_ns': t1, 'delta_xy_m': math.hypot(d[0], d[1]), 'delta_yaw_rad': d[2]})
    return out


def cross_track(poly, point):
    """Unsigned distance from a point to a polyline [(x, y, ...)]."""
    if not poly:
        return math.inf
    if len(poly) == 1:
        return math.hypot(point[0] - poly[0][0], point[1] - poly[0][1])
    best = math.inf
    for a, b in zip(poly, poly[1:]):
        ax, ay, bx, by = a[0], a[1], b[0], b[1]
        dx, dy = bx - ax, by - ay
        L = dx * dx + dy * dy
        f = 0.0 if L == 0 else max(0.0, min(1.0, ((point[0] - ax) * dx + (point[1] - ay) * dy) / L))
        best = min(best, math.hypot(point[0] - ax - f * dx, point[1] - ay - f * dy))
    return best
