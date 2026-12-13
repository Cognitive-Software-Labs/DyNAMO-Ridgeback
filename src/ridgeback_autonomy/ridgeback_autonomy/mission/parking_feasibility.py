"""Backend-neutral path sampling, bounded search and snapshot drift guards.

These checks veto a global path; they never execute it or relax geometric
parking checks. NavFn's exploration tolerance/unknown policy is not trusted.
"""

from dataclasses import dataclass, replace
import math

import numpy as np

from ridgeback_autonomy.mission.parking_geometry import (
    normalize_angle, planar_path_length, rotated_footprint_vertices,
)
from ridgeback_autonomy.mission.parking_planner import (
    footprint_rejection_reason, points_to_polygon_distance, ranking_key,
)


def pose_xyyaw(pose):
    p, q = pose.position, pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not all(math.isfinite(v) for v in values) or norm < 1e-9:
        raise ValueError('invalid_pose')
    x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
    return p.x, p.y, math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def candidate_groups(plan, approach, per_class=6):
    """Every geometrically valid goal, in batches of at most ``per_class``, class by class.

    Classes follow ``ranking_key``: the direction tiers of ``plan.target.direction_ranking``
    (G1's right and left share one class unless a side preference splits it, preferred
    side first). A class's first batch covers its angular sectors with each sector's
    best-ranked candidate (the route is checked via the pre-parking pose and a straight
    approach, so outer-reach poses gain no turning room), then fills spare slots in the
    existing reach/clearance order; its later batches hold the rest in that order.
    The caller moves to a lower class only after every batch of the higher one; how
    far it got is ``route_search_summary``.
    """
    keyed = {}
    for c in plan.candidates:
        if c.status in ('valid', 'selected'):
            keyed.setdefault(ranking_key(c.task_x, c.task_y, plan.target, approach)[0], []).append(c)
    groups = []
    for key in sorted(keyed):
        pool = keyed[key]
        ordered = []
        while pool:
            best = min(c.reach_error_m for c in pool)
            tier = [c for c in pool if c.reach_error_m <= best + (plan.reach_tie_m or plan.resolution_m)]
            clearance = max(c.clearance_m for c in tier)
            tier = [c for c in tier if c.clearance_m >= clearance - plan.resolution_m]
            chosen = tier[0]
            ordered.append(chosen)
            pool = [c for c in pool if c is not chosen]
        sectors = {}
        for c in ordered:
            angle = math.atan2(c.task_y - plan.target.y, c.task_x - plan.target.x)
            sectors.setdefault(math.floor(angle / (math.pi / 4)), []).append(c)
        chosen = [bucket[0] for bucket in sectors.values()][:per_class]
        chosen += [c for c in ordered if all(c is not a for a in chosen)][:per_class - len(chosen)]
        rest = [c for c in ordered if all(c is not a for a in chosen)]
        groups += [batch for batch in [chosen] + [rest[i:i + per_class]
                                                  for i in range(0, len(rest), per_class)] if batch]
    return groups


def route_search_summary(plan, approach):
    """Per class, in checking order: its valid goals, how many routes were checked and
    found feasible, and whether that settles the class.

    ``feasible``: a route was found. ``none_feasible``: every valid goal was checked and
    none had a safe route. ``incomplete``: checking stopped with goals unchecked, so the
    class is not shown blocked. ``unchecked``: not reached.
    """
    classes = {}
    for c in plan.candidates:
        if c.status in ('valid', 'selected') or c.path_status != 'unchecked':
            key, name, _ = ranking_key(c.task_x, c.task_y, plan.target, approach)
            entry = classes.setdefault(key, {'class': name, 'valid': 0, 'checked': 0, 'feasible': 0})
            entry['valid'] += 1
            entry['checked'] += c.path_status != 'unchecked'
            entry['feasible'] += c.path_status == 'valid'
    summary = []
    for key in sorted(classes):
        entry = classes[key]
        entry['outcome'] = ('feasible' if entry['feasible'] else 'unchecked' if not entry['checked']
                            else 'none_feasible' if entry['checked'] == entry['valid'] else 'incomplete')
        summary.append(entry)
    return summary


def describe_route_search(summary):
    """One log line for ``route_search_summary``."""
    return '; '.join(f"{e['class']} {e['outcome']} ({e['checked']}/{e['valid']} checked, "
                     f"{e['feasible']} feasible)" for e in summary) or 'no valid goal'


# NavFn starts a path at the robot's grid-snapped cell; poses this close are snapping.
START_SNAP_TOLERANCE_M = 0.10


def select_path_candidate(candidates, resolution, robot_xy=None, reach_tie=None):
    """The selected candidate of a batch; ``select_path_candidate_explained`` says why."""
    return select_path_candidate_explained(candidates, resolution, robot_xy, reach_tie)[0]


def select_path_candidate_explained(candidates, resolution, robot_xy=None, reach_tie=None):
    """Pick among route-feasible candidates of one class, with the deciding criterion.

    In order, each within one grid cell counting as equal (the map cannot resolve
    less): reach tier, larger footprint clearance, shorter validated route; then the
    smaller straight-line distance from the robot (``robot_xy``); then the earliest
    candidate in checking order, reported as ``residual_order`` so a decision the
    criteria could not make is visible. None of these steps looks at G1's left or right.
    """
    tier = list(candidates)
    if len(tier) == 1:
        return tier[0], 'only_candidate'
    best_error = min(c.reach_error_m for c in tier)
    tier = [c for c in tier if c.reach_error_m <= best_error + (reach_tie or resolution)]
    if len(tier) == 1:
        return tier[0], 'reach'
    best_clearance = max(c.clearance_m for c in tier)
    tier = [c for c in tier if c.clearance_m >= best_clearance - resolution]
    if len(tier) == 1:
        return tier[0], 'clearance'
    best_length = min(c.path_length_m for c in tier)
    tier = [c for c in tier if c.path_length_m <= best_length + resolution]
    if len(tier) == 1:
        return tier[0], 'route_length'
    if robot_xy is not None:
        d = lambda c: math.hypot(c.base_x - robot_xy[0], c.base_y - robot_xy[1])
        best = min(map(d, tier))
        tier = [c for c in tier if d(c) <= best + resolution]
        if len(tier) == 1:
            return tier[0], 'robot_distance'
    return tier[0], 'residual_order'


def path_rejection(path, candidate, start, grid, target, config, keepout, *, occupied=(),
                   heading_envelope_rad=0.0):
    """Check endpoints and swept footprints at <=half-cell / 0.05 rad steps.

    The swept route starts at the robot's actual pose and yaw in place of the
    planner's start cell (which must lie within 0.10 m). Identity orientations on
    intermediate poses are planner placeholders and inherit the previous heading;
    every other yaw change is swept with the rotated footprint. ``occupied`` are
    further poses the robot physically stood at (the mission start).

    ``heading_envelope_rad`` > 0 (validation stage, 2026-12-10): on every segment except the
    final straight connector, the footprint is also checked at the headings the controller can
    take there: the segment's travel direction, forwards and reversed, each within +-the envelope
    (5 samples). In the 32 recorded pre-parking legs the executed heading turned up to 169 deg
    from the start yaw (the held-yaw model alone) but stayed within 34 deg of the travel
    direction; the final connector kept its yaw within 6.6 deg, so it keeps the held-yaw model.
    """
    if path is None or not path.poses:
        return 'empty_path'
    if len(path.poses) > 2000:
        return 'path_sampling_budget_exceeded'
    if path.header.frame_id != grid.frame_id:
        return 'path_frame'
    try:
        if any(p.header.frame_id not in ('', grid.frame_id) for p in path.poses):
            return 'path_pose_frame'
        poses = [pose_xyyaw(p.pose) for p in path.poses]
    except ValueError:
        return 'path_nonfinite_or_invalid_rotation'
    if math.hypot(poses[0][0] - start[0], poses[0][1] - start[1]) > START_SNAP_TOLERANCE_M:
        return 'path_start_mismatch'
    end = poses[-1]
    if math.hypot(end[0] - candidate.base_x, end[1] - candidate.base_y) > 0.10:
        return 'path_goal_mismatch'
    if abs(normalize_angle(end[2] - candidate.yaw)) > 0.12:
        return 'path_goal_yaw_mismatch'
    for stood in (start,) + tuple(occupied):
        grid = _start_footprint_known(grid, stood, config)
    poses = driven_poses(path, candidate, start, poses)
    # Same samples, same order and the same arithmetic as the per-footprint loop
    # (_swept_reference), evaluated in one vectorized pass (pilot PC01, 2026-12-10: the
    # envelope's 11 footprints per sample took 2.55 s for one route and blocked the node).
    samples, exceeded = _route_samples(poses, grid, heading_envelope_rad)
    reason = _first_failure(samples, grid, config, target, keepout)
    if reason is not None:
        return reason
    return 'path_sampling_budget_exceeded' if exceeded else None


def _connector_index(poses):
    """Index of the final straight connector: the last segment that moves. The mission's route
    already ends with the parking pose and driven_poses appends it once more, so the last
    segment can be zero-length (pilot PC01, 2026-12-10: the envelope was then applied to the
    rear-first connector beside G1 and rejected every route with path_heading_envelope_g1_keepout)."""
    for i in range(len(poses) - 2, -1, -1):
        a, b = poses[i], poses[i + 1]
        if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-3:
            return i
    return len(poses) - 2


def _route_samples(poses, grid, heading_envelope_rad):
    """([(x, y, yaw, label)], budget_exceeded) in path_rejection's order; sampling stops at the
    segment whose samples would exceed the budget (as the loop did before checking it)."""
    budget = 2000 if heading_envelope_rad <= 0.0 else 12000
    last = _connector_index(poses)   # the final straight connector keeps the held-yaw model
    out = []
    for index, (a, b) in enumerate(zip(poses, poses[1:])):
        extra = ()
        if (heading_envelope_rad > 0.0 and index < last
                and math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-3):
            tangent = math.atan2(b[1] - a[1], b[0] - a[0])
            extra = tuple(tangent + flip + heading_envelope_rad * k / 2.0
                          for flip in (0.0, math.pi) for k in (-2, -1, 0, 1, 2))
        dyaw = normalize_angle(b[2] - a[2])
        n = max(1, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / (grid.resolution * 0.5)),
                math.ceil(abs(dyaw) / 0.05))
        budget -= (n + 1) * (1 + len(extra))
        if budget < 0:
            return out, True
        for k in range(n + 1):
            f = k / n
            x, y = a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
            out.append((x, y, a[2] + f * dyaw, ''))
            out.extend((x, y, h, 'heading_envelope_') for h in extra)
    return out, False


def _first_failure(samples, grid, config, target, keepout, chunk=256):
    """path_rejection's reason for the first failing sample, or None, evaluated in chunks of
    ``chunk`` samples in order (an early failure returns without sweeping the rest)."""
    for k in range(0, len(samples), chunk):
        reason = _first_failure_chunk(samples[k:k + chunk], grid, config, target, keepout)
        if reason is not None:
            return reason
    return None


def _first_failure_chunk(samples, grid, config, target, keepout):
    """The first failing sample of ``samples``, or None. Per sample exactly
    footprint_rejection_reason (out of bounds; occupied > unknown > other among cells within
    sqrt(2)/2 cell of the polygon) and then the G1 keep-out, with the same formulas; cells far
    from a sample are skipped by a k-d tree query that cannot exclude a touching cell."""
    if not samples:
        return None
    fp = config.footprint
    if len(fp) < 3:
        return f'path_{samples[0][3]}footprint_other'
    n = len(samples)
    vx = np.empty((n, len(fp))); vy = np.empty((n, len(fp)))
    for i, (x, y, yaw, _) in enumerate(samples):
        c, s_ = math.cos(yaw), math.sin(yaw)
        for j, (lx, ly) in enumerate(fp):
            vx[i, j] = x + c * lx - s_ * ly
            vy[i, j] = y + s_ * lx + c * ly
    res = grid.resolution
    fail = np.zeros(n, dtype=np.int8)        # 0 ok, 1 out_of_bounds, 2 occupied, 3 unknown, 4 other, 5 keep-out
    gx, gy = grid.map_to_local(vx, vy)
    oob = (np.any(gx < 0.0, axis=1) | np.any(gy < 0.0, axis=1) | np.any(gx >= grid.width * res, axis=1)
           | np.any(gy >= grid.height * res, axis=1))
    fail[oob] = 1
    tol = math.sqrt(2.0) * res * 0.5
    # Only cells inside the samples' polygons' bounding box grown by one cell can touch them
    # (the window footprint_rejection_reason reads is the polygon's box +-1 cell).
    inb = ~oob
    if inb.any():
        c0 = max(0, int(math.floor(gx[inb].min() / res)) - 1)
        c1 = min(grid.width - 1, int(math.ceil(gx[inb].max() / res)) + 1)
        r0 = max(0, int(math.floor(gy[inb].min() / res)) - 1)
        r1 = min(grid.height - 1, int(math.ceil(gy[inb].max() / res)) + 1)
        window = grid.data[r0:r1 + 1, c0:c1 + 1]
        rows, cols = np.nonzero((window >= config.occupied_threshold) | (window < 0))
        rows, cols = rows + r0, cols + c0
    else:
        rows = cols = np.zeros(0, dtype=np.int64)
    if rows.size:
        cx, cy = grid.cell_centers(cols, rows)
        values = grid.data[rows, cols]
        centre_x = np.array([s[0] for s in samples]); centre_y = np.array([s[1] for s in samples])
        reach = max(math.hypot(lx, ly) for lx, ly in fp) + tol + 1e-6
        from scipy.spatial import cKDTree
        near = cKDTree(np.column_stack([cx, cy])).query_ball_point(np.column_stack([centre_x, centre_y]), reach)
        pi = np.fromiter((i for i, js in enumerate(near) for _ in js), dtype=np.int64)
        pj = np.fromiter((j for js in near for j in js), dtype=np.int64)
        keep = fail[pi] == 0
        pi, pj = pi[keep], pj[keep]
        if pi.size:
            d = _pair_polygon_distance(cx[pj], cy[pj], vx[pi], vy[pi])
            touching = d <= tol
            pi, val = pi[touching], values[pj[touching]]
            for code, mask in ((2, val >= config.occupied_threshold), (3, val == -1), (4, val < 0)):
                idx = np.unique(pi[mask])
                idx = idx[fail[idx] == 0]
                fail[idx] = code
    ok = np.flatnonzero(fail == 0)
    if ok.size:
        tx = np.full(ok.size, float(target.x)); ty = np.full(ok.size, float(target.y))
        dk = _pair_polygon_distance(tx, ty, vx[ok], vy[ok])
        fail[ok[dk < keepout]] = 5
    bad = np.flatnonzero(fail)
    if not bad.size:
        return None
    i = int(bad[0])
    label = samples[i][3]
    return {1: f'path_{label}footprint_out_of_bounds', 2: f'path_{label}footprint_occupied',
            3: f'path_{label}footprint_unknown', 4: f'path_{label}footprint_other',
            5: f'path_{label}g1_keepout'}[int(fail[i])]


def _pair_polygon_distance(px, py, vx, vy):
    """points_to_polygon_distance for point k against polygon k (rows of vx, vy), same formulas."""
    best = np.full(px.shape, np.inf)
    inside = np.zeros(px.shape, dtype=bool)
    on_edge = np.zeros(px.shape, dtype=bool)
    m = vx.shape[1]
    for j in range(m):
        prev_x, prev_y = vx[:, j - 1], vy[:, j - 1]
        cur_x, cur_y = vx[:, j], vy[:, j]
        sx, sy = cur_x - prev_x, cur_y - prev_y
        length2 = sx * sx + sy * sy
        with np.errstate(divide='ignore', invalid='ignore'):
            t = np.clip(((px - prev_x) * sx + (py - prev_y) * sy) / length2, 0.0, 1.0)
        d = np.where(length2 == 0.0, np.hypot(px - prev_x, py - prev_y),
                     np.hypot(px - (prev_x + t * sx), py - (prev_y + t * sy)))
        best = np.minimum(best, d)
        cross = (py - prev_y) * sx - (px - prev_x) * sy
        dot = (px - prev_x) * sx + (py - prev_y) * sy
        on_edge |= (np.abs(cross) <= 1e-9) & (dot >= 0.0) & (dot <= sx * sx + sy * sy)
        straddle = (cur_y > py) != (prev_y > py)
        with np.errstate(divide='ignore', invalid='ignore'):
            ix = (prev_x - cur_x) * (py - cur_y) / (prev_y - cur_y) + cur_x
        inside ^= straddle & (px < ix)
    return np.where(inside | on_edge, 0.0, best)


def _swept_reference(poses, grid, config, target, keepout, heading_envelope_rad):
    """The per-footprint loop path_rejection used until 2026-12-10 (tests: equivalence)."""
    budget = 2000 if heading_envelope_rad <= 0.0 else 12000
    last = _connector_index(poses)   # the final straight connector keeps the held-yaw model
    for index, (a, b) in enumerate(zip(poses, poses[1:])):
        extra = ()
        if (heading_envelope_rad > 0.0 and index < last
                and math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-3):
            tangent = math.atan2(b[1] - a[1], b[0] - a[0])
            extra = tuple(tangent + flip + heading_envelope_rad * k / 2.0
                          for flip in (0.0, math.pi) for k in (-2, -1, 0, 1, 2))
        dyaw = normalize_angle(b[2] - a[2])
        n = max(1, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / (grid.resolution * 0.5)),
                math.ceil(abs(dyaw) / 0.05))
        budget -= (n + 1) * (1 + len(extra))
        if budget < 0:
            return 'path_sampling_budget_exceeded'
        for k in range(n + 1):
            f = k / n
            x, y = a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
            for yaw, label in ((a[2] + f * dyaw, ''),) + tuple((h, 'heading_envelope_') for h in extra):
                polygon = rotated_footprint_vertices(config.footprint, x, y, yaw)
                reason = footprint_rejection_reason(polygon, grid, config.occupied_threshold)
                if reason:
                    return f'path_{label}footprint_{reason}'
                if points_to_polygon_distance([target.x], [target.y], polygon)[0] < keepout:
                    return f'path_{label}g1_keepout'
    return None


ROUTE_WINDOW_POSES = 8      # driven poses per window; neighbouring windows share one


def route_window(path, candidate, start, grid, config, *, occupied=()):
    """Inclusive grid bounds ((r0, r1, c0, c1), ...) holding every cell ``path_rejection``
    can read for this route, or None when they cannot be bounded (no reuse then).

    It reads cells only within one cell of the bounding box of a footprint placed at a
    swept pose, at ``start`` or at an ``occupied`` pose. Every swept pose interpolates two
    consecutive ``driven_poses``; each run of ``ROUTE_WINDOW_POSES`` of them, sharing its
    last pose with the next run, gets one window, so every swept segment lies inside one.
    Every footprint point lies within the footprint's radius of its pose, whatever its
    orientation, and two more cells cover rounding.
    """
    try:
        driven = driven_poses(path, candidate, start)
    except (AttributeError, ValueError, TypeError):
        return None
    radius = max((math.hypot(x, y) for x, y in config.footprint), default=float('nan'))
    step = ROUTE_WINDOW_POSES - 1
    groups = [driven[i:i + ROUTE_WINDOW_POSES] for i in range(0, max(len(driven) - 1, 1), step)]
    groups += [[tuple(start[:2])]] + [[tuple(o[:2])] for o in occupied]
    res = grid.resolution
    windows = []
    for group in groups:
        xs = [p[0] for p in group]
        ys = [p[1] for p in group]
        # min() and max() skip a NaN silently, so every value is checked.
        if not (math.isfinite(radius) and all(math.isfinite(v) for v in xs + ys)):
            return None
        x0, x1, y0, y1 = min(xs) - radius, max(xs) + radius, min(ys) - radius, max(ys) + radius
        lx, ly = grid.map_to_local([x0, x1, x1, x0], [y0, y0, y1, y1])
        c0 = max(0, math.floor(float(lx.min()) / res) - 2)
        c1 = min(grid.width - 1, math.ceil(float(lx.max()) / res) + 2)
        r0 = max(0, math.floor(float(ly.min()) / res) - 2)
        r1 = min(grid.height - 1, math.ceil(float(ly.max()) / res) + 2)
        if c0 <= c1 and r0 <= r1:
            windows.append((r0, r1, c0, c1))
    return tuple(windows) or None


# A stored sweep is reused only while the robot stays this close to the pose it was swept
# from (never chained from pose to pose): tighter than the 1 mm / 1 mrad rounding used
# before, without its boundary flips. A footprint corner then moves under 1 mm against
# 0.05 m cells. SLAM corrections of a standing robot (about 10 mm) sweep again.
ROUTE_REUSE_POSE_M = 0.0005
ROUTE_REUSE_YAW_RAD = 0.0005


class RouteCheckCache:
    """The last ``path_rejection`` result, reused only while every input it reads is
    unchanged: the route's poses and frames, the candidate, target, keep-out, footprint,
    threshold, occupied poses, the grid's frame, resolution, origin and size, the cells in
    ``route_window`` and the robot pose (within the tolerance above). Anything else in
    the map may change: SLAM rewrites the whole map every 0.5 s while the robot stands
    still, so a whole-map key swept the route on every tick (0.29 s for a 5 m route,
    which delayed odometry past the stationary window; controlled Gazebo run, 2026-11-20).
    """

    def __init__(self):
        self._entry = None

    def clear(self):
        self._entry = None

    def check(self, path, candidate, start, grid, target, config, keepout, *, occupied=(),
              sweep=path_rejection):
        window = route_window(path, candidate, start, grid, config, occupied=occupied)
        key = cells = None
        if window is not None:
            try:
                route = (path.header.frame_id, tuple(
                    (p.header.frame_id, p.pose.position.x, p.pose.position.y, p.pose.position.z,
                     p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z,
                     p.pose.orientation.w) for p in path.poses))
            except AttributeError:
                window = None
        if window is not None:
            key = (route, candidate.base_x, candidate.base_y, candidate.yaw, target.x, target.y,
                   keepout, tuple(config.footprint), config.occupied_threshold,
                   tuple(tuple(o) for o in occupied), grid.frame_id, grid.resolution,
                   grid.origin_x, grid.origin_y, grid.origin_yaw, grid.width, grid.height, window)
            cells = [grid.data[r0:r1 + 1, c0:c1 + 1] for r0, r1, c0, c1 in window]
            entry = self._entry
            if (entry is not None and entry[0] == key and _near(entry[1], start)
                    and all(np.array_equal(a, b) for a, b in zip(entry[2], cells))):
                return entry[3]
        result = sweep(path, candidate, start, grid, target, config, keepout, occupied=occupied)
        self._entry = None if key is None else (
            key, tuple(start[:3]), [c.copy() for c in cells], result)
        return result


def _near(swept, robot):
    return (abs(robot[0] - swept[0]) <= ROUTE_REUSE_POSE_M
            and abs(robot[1] - swept[1]) <= ROUTE_REUSE_POSE_M
            and abs(normalize_angle(robot[2] - swept[2])) <= ROUTE_REUSE_YAW_RAD)


def driven_poses(path, candidate, start, poses=None):
    """The (x, y, yaw) sequence the robot drives along ``path`` from ``start`` to the candidate."""
    if poses is None:
        poses = [pose_xyyaw(p.pose) for p in path.poses]
    # The planner's first pose is the robot's start cell (NavFn: the grid-snapped
    # cell point, a few cm off), not a place the robot drives to, so the swept route
    # starts at the robot's actual pose. Keep the goal connector rather than
    # trusting the endpoint tolerance.
    # NavFn can also begin with more poses inside the snapped start cell's
    # neighbourhood; they are as undriven as the first. Skip the leading ones
    # within the start tolerance path_rejection accepts (2026-11-05: a 6 cm
    # back-step to the cell centre swept the rear edge onto two unseen cells beside
    # the robot and rejected every route). Anything farther is swept as driven.
    # A pose there with a real heading is an in-place rotation and is kept.
    first = 1 if len(poses) > 1 else 0
    skipped = 0
    while (first + skipped < len(poses) - 1
           and _placeholder(path.poses[first + skipped].pose.orientation)
           and math.hypot(poses[first + skipped][0] - start[0],
                          poses[first + skipped][1] - start[1]) <= START_SNAP_TOLERANCE_M):
        skipped += 1
    rest = poses[first + skipped:]
    poses = [tuple(start[:3])] + rest + [(candidate.base_x, candidate.base_y, candidate.yaw)]
    # NavFn leaves intermediate orientations as the identity quaternion and the
    # Omni MPPI controller does not follow path orientations, so those are not
    # headings: the robot translates holonomically keeping its current yaw. Any
    # real yaw (the goal pose, the final approach) is still swept.
    for i in range(1, len(path.poses) - 1 - skipped):
        if _placeholder(path.poses[i + skipped].pose.orientation):
            poses[i] = poses[i][:2] + (poses[i - 1][2],)
    return poses


def _placeholder(q):
    """NavFn's identity orientation on intermediate poses: not a heading."""
    return (q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 1.0)


def _start_footprint_known(grid, start, config):
    """The grid with unknown cells under the robot's own start footprint treated as free.

    The LiDARs cannot see beneath the chassis, so a pose the robot never left
    (e.g. its spawn pose) stays unknown although the robot stands on it.
    Occupied cells and unknown cells elsewhere on the route still reject.
    """
    polygon = rotated_footprint_vertices(config.footprint, *start[:3])
    lx, ly = grid.map_to_local([p[0] for p in polygon], [p[1] for p in polygon])
    res = grid.resolution
    c0, c1 = max(0, int(lx.min() // res) - 1), min(grid.width - 1, int(lx.max() // res) + 1)
    r0, r1 = max(0, int(ly.min() // res) - 1), min(grid.height - 1, int(ly.max() // res) + 1)
    if c0 > c1 or r0 > r1:
        return grid
    cols, rows = np.meshgrid(np.arange(c0, c1 + 1), np.arange(r0, r1 + 1))
    cx, cy = grid.cell_centers(cols, rows)
    under = points_to_polygon_distance(cx, cy, polygon) <= math.sqrt(2.0) * res * 0.5
    window = grid.data[r0:r1 + 1, c0:c1 + 1]
    unknown = under & (window == -1)
    if not unknown.any():
        return grid
    data = grid.data.copy()
    data[r0:r1 + 1, c0:c1 + 1][unknown] = 0
    return replace(grid, data=data)


def path_length(path):
    return planar_path_length((p.pose.position.x, p.pose.position.y) for p in path.poses)


@dataclass(frozen=True)
class PlanningSnapshot:
    robot: tuple
    map_odom: tuple

    def changed(self, robot, map_odom, translation_limit=0.05, yaw_limit=0.03):
        if robot is None or map_odom is None:
            return 'planning_tf_unavailable'
        for name, old, new in (('robot', self.robot, robot), ('map_odom', self.map_odom, map_odom)):
            if (math.hypot(new[0] - old[0], new[1] - old[1]) > translation_limit
                    or abs(normalize_angle(new[2] - old[2])) > yaw_limit):
                return f'{name}_changed'
        return None
