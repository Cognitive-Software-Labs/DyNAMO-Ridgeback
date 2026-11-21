"""Narrow passages on a Nav2 path: where the robot cannot turn, whether it fits aligned, and
the poses that align it before the passage and release it after.

A passage is the stretch of the planned path where the narrowest free chord, measured between
lethal cells of the Nav2 global costmap, is below what the robot needs to turn on the spot
(its circumscribed diameter plus a margin). Inflation is not an obstacle, and an unmapped cell
does not make a passage. The chord is the passage's axis only: the fit is judged by the
basket-aware footprint itself, held at the passage heading and swept through it, keeping the
margin to every lethal cell centre (where the costmap puts the obstacle it saw, within half a
cell) and to every unknown cell (it may hide one). The chord between lethal cells' edges reads
a 1.00 m doorway as 0.88-0.93 m (2026-11-21 arena), so it never refuses a passage by itself.

The crossing line follows the middle of the free cross-section at that heading, so an
off-centre path or a corridor that steps sideways is crossed centred, translating, never
turning. The robot aligns where it can turn freely and is released at a known-free pose
beyond. A robot already in the passage and aligned with it crosses from where it stands; one
that is not and cannot turn there backs straight out to where it can, if that retreat is
clear, or is refused. Unmapped cells beyond a passage end the crossing at the last pose the
map shows clear (``partial``), from where the robot looks again; nothing is treated as free
because it is unknown.

On 2026-11-21 (RoboCup arena) the robot entered a 1.0 m doorway about 50 deg off its axis
and stopped with its basket corner on the jamb: LiDAR returns inside the footprint froze the
collision monitor and every MPPI trajectory for 520 s. Pure numpy; no ROS.
"""
from dataclasses import dataclass
import math

import numpy as np

from ridgeback_autonomy.mission.parking_geometry import normalize_angle, rotated_footprint_vertices
from ridgeback_autonomy.mission.parking_planner import points_to_polygon_distance

LETHAL = 100          # nav_msgs/OccupancyGrid value of a lethal costmap cell
TURN_WITHIN_M = 0.25  # a crossing's turn to its heading is done within this of its start


@dataclass(frozen=True)
class PassageLimits:
    margin_m: float = 0.05             # kept to obstacles on each side, aligned and swept
    turn_margin_m: float = 0.10        # added to the circumscribed diameter: room to turn
    probe_m: float = 1.5               # how far across the path the width is measured
    path_step_m: float = 0.05
    standoffs_m: tuple = (0.35, 0.55, 0.75, 1.0)   # beyond the footprint's half length
    aligned_rad: float = 0.25          # a robot this close to the passage heading is aligned
    min_progress_m: float = 0.30       # a crossing that stops short must advance at least this
    retreat_max_m: float = 2.0         # how far a robot in a passage may back out to turn


@dataclass
class Passage:
    width_m: float                     # narrowest chord between lethal cells' edges
    heading: float                     # crossing heading (map), along the passage toward the goal
    entry: tuple                       # first and last centreline points of the narrow stretch
    exit: tuple
    centreline: list
    align: tuple | None = None         # (x, y, yaw) the crossing starts from
    release: tuple | None = None       # (x, y, yaw) it ends at
    problem: str | None = None         # why it cannot be crossed, or None
    kind: str | None = None            # with a problem: 'blocked' (obstacles) or 'unknown' (unmapped)
    mode: str = 'align'                # align: turn at ``align``, cross; in_place: cross from the
                                       # robot's pose; approach: drive to ``align`` and look again;
                                       # retreat: back straight out to ``retreat``, plan again
    partial: bool = False              # ``release`` stops where the map ends
    retreat: tuple | None = None
    clearance_m: float = math.inf      # least swept clearance to lethal cells


def lethal_cells(grid):
    return grid.data >= LETHAL


def unknown_cells(grid):
    return grid.data < 0


def blocked_cells(grid):
    """Lethal or unknown cells of a costmap MapView (unknown may hide an obstacle)."""
    return lethal_cells(grid) | unknown_cells(grid)


def _cell_free(grid, blocked, x, y):
    r, c = grid.cell_of(x, y)
    h, w = grid.shape
    return 0 <= r < h and 0 <= c < w and not blocked[r, c]


def _free_run(grid, blocked, x, y, ux, uy, limit, step):
    """Free distance from (x, y) along (ux, uy) before a blocked or off-map cell, up to limit:
    samples every ``step``, the distance before the first that is not free."""
    d = step * np.arange(1, int(math.ceil(limit / step - 1e-9)) + 1)
    r = np.floor((y + uy * d - grid.origin_y) / grid.resolution).astype(int)
    c = np.floor((x + ux * d - grid.origin_x) / grid.resolution).astype(int)
    h, w = grid.shape
    free = (r >= 0) & (r < h) & (c >= 0) & (c < w)
    free[free] = ~blocked[r[free], c[free]]
    stop = np.flatnonzero(~free)
    return limit if stop.size == 0 else float(d[stop[0]] - step)


def resample(path_xy, step):
    """Points every ``step`` metres along a polyline."""
    pts = [tuple(map(float, path_xy[0]))]
    for a, b in zip(path_xy, path_xy[1:]):
        seg = math.dist(a, b)
        n = max(1, int(round(seg / step)))
        pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    return pts


def _footprint_clearance(grid, blocked, footprint, pose):
    """Smallest distance from the footprint at ``pose`` to a blocked cell centre within reach."""
    radius = max(math.hypot(x, y) for x, y in footprint) + 0.3
    r0, c0 = grid.cell_of(pose[0] - radius, pose[1] - radius)
    r1, c1 = grid.cell_of(pose[0] + radius, pose[1] + radius)
    h, w = grid.shape
    r0, c0, r1, c1 = max(r0, 0), max(c0, 0), min(r1, h - 1), min(c1, w - 1)
    rows, cols = np.nonzero(blocked[r0:r1 + 1, c0:c1 + 1])
    if rows.size == 0:
        return math.inf
    cx = grid.origin_x + (cols + c0 + 0.5) * grid.resolution
    cy = grid.origin_y + (rows + r0 + 0.5) * grid.resolution
    return float(points_to_polygon_distance(cx, cy, rotated_footprint_vertices(footprint, *pose)).min())


def turn_clear(grid, blocked, footprint, x, y, margin):
    """Whether the robot can turn freely at (x, y): its circumscribed disc plus the margin is
    free of blocked cells."""
    radius = max(math.hypot(px, py) for px, py in footprint) + margin
    for a in np.linspace(0, 2 * math.pi, 72, endpoint=False):
        if _free_run(grid, blocked, x, y, math.cos(a), math.sin(a), radius, grid.resolution / 2) < radius:
            return False
    return True


def narrowest_chord(grid, blocked, x, y, limit, step, directions=36):
    """(width, axis angle, centre): the shortest free chord through (x, y) over ``directions``
    across the half circle, its direction, and its midpoint. In a doorway that is the jamb to
    jamb line, whatever angle the path crosses it at."""
    best = (math.inf, 0.0, (x, y))
    for a in np.linspace(0.0, math.pi, directions, endpoint=False):
        ux, uy = math.cos(a), math.sin(a)
        fwd = _free_run(grid, blocked, x, y, ux, uy, limit, step)
        back = _free_run(grid, blocked, x, y, -ux, -uy, limit, step)
        if fwd + back < best[0]:
            best = (fwd + back, a, (x + ux * (fwd - back) / 2, y + uy * (fwd - back) / 2))
    return best


def _segment(a, b, yaw, step):
    """Poses from ``a`` to ``b`` (xy) every ``step`` at a fixed ``yaw``, both ends included."""
    n = max(1, int(math.ceil(math.dist(a[:2], b[:2]) / step)))
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, yaw) for k in range(n + 1)]


def _sweep(grid, lethal, unknown, footprint, poses, margin):
    """(n, why, least): how many of ``poses`` from the first keep the margin, why the next does
    not ('blocked' by a lethal cell, 'unknown' for an unmapped one, None when all do), and the
    least clearance to lethal cells over those that do."""
    least = math.inf
    for i, pose in enumerate(poses):
        c = _footprint_clearance(grid, lethal, footprint, pose)
        if c < margin:
            return i, 'blocked', least
        if _footprint_clearance(grid, unknown, footprint, pose) < margin:
            return i, 'unknown', least
        least = min(least, c)
    return len(poses), None, least


def find_passage(path_xy, grid, footprint, limits=PassageLimits(), robot=None):
    """The first narrow passage along ``path_xy`` (map points from the robot to the goal), or
    None. Its ``problem`` and ``kind`` say why it cannot be crossed; otherwise ``mode`` says
    how, with ``align``, ``release`` or ``retreat`` set. ``robot`` (map x, y, yaw) lets a robot
    already in the passage cross from where it stands."""
    from scipy import ndimage
    if len(path_xy) < 2:
        return None
    lethal, unknown = lethal_cells(grid), unknown_cells(grid)
    blocked = lethal | unknown
    step = limits.path_step_m
    pts = resample(path_xy, step)
    radius = max(math.hypot(x, y) for x, y in footprint)
    turn_width = 2 * radius + limits.turn_margin_m
    # Only a point nearer than half that width to something can lie on a chord that short.
    clearance = ndimage.distance_transform_edt(~lethal) * grid.resolution
    narrow, centres, widths, axes = [], [], [], []
    h, w = grid.shape
    for x, y in pts:
        r, c = grid.cell_of(x, y)
        if not (0 <= r < h and 0 <= c < w) or clearance[r, c] >= turn_width / 2:
            narrow.append(False); centres.append((x, y)); widths.append(math.inf); axes.append(None)
            continue
        width, angle, centre = narrowest_chord(grid, lethal, x, y, limits.probe_m, grid.resolution / 2)
        narrow.append(width < turn_width)
        centres.append(centre); widths.append(width); axes.append(angle)
    if not any(narrow):
        return None
    first = narrow.index(True)
    last = first
    while last + 1 < len(narrow) and narrow[last + 1]:
        last += 1
    # The passage runs across its narrowest chord, toward the goal along the path.
    k = min(range(first, last + 1), key=lambda i: widths[i])
    heading = axes[k] + math.pi / 2
    a, b = pts[max(0, first - 4)], pts[min(len(pts) - 1, last + 4)]
    if math.cos(heading) * (b[0] - a[0]) + math.sin(heading) * (b[1] - a[1]) < 0:
        heading += math.pi
    mid = centres[k]
    half_length = max(-min(x for x, _ in footprint), max(x for x, _ in footprint))

    def crossing_line(yaw):
        """Along ``yaw`` through the narrowest chord's midpoint over the narrow stretch, moved
        across to the middle of the free cross-section wherever that is too narrow to turn in;
        and the least clearance of the footprint held at ``yaw`` along it (lethal cells)."""
        ux, uy, nx, ny = math.cos(yaw), math.sin(yaw), -math.sin(yaw), math.cos(yaw)
        along = [(p[0] - mid[0]) * ux + (p[1] - mid[1]) * uy for p in pts[first:last + 1]]
        line = []
        for s in np.arange(min(along), max(along) + step / 2, step):
            bx, by = mid[0] + ux * s, mid[1] + uy * s
            left = _free_run(grid, lethal, bx, by, nx, ny, limits.probe_m, grid.resolution / 2)
            right = _free_run(grid, lethal, bx, by, -nx, -ny, limits.probe_m, grid.resolution / 2)
            shift = (left - right) / 2 if left + right < turn_width else 0.0
            line.append((bx + nx * shift, by + ny * shift))
        line = line or [mid]
        return line, min(_footprint_clearance(grid, lethal, footprint, (x, y, yaw)) for x, y in line)

    # The chord's direction is only an estimate of the passage axis: between offset jambs it
    # tilts. When the footprint does not fit at it, a heading within 15 deg that it does fit
    # at (the best of them) is the axis instead.
    heading = normalize_angle(heading)
    line, fit = crossing_line(heading)
    if fit < limits.margin_m:
        chord, best = heading, limits.margin_m
        for delta in np.radians((5.0, -5.0, 10.0, -10.0, 15.0, -15.0)):
            other_line, other_fit = crossing_line(normalize_angle(chord + delta))
            if other_fit >= best:
                heading, line, best = normalize_angle(chord + delta), other_line, other_fit
    ux, uy = math.cos(heading), math.sin(heading)
    passage = Passage(width_m=float(widths[k]), heading=heading,
                      entry=line[0], exit=line[-1], centreline=line)

    def refuse(problem, kind='blocked'):
        passage.problem, passage.kind = problem, kind
        return passage

    def released(start, yaw, ahead):
        """Set ``release`` (and ``partial``) for a crossing from ``start`` at ``yaw`` into the
        line points ``ahead`` and straight on beyond them; (problem, kind) or None."""
        into = _segment(start, ahead[0], yaw, step)[:-1] if ahead else []
        body = []
        for p, q in zip(ahead, ahead[1:]):
            body += _segment(p, q, yaw, step)[:-1]
        end = ahead[-1] if ahead else start
        reach = half_length + max(limits.standoffs_m)
        beyond = [(end[0] + ux * d, end[1] + uy * d, yaw) for d in np.arange(0.0, reach + step / 2, step)]
        poses, inner = into + body + beyond, len(into) + len(body)
        # A start already nearer than the margin (the robot where it stands) may only get
        # farther on the way in; in contact, nothing moves.
        c0 = min(_footprint_clearance(grid, lethal, footprint, poses[0]),
                 _footprint_clearance(grid, unknown, footprint, poses[0]))
        if c0 <= 0.0:
            return 'the footprint already touches an obstacle or unmapped cell', 'blocked'
        n, why, least = _sweep(grid, lethal, unknown, footprint, into, min(limits.margin_m, c0 - 1e-3))
        if why is None:
            m, why, rest = _sweep(grid, lethal, unknown, footprint, poses[n:], limits.margin_m)
            n, least = n + m, min(least, rest)
        passage.clearance_m = least
        for standoff in limits.standoffs_m:
            i = inner + int(round((half_length + standoff) / step))
            if i < n:
                passage.release = poses[i]
                return None
        if why == 'blocked':
            if n < inner:
                return (f'the aligned footprint would pass within {limits.margin_m:.2f} m of an '
                        f'obstacle in the passage', 'blocked')
            return 'no clear pose beyond the passage', 'blocked'
        # Unmapped cells: as far as the map shows clear, if that is real progress.
        if n and math.dist(poses[n - 1][:2], start[:2]) >= limits.min_progress_m:
            passage.release, passage.partial = poses[n - 1], True
            return None
        return 'unmapped cells at the passage; nothing clear to cross into yet', 'unknown'

    inside = robot is not None and first * step <= half_length
    if inside:
        s_robot = (robot[0] - mid[0]) * ux + (robot[1] - mid[1]) * uy
        ahead = [p for p in line if (p[0] - mid[0]) * ux + (p[1] - mid[1]) * uy > s_robot + step / 2]
        # Aligned already: cross from here at the robot's own heading, turning nowhere.
        if heading_error(robot[2], heading) <= limits.aligned_rad:
            passage.align = tuple(robot)
            outcome = released(robot, robot[2], ahead)
            if outcome is None:
                passage.mode = 'in_place'
                return passage
            passage.align = None
            return refuse(*outcome)             # it stays where it is
        if turn_clear(grid, blocked, footprint, robot[0], robot[1], limits.margin_m):
            # It can turn where it stands: that is its alignment pose.
            passage.align = (robot[0], robot[1], heading)
            outcome = released(passage.align, heading, ahead)
            return refuse(*outcome) if outcome else passage
        # Not aligned and no room to turn: only a straight, clear retreat to where it can.
        back = (-math.cos(robot[2]), -math.sin(robot[2]))
        start = _footprint_clearance(grid, blocked, footprint, robot)
        for d in np.arange(step, limits.retreat_max_m + step / 2, step):
            pose = (robot[0] + back[0] * d, robot[1] + back[1] * d, robot[2])
            if _footprint_clearance(grid, blocked, footprint, pose) < min(limits.margin_m, start - 1e-3):
                break
            if turn_clear(grid, blocked, footprint, pose[0], pose[1], limits.margin_m):
                if retreat_problem((np.zeros(0), np.zeros(0)), grid, footprint, robot, pose,
                                   limits.margin_m, step) is None:
                    passage.mode, passage.retreat = 'retreat', pose
                    return passage
                break
        return refuse('in a narrow passage, not aligned with it, with no room to turn and no '
                      'clear straight retreat')

    # Outside: align before the passage where the robot can turn (unmapped cells on the way
    # in only shorten the crossing), then cross.
    for standoff in limits.standoffs_m:
        d = half_length + standoff
        pose = (passage.entry[0] - ux * d, passage.entry[1] - uy * d, heading)
        if not _cell_free(grid, blocked, pose[0], pose[1]):
            continue
        if not turn_clear(grid, blocked, footprint, pose[0], pose[1], limits.margin_m):
            continue
        # Up to where the footprint reaches the passage; the passage itself is swept below.
        edge = (passage.entry[0] - ux * half_length, passage.entry[1] - uy * half_length)
        if _sweep(grid, lethal, unknown, footprint, _segment(pose, edge, heading, step),
                  limits.margin_m)[1] != 'blocked':
            passage.align = pose
            break
    if passage.align is None:
        return refuse('no pose before the passage where the robot can turn to align')
    outcome = released(passage.align, heading, line)
    if outcome is None:
        return passage
    if outcome[1] == 'unknown' and robot is not None and \
            math.dist(robot[:2], passage.align[:2]) >= limits.min_progress_m:
        # Nothing clear to cross into yet: go and look from the alignment pose.
        passage.mode = 'approach'
        return passage
    return refuse(*outcome)


def signed_distance(px, py, polygon):
    """Distance of each point to the polygon's edges, negative inside (penetration depth), so a
    return the footprint overlaps still shows whether a move takes the robot off it."""
    from ridgeback_autonomy.mission.parking_planner import points_in_polygon
    px, py = np.asarray(px, float), np.asarray(py, float)
    best = np.full(px.shape, np.inf)
    prev = polygon[-1]
    for cur in polygon:
        sx, sy = cur[0] - prev[0], cur[1] - prev[1]
        length2 = sx * sx + sy * sy
        t = np.clip(((px - prev[0]) * sx + (py - prev[1]) * sy) / length2, 0.0, 1.0) if length2 else 0.0
        best = np.minimum(best, np.hypot(px - (prev[0] + t * sx), py - (prev[1] + t * sy)))
        prev = cur
    return np.where(points_in_polygon(px, py, polygon), -best, best)


def retreat_problem(points_xy, grid, footprint, start, goal, margin_m=0.05, step_m=0.05):
    """Why a straight retreat from ``start`` to ``goal`` (map (x, y, yaw), heading kept) is not
    shown safe, or None. Every swept pose keeps ``margin_m`` to blocked costmap cells and to the
    live ``points_xy`` (map returns); a return already nearer than the margin at the start
    (the robot touching it) must only get farther."""
    blocked = blocked_cells(grid)
    dx, dy = goal[0] - start[0], goal[1] - start[1]
    steps = max(1, int(math.ceil(math.hypot(dx, dy) / step_m)))
    px, py = (np.asarray(points_xy[0], float), np.asarray(points_xy[1], float)) if len(points_xy[0]) \
        else (np.zeros(0), np.zeros(0))
    first = None
    mapped0 = _footprint_clearance(grid, blocked, footprint, start)
    for k in range(steps + 1):
        pose = (start[0] + dx * k / steps, start[1] + dy * k / steps, start[2])
        mapped = _footprint_clearance(grid, blocked, footprint, pose) if k else mapped0
        if k and mapped < min(margin_m, mapped0 - 1e-3):
            return f'the retreat footprint would pass within {margin_m:.2f} m of a mapped obstacle'
        if px.size:
            d = signed_distance(px, py, rotated_footprint_vertices(footprint, *pose))
            if first is None:
                first = d
                continue
            touching = first < margin_m
            if (d[~touching] < margin_m).any():
                return f'a live LiDAR return lies within {margin_m:.2f} m of the retreat'
            if (d[touching] < first[touching] - 1e-3).any():
                return 'the retreat would move toward a return the robot is touching'
    return None


def heading_error(robot_yaw, heading):
    return abs(normalize_angle(robot_yaw - heading))


def crossing_route(passage, start, step=0.05):
    """The crossing as poses every ``step``: from ``start`` (x, y, the robot's actual heading)
    into the centreline points still ahead of it, turning to the release heading on the way in,
    then along them at that heading to the release pose."""
    yaw = passage.release[2]
    ux, uy = math.cos(passage.heading), math.sin(passage.heading)
    along = lambda p: (p[0] - start[0]) * ux + (p[1] - start[1]) * uy
    points = [tuple(start[:2])] + [p for p in passage.centreline if along(p) > step / 2] + \
        [passage.release[:2]]
    route = []
    for a, b in zip(points, points[1:]):
        route += _segment(a, b, yaw, step)[:-1]
    route.append((passage.release[0], passage.release[1], yaw))
    if len(start) > 2:
        # The turn from the actual heading is finished within the first TURN_WITHIN_M of the
        # way in, before the footprint reaches the passage (live_crossing checks it, and the
        # turn in place, against the scans).
        into = max(1, min(len(_segment(points[0], points[1], yaw, step)) - 1, int(round(TURN_WITHIN_M / step))))
        turn = normalize_angle(yaw - start[2])
        route[:into] = [(x, y, normalize_angle(start[2] + turn * k / into)) for k, (x, y, _) in
                        enumerate(route[:into])]
    return route


def live_crossing(route, points_xy, grid, footprint, margin_m, max_shift_m=0.10, shift_step_m=0.01,
                  turns_rad=(0.0, 0.0175, -0.0175, 0.035, -0.035)):
    """(route, least, problem): the crossing turned about its start by one of ``turns_rad``
    (chassis heading with it) and moved across by up to ``max_shift_m``, whichever gives the
    footprint the most clearance to the live LiDAR returns (map points) over every pose; the
    start stays where the robot stands.

    ``route[0]`` is the robot's actual pose: its footprint there and turning in place to the
    crossing heading are checked as well.

    The costmap's walls and the passage axis are where SLAM put them (2026-11-21: 0.06 m
    beside the real jambs of a 1.0 m doorway; replaying the recorded scans, 1 deg of heading
    moved the result by 0.03-0.05 m), so only the returns show the jambs where they are
    relative to the robot. The chosen route must keep ``margin_m`` to every return at every
    pose, the start included, and must not overlap a lethal or unknown costmap cell (what the
    scanners cannot see from here); else ``problem`` says why and the passage is not entered."""
    px, py = np.asarray(points_xy[0], float), np.asarray(points_xy[1], float)
    lethal_unknown = blocked_cells(grid)
    radius = max(math.hypot(x, y) for x, y in footprint) + margin_m

    def live(pose):
        near = np.hypot(px - pose[0], py - pose[1]) <= radius
        if not near.any():
            return math.inf
        return float(points_to_polygon_distance(px[near], py[near],
                                                rotated_footprint_vertices(footprint, *pose)).min())

    sx, sy = route[0][0], route[0][1]
    # The robot as it stands, and turning in place from its heading to the crossing heading
    # (the controller may turn before it moves): both must keep the margin, unshifted.
    turn = normalize_angle(route[-1][2] - route[0][2])
    steps = max(1, int(math.ceil(abs(turn) / 0.05)))
    in_place = [(sx, sy, normalize_angle(route[0][2] + turn * k / steps)) for k in range(steps + 1)]
    if not all(_footprint_clearance(grid, lethal_unknown, footprint, p) > 0.0 for p in in_place):
        return route, 0.0, 'the turn to the crossing heading where the robot stands overlaps the costmap'
    start = min(live(p) for p in in_place)
    best = None
    for turn in turns_rad:
        c, s = math.cos(turn), math.sin(turn)
        turned = [(sx + c * (x - sx) - s * (y - sy), sy + s * (x - sx) + c * (y - sy), normalize_angle(a + turn))
                  for x, y, a in route[1:]]
        yaw = route[-1][2] + turn
        nx, ny = -math.sin(yaw), math.cos(yaw)
        for shift in sorted(np.arange(-max_shift_m, max_shift_m + shift_step_m / 2, shift_step_m), key=abs):
            moved = [route[0]] + [(x + nx * shift, y + ny * shift, a) for x, y, a in turned]
            least = start
            for pose in moved[1:]:
                least = min(least, live(pose))
                if best is not None and least <= best[1] + 1e-6:
                    break
            if (best is None or least > best[1] + 1e-6) and all(
                    _footprint_clearance(grid, lethal_unknown, footprint, p) > 0.0 for p in moved[1:]):
                best = (moved, least)
    if best is None:
        return route, start, 'every crossing within 0.10 m of the checked line overlaps the costmap'
    if best[1] < margin_m:
        return best[0], best[1], (f'live LiDAR: the swept footprint would pass {best[1]:.3f} m from a '
                                  f'return (needs {margin_m:.2f} m)')
    return best[0], best[1], None
