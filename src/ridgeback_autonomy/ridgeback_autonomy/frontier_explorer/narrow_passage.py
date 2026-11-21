"""Narrow passages on a Nav2 path: where the robot cannot turn, whether it fits aligned, and
the poses that align it before the passage and release it after.

A passage is the stretch of the planned path where the free width across the path, measured
on the Nav2 global costmap, is below what the robot needs to turn on the spot (its
circumscribed diameter plus a margin). The robot fits when the narrowest width leaves the
required margin on each side of the basket-aware footprint's width, and the footprint, held
at the passage heading, keeps that margin to every lethal or unknown cell at each centreline
pose. It aligns at a pose before the passage where it can turn freely and crosses at that
heading to a pose after it; nothing here turns the robot inside the passage.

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


@dataclass(frozen=True)
class PassageLimits:
    margin_m: float = 0.05             # kept to obstacles on each side, aligned and swept
    turn_margin_m: float = 0.10        # added to the circumscribed diameter: room to turn
    probe_m: float = 1.5               # how far across the path the width is measured
    path_step_m: float = 0.05
    standoffs_m: tuple = (0.35, 0.55, 0.75, 1.0)   # beyond the footprint's half length


@dataclass
class Passage:
    width_m: float                     # narrowest free width across the path
    heading: float                     # crossing heading (map), along the passage toward the goal
    entry: tuple                       # first and last centreline points of the narrow stretch
    exit: tuple
    centreline: list
    align: tuple | None = None         # (x, y, yaw) before the passage
    release: tuple | None = None       # (x, y, yaw) after it
    problem: str | None = None         # why it cannot be crossed, or None


def blocked_cells(grid):
    """Lethal or unknown cells of a costmap MapView (unknown may hide an obstacle)."""
    return (grid.data >= LETHAL) | (grid.data < 0)


def _cell_free(grid, blocked, x, y):
    r, c = grid.cell_of(x, y)
    h, w = grid.shape
    return 0 <= r < h and 0 <= c < w and not blocked[r, c]


def _free_run(grid, blocked, x, y, ux, uy, limit, step):
    """Free distance from (x, y) along (ux, uy) before a blocked or off-map cell, up to limit."""
    d = 0.0
    while d < limit:
        if not _cell_free(grid, blocked, x + ux * (d + step), y + uy * (d + step)):
            return d
        d += step
    return limit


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


def find_passage(path_xy, grid, footprint, limits=PassageLimits()):
    """The first narrow passage along ``path_xy`` (map points from the robot to the goal), or
    None. Its ``problem`` says why it cannot be crossed; otherwise ``align`` and ``release``
    are set."""
    from scipy import ndimage
    if len(path_xy) < 2:
        return None
    blocked = blocked_cells(grid)
    pts = resample(path_xy, limits.path_step_m)
    radius = max(math.hypot(x, y) for x, y in footprint)
    turn_width = 2 * radius + limits.turn_margin_m
    # Only a point nearer than half that width to something can lie on a chord that short.
    clearance = ndimage.distance_transform_edt(~blocked) * grid.resolution
    narrow, centres, widths, axes = [], [], [], []
    for x, y in pts:
        r, c = grid.cell_of(x, y)
        h, w = grid.shape
        if not (0 <= r < h and 0 <= c < w) or clearance[r, c] >= turn_width / 2:
            narrow.append(False); centres.append((x, y)); widths.append(math.inf); axes.append(None)
            continue
        width, angle, centre = narrowest_chord(grid, blocked, x, y, limits.probe_m, grid.resolution / 2)
        narrow.append(width < turn_width)
        centres.append(centre); widths.append(width); axes.append(angle)
    if not any(narrow):
        return None
    first = narrow.index(True)
    last = first
    while last + 1 < len(narrow) and narrow[last + 1]:
        last += 1
    line = centres[first:last + 1]
    # The passage runs across its narrowest chord, toward the goal along the path.
    k = min(range(first, last + 1), key=lambda i: widths[i])
    heading = axes[k] + math.pi / 2
    a, b = pts[max(0, first - 4)], pts[min(len(pts) - 1, last + 4)]
    if math.cos(heading) * (b[0] - a[0]) + math.sin(heading) * (b[1] - a[1]) < 0:
        heading += math.pi
    heading = normalize_angle(heading)
    # The crossing line: through the narrowest chord's midpoint along the heading.
    mid = centres[k]
    ux, uy = math.cos(heading), math.sin(heading)
    along = [(p[0] - mid[0]) * ux + (p[1] - mid[1]) * uy for p in line]
    line = [(mid[0] + ux * s, mid[1] + uy * s)
            for s in np.arange(min(along), max(along) + limits.path_step_m / 2, limits.path_step_m)] or [mid]
    passage = Passage(width_m=float(widths[k]), heading=heading,
                      entry=line[0], exit=line[-1], centreline=line)
    across = max(y for _, y in footprint) - min(y for _, y in footprint)
    need = across + 2 * limits.margin_m
    if passage.width_m < need:
        passage.problem = (f'passage {passage.width_m:.2f} m wide; the aligned footprint needs '
                           f'{need:.2f} m ({across:.2f} m + {limits.margin_m:.2f} m each side)')
        return passage
    half_length = max(-min(x for x, _ in footprint), max(x for x, _ in footprint))
    for cx, cy in line:
        if _footprint_clearance(grid, blocked, footprint, (cx, cy, heading)) < limits.margin_m:
            passage.problem = f'the aligned footprint would pass within {limits.margin_m:.2f} m of an obstacle'
            return passage

    def outside(point, sign, turn):
        for standoff in limits.standoffs_m:
            d = half_length + standoff
            x, y = point[0] + sign * ux * d, point[1] + sign * uy * d
            pose = (x, y, heading)
            if not _cell_free(grid, blocked, x, y):
                continue
            if _footprint_clearance(grid, blocked, footprint, pose) < limits.margin_m:
                continue
            if turn and not turn_clear(grid, blocked, footprint, x, y, limits.margin_m):
                continue
            # The straight stretch between this pose and the passage, at the passage heading.
            steps = max(1, int(math.ceil(standoff / limits.path_step_m)))
            if all(_footprint_clearance(grid, blocked, footprint,
                                        (point[0] + sign * ux * (half_length + standoff * k / steps),
                                         point[1] + sign * uy * (half_length + standoff * k / steps),
                                         heading)) >= limits.margin_m for k in range(steps + 1)):
                return pose
        return None

    passage.align = outside(passage.entry, -1.0, True)
    passage.release = outside(passage.exit, +1.0, False)
    if passage.align is None:
        passage.problem = 'no pose before the passage where the robot can turn to align'
    elif passage.release is None:
        passage.problem = 'no clear pose beyond the passage'
    return passage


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
