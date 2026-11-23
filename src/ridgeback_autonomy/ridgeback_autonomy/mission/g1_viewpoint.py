"""A closer view of a detected G1 when the views at hand give no reliable relocalization.

2026-11-21 RoboCup arena: G1 was detected and localized from 3.85 m, beyond the 1.3-3.5 m
relocalization range; the exploration round around G1 found no frontier, and the mission
failed ``g1_relocalization_failed`` although known free space nearer G1 had a clear view.

From the G1 estimate and the bearing it was seen on, a viewpoint puts the camera at one of
``camera_ranges_m`` from G1, facing it, on a bearing near the robot's own. It is used only
when, in the planning grid (the SLAM map plus what the camera saw at robot height near G1):

* the basket-aware footprint there is free;
* the camera's line of sight to G1 is known free (G1's own legs excepted);
* the straight route from the robot is free for the swept footprint and never nearer G1
  than the given gap, or (``straight_only=False``) there is none: then Nav2 plans the way,
  through the mission's shared narrow-passage crossing (2026-11-21: the only free views lay
  beyond a 0.98 m doorway that no straight route reaches).

A straight route is checked against both live scans and driven like the step back,
LiDAR-watched. Nothing here moves the robot or changes what counts as a reliable view.
"""
from dataclasses import dataclass
import math
from types import SimpleNamespace

from ridgeback_autonomy.mission.parking_feasibility import _start_footprint_known
from ridgeback_autonomy.mission.parking_geometry import normalize_angle, rotated_footprint_vertices
from ridgeback_autonomy.mission.parking_planner import footprint_rejection_reason, points_to_polygon_distance


@dataclass(frozen=True)
class ViewpointLimits:
    camera_ranges_m: tuple = (2.5, 2.0, 3.0, 1.5)       # inside the 1.3-3.5 m relocalization range
    bearings_deg: tuple = (0, 15, -15, 30, -30, 45, -45, 60, -60, 90, -90)
    max_step_m: float = 3.0              # a straight step
    max_nav_step_m: float = 6.0          # straight-line distance to a view Nav2 plans the way to
    sight_skip_m: float = 0.35          # last stretch to G1: its own legs are occupied cells


@dataclass
class Viewpoint:
    pose: tuple                         # map (x, y, yaw) of the base
    camera_range_m: float
    route: list | None                  # straight route from the robot, or None: Nav2 plans it
    step_m: float


def straight_route(robot, goal, step_m=0.025, step_rad=0.05):
    dyaw = normalize_angle(goal[2] - robot[2])
    n = max(1, math.ceil(math.hypot(goal[0] - robot[0], goal[1] - robot[1]) / step_m),
            math.ceil(abs(dyaw) / step_rad))
    return [(robot[0] + (goal[0] - robot[0]) * k / n, robot[1] + (goal[1] - robot[1]) * k / n,
             normalize_angle(robot[2] + dyaw * k / n)) for k in range(n + 1)]


def line_of_sight(grid, camera_xy, target_xy, occupied_threshold, skip_m):
    """Whether every cell from the camera to ``skip_m`` short of G1 is known and free."""
    dx, dy = target_xy[0] - camera_xy[0], target_xy[1] - camera_xy[1]
    length = math.hypot(dx, dy) - skip_m
    if length <= 0.0:
        return True
    n = max(1, math.ceil(length / (grid.resolution / 2)))
    total = math.hypot(dx, dy)
    for k in range(n + 1):
        s = length * k / n
        lx, ly = grid.map_to_local([camera_xy[0] + dx / total * s], [camera_xy[1] + dy / total * s])
        col, row = int(lx[0] // grid.resolution), int(ly[0] // grid.resolution)
        if not (0 <= col < grid.width and 0 <= row < grid.height):
            return False
        value = grid.data[row, col]
        if value < 0 or value >= occupied_threshold:
            return False
    return True


def route_problem(grid, route, footprint, occupied_threshold, target_xy, min_gap_m):
    """Why the swept footprint of ``route`` is not free in ``grid`` or comes nearer G1 than
    ``min_gap_m``; None when clear. Unknown cells under the robot's own footprint are allowed."""
    grid = _start_footprint_known(grid, route[0], SimpleNamespace(footprint=footprint))
    for pose in route[1:]:
        polygon = rotated_footprint_vertices(footprint, *pose)
        reason = footprint_rejection_reason(polygon, grid, occupied_threshold)
        if reason is not None:
            return f'route_footprint_{reason} at ({pose[0]:.2f}, {pose[1]:.2f})'
        if points_to_polygon_distance([target_xy[0]], [target_xy[1]], polygon)[0] < min_gap_m:
            return f'route_g1_keepout at ({pose[0]:.2f}, {pose[1]:.2f})'
    return None


def closer_viewpoints(grid, footprint, occupied_threshold, robot, camera_ahead_m, mount_rad, target_xy,
                      min_gap_m, limits=ViewpointLimits(), *, straight_only=True):
    """Viewpoints that pass every check above, by camera range in ``camera_ranges_m`` order
    (2.5 m first, well inside the relocalization range), then the shortest move. ``camera_ahead_m`` and ``mount_rad``: the camera's offset along and its axis from
    the base heading, as the robot's current view shows them."""
    tx, ty = target_xy
    seen_on = math.atan2(robot[1] - ty, robot[0] - tx)
    out = []
    for camera_range in limits.camera_ranges_m:
        for offset in limits.bearings_deg:
            bearing = seen_on + math.radians(offset)
            ux, uy = math.cos(bearing), math.sin(bearing)
            x, y = tx + ux * (camera_range + camera_ahead_m), ty + uy * (camera_range + camera_ahead_m)
            yaw = normalize_angle(math.atan2(-uy, -ux) - mount_rad)
            step = math.hypot(x - robot[0], y - robot[1])
            if step > (limits.max_step_m if straight_only else limits.max_nav_step_m):
                continue
            polygon = rotated_footprint_vertices(footprint, x, y, yaw)
            if footprint_rejection_reason(polygon, grid, occupied_threshold) is not None:
                continue
            if not line_of_sight(grid, (tx + ux * camera_range, ty + uy * camera_range), target_xy,
                                 occupied_threshold, limits.sight_skip_m):
                continue
            route = straight_route(robot, (x, y, yaw))
            if step > limits.max_step_m or \
                    route_problem(grid, route, footprint, occupied_threshold, target_xy, min_gap_m) is not None:
                if straight_only:
                    continue
                route = None
            out.append(Viewpoint((x, y, yaw), camera_range, route, step))
    # Straight routes first, then by camera range (2.5 m first) and the shortest move.
    out.sort(key=lambda v: (v.route is None, limits.camera_ranges_m.index(v.camera_range_m), v.step_m))
    return out
