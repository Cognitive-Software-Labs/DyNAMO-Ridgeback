"""Parking candidate generation around a localized G1, without navigation.

Ported from the original mission manager's parking pipeline (donut occupancy
classification, base pose per free task cell, rotated-footprint rejection,
footprint clearance, approach-relative preference and the tiered ranking).
The geometry itself stays in ``parking_geometry``; this module only adds what
the integration needs around it:

* the target reference is explicit. Only a validated foot midpoint earns the
  small margin; the current generic estimator gets a larger one;
* a conservative G1 keep-out disk, because the occupancy grid alone cannot be
  trusted to contain G1 (toes lie below the LiDAR plane and stationary SLAM
  drift smears the leg imprint);
* freshness checks on target, map and robot pose, since the map frame drifts;
* a 1-degree radial profile of the donut, split where its class changes, for
  visualization only.

The original ranked by Nav2 path length as its fourth tier. Path planning is
deliberately absent here, so that tier is skipped and the deterministic
input-order tie-break follows the clearance tier directly.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Sequence

import numpy as np

from ridgeback_autonomy.mission.parking_geometry import (
    base_pose_from_task_point,
    normalize_angle,
    rotated_footprint_vertices,
    task_point_from_base_pose,
)


ORIGINAL_REACH_MIN_M = 0.30
ORIGINAL_REACH_MAX_M = 0.60
ORIGINAL_TASK_POINT_X_BASE_M = -0.280
ORIGINAL_TASK_POINT_Y_BASE_M = 0.000
ORIGINAL_OCCUPIED_THRESHOLD = 50

FOOT_MIDPOINT_REFERENCE = 'foot_midpoint'
GENERIC_TARGET_REFERENCE = 'generic_target_position'
# Planar envelope of G1's feet and lower legs around the foot midpoint, from the
# static SDF meshes: feet span +-0.104 m along G1's x and reach +-0.156 m
# laterally, so hypot(0.104, 0.156) = 0.19 m covers any G1 heading.
G1_LOWER_BODY_RADIUS_M = 0.19
# Reference uncertainty added on top of the body envelope. A validated foot
# midpoint keeps a small allowance; the generic estimate was measured 2 cm from
# the foot midpoint head-on only, so other viewpoints get a body-depth margin.
REFERENCE_MARGIN_M = {
    FOOT_MIDPOINT_REFERENCE: 0.05,
    GENERIC_TARGET_REFERENCE: 0.10,
}
# Reach ranking with a generated region (approved pre-freeze, 2e08e28): the preferred reach is the
# planning band's near edge and reach ties are resolved at the kinematic study's 5 mm radial step.
NEAR_EDGE_REACH_TIE_M = 0.005
# Distant unsafe cells cannot change the ranking among candidates near G1.
CLEARANCE_CAP_M = 1.0


@dataclass(frozen=True)
class GridSnapshot:
    """An occupancy grid in plain values: row-major ``data`` of shape (height, width)."""

    frame_id: str
    stamp_ns: int
    resolution: float
    width: int
    height: int
    origin_x: float
    origin_y: float
    origin_yaw: float
    data: np.ndarray

    def __post_init__(self) -> None:
        if not math.isfinite(self.resolution) or self.resolution <= 0.0:
            raise ValueError('map resolution must be finite and positive')
        if self.width <= 0 or self.height <= 0:
            raise ValueError('map dimensions must be positive')
        if not all(math.isfinite(v) for v in (self.origin_x, self.origin_y, self.origin_yaw)):
            raise ValueError('map origin must be finite')
        if self.data.shape != (self.height, self.width):
            raise ValueError('map data shape does not match dimensions')
        if not np.all(np.isfinite(self.data)) or np.any((self.data < -1) | (self.data > 100)):
            raise ValueError('map occupancy must be -1 or within [0, 100]')

    @classmethod
    def from_msg(cls, msg) -> 'GridSnapshot':
        q = msg.info.origin.orientation
        rotation = (q.x, q.y, q.z, q.w)
        norm = math.hypot(*rotation)
        if not all(math.isfinite(v) for v in rotation) or norm < 1e-9:
            raise ValueError('map origin quaternion must be finite and nonzero')
        x, y, z, w = (v / norm for v in rotation)
        # A 2D grid may be yaw-rotated, but projecting a tilted grid is unsafe.
        if abs(x) > 1e-6 or abs(y) > 1e-6:
            raise ValueError('map origin must describe a planar rotation')
        yaw = math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)
        data = np.asarray(msg.data, dtype=np.int16).reshape(int(msg.info.height), int(msg.info.width))
        return cls(
            frame_id=msg.header.frame_id,
            stamp_ns=int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec),
            resolution=float(msg.info.resolution),
            width=int(msg.info.width),
            height=int(msg.info.height),
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
            origin_yaw=yaw,
            data=data,
        )

    def map_to_local(self, x_m, y_m):
        """Map coordinates -> grid-local metres (original ``_map_to_grid_local``)."""

        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        dx = np.asarray(x_m, dtype=float) - self.origin_x
        dy = np.asarray(y_m, dtype=float) - self.origin_y
        return c * dx + s * dy, -s * dx + c * dy

    def cell_centers(self, cols, rows):
        """Cell centres in map coordinates (original ``_grid_cell_center_to_map``)."""

        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        local_x = (np.asarray(cols, dtype=float) + 0.5) * self.resolution
        local_y = (np.asarray(rows, dtype=float) + 0.5) * self.resolution
        return self.origin_x + c * local_x - s * local_y, self.origin_y + s * local_x + c * local_y


# Outer surface of G1's shins beside its axis, seen by the LiDARs (measured, 2026-11-02). With
# a heading the map's coarser leg cells are replaced by these for the clearance quality score.
G1_LEG_LATERAL_M = 0.21
# Half-widths around G1's right and left, rear and front. Between them lie 15-degree gaps
# (45-30 deg and 135-150 deg from G1's facing direction): positions there are diagonal.
DEFAULT_FACING_SECTORS_RAD = (math.radians(45.0), math.radians(30.0), math.radians(30.0))
# A heading error this large must not move a classified position into another named
# sector (see preference). A planning margin, not an error bound: gated headings were
# within 12.9 deg offline and 4.5 deg live (2026-11-19), and the estimator reports no
# per-estimate uncertainty. With the default sectors it equals the gaps between them.
DEFAULT_HEADING_MARGIN_RAD = math.radians(15.0)
# With a heading, each position is labelled by G1's sector: right, left, front, rear, or
# other (diagonal or ambiguous). The labels say where the robot parks; ``DirectionRanking``
# says in which order they are checked.
G1_CLASSES = ('g1_right', 'g1_left', 'g1_front', 'g1_rear', 'g1_other')
# Without one: beside, in front of and behind the approach direction.
APPROACH_CLASSES = ('approach_side', 'approach_front', 'approach_back')
PREFERENCE_RANKS = len(G1_CLASSES)
# Direction groups a ranking orders. G1's right and left are one group: G1 and the
# kinematic study are left/right symmetric (2026-12-10: no resolvable difference), so
# neither side outranks the other unless an operator opts in (side preference).
DIRECTION_GROUPS = {'lateral': ('g1_right', 'g1_left'), 'front': ('g1_front',),
                    'rear': ('g1_rear',), 'other': ('g1_other',)}
SIDES = ('right', 'left')


@dataclass(frozen=True)
class DirectionRanking:
    """Order in which G1-relative directions are checked; never a validity decision.

    ``tiers``: the direction groups from best to worst; groups in one tier are equal.
    The default is the order the kinematic study gives for an upright G1 releasing
    0.05-0.10 m above the redesigned basket floor (lateral, then the diagonal gaps, then
    front and rear equal); regenerate it when the torso mode and release height are
    decided. ``side_preference_enabled`` with ``preferred_side`` checks the preferred
    lateral side before the other one *within the lateral tier only*: it never moves a
    position into or out of the valid set, never outranks a better tier, never makes the
    mission explore for the preferred side, and the other side is used when the
    preferred one has no safe route.
    """

    tiers: tuple[tuple[str, ...], ...] = (('lateral',), ('other',), ('front', 'rear'))
    side_preference_enabled: bool = False
    preferred_side: str = 'right'

    def __post_init__(self):
        flat = [g for tier in self.tiers for g in tier]
        if any(not tier for tier in self.tiers):
            raise ValueError('parking_direction_tiers: empty tier')
        unknown = sorted(set(flat) - set(DIRECTION_GROUPS))
        if unknown:
            raise ValueError(f'parking_direction_tiers: unknown direction {unknown}; '
                             f'use {sorted(DIRECTION_GROUPS)}')
        if len(flat) != len(set(flat)) or set(flat) != set(DIRECTION_GROUPS):
            raise ValueError('parking_direction_tiers must name each of '
                             f'{sorted(DIRECTION_GROUPS)} exactly once')
        if self.preferred_side not in SIDES:
            raise ValueError(f'parking_preferred_side must be one of {SIDES}')

    def tier(self, label: str) -> int:
        """Tier index of a G1-relative label."""
        return next(i for i, tier in enumerate(self.tiers)
                    for g in tier if label in DIRECTION_GROUPS[g])

    def side_rank(self, label: str) -> int:
        """0, or 1 for the non-preferred lateral side when a preference is enabled."""
        if not self.side_preference_enabled or label not in DIRECTION_GROUPS['lateral']:
            return 0
        return 0 if label == f'g1_{self.preferred_side}' else 1

    def class_name(self, label: str) -> str:
        """Name of the checking class a label belongs to, for logs and route_search."""
        if self.side_preference_enabled and label in DIRECTION_GROUPS['lateral']:
            return label
        return '+'.join(f'g1_{g}' for g in self.tiers[self.tier(label)])

    def describe(self) -> str:
        order = ' > '.join(' = '.join(tier) for tier in self.tiers)
        if self.side_preference_enabled:
            return f'{order}; within lateral: {self.preferred_side} first (operator preference)'
        return f'{order}; G1 left and right equal'


def parse_direction_tiers(values) -> tuple[tuple[str, ...], ...]:
    """``['lateral', 'other', 'front,rear']`` -> ``(('lateral',), ('other',), ('front', 'rear'))``."""
    return tuple(tuple(part.strip() for part in str(v).split(',') if part.strip()) for v in values)


DEFAULT_DIRECTION_RANKING = DirectionRanking()
# The order of a7b790e..a08636e (strict right > left > front > rear > other), kept so the
# change can be rolled back by parameters alone.
LEGACY_DIRECTION_RANKING = DirectionRanking(
    tiers=(('lateral',), ('front',), ('rear',), ('other',)),
    side_preference_enabled=True, preferred_side='right')


@dataclass(frozen=True)
class TargetReference:
    """A localized target and what kind of point it is."""

    x: float
    y: float
    frame_id: str
    stamp_ns: int
    reference: str
    is_foot_midpoint: bool
    source: str
    facing_yaw_rad: float | None = None   # the direction G1 faces, when reliably observed
    facing_sectors_rad: tuple[float, float, float] = DEFAULT_FACING_SECTORS_RAD
    heading_margin_rad: float = DEFAULT_HEADING_MARGIN_RAD
    direction_ranking: DirectionRanking = DEFAULT_DIRECTION_RANKING


@dataclass(frozen=True)
class PlacementRegion:
    """Planned placement region generated from the kinematic study (generate_region.py).

    ``bearing_abs_deg``: planned |bearing| span of the task point from G1's front, the same on G1's
    right and left. ``upper_edge``: ((|bearing| deg, max planned reach m), ...) ascending; between
    entries the smaller of the two bracketing values applies (step-wise, conservative). The lower
    edge is not stored: it follows from the keep-out and the footprint, as before.
    """

    bearing_abs_deg: tuple[float, float]
    upper_edge: tuple[tuple[float, float], ...]
    source: str = ''

    def upper_m(self, bearing_abs_deg):
        lo, hi = self.bearing_abs_deg
        if bearing_abs_deg < lo - 1e-6 or bearing_abs_deg > hi + 1e-6:
            return None
        pts = self.upper_edge
        for (b0, r0), (b1, r1) in zip(pts, pts[1:]):
            if b0 - 1e-6 <= bearing_abs_deg <= b1 + 1e-6:
                return min(r0, r1) if b0 < bearing_abs_deg < b1 else (r0 if abs(bearing_abs_deg - b0) <= 1e-6 else r1)
        return pts[0][1] if len(pts) == 1 else None


def load_placement_region(path):
    """(PlacementRegion, task point x, task point y) from a generated region file."""
    import yaml
    doc = yaml.safe_load(open(path))
    if doc.get('schema') not in ('ridgeback_placement_region/1', 'ridgeback_placement_region/2'):
        raise ValueError(f'{path}: not a ridgeback_placement_region/1 or /2 file')
    if (doc.get('planned') or {}).get('status', '').startswith('EMPTY'):
        raise ValueError(f'{path}: the planned region is empty ({doc["planned"]["status"]})')
    planned = doc['planned']
    edge = tuple((float(b), float(r)) for b, r in planned['upper_edge_by_bearing_m'])
    if any(b1 <= b0 for (b0, _), (b1, _) in zip(edge, edge[1:])):
        raise ValueError(f'{path}: upper_edge_by_bearing_m must be ascending in bearing')
    region = PlacementRegion(tuple(float(v) for v in planned['bearing_abs_deg']), edge, str(path))
    return region, float(doc['task_point_x_base_m']), float(doc.get('task_point_y_base_m', 0.0))


@dataclass(frozen=True)
class PlannerConfig:
    footprint: tuple[tuple[float, float], ...]
    reach_min_m: float = ORIGINAL_REACH_MIN_M
    reach_max_m: float = ORIGINAL_REACH_MAX_M
    task_point_x_base_m: float = ORIGINAL_TASK_POINT_X_BASE_M
    task_point_y_base_m: float = ORIGINAL_TASK_POINT_Y_BASE_M
    occupied_threshold: int = ORIGINAL_OCCUPIED_THRESHOLD
    g1_lower_body_radius_m: float = G1_LOWER_BODY_RADIUS_M
    clearance_cap_m: float = CLEARANCE_CAP_M
    # C11 (development, pending the basket decision): 'grid' = task points at occupancy-cell centres
    # (a08636e); 'polar' = task points on arcs about G1 at one-cell arc steps, radii from the lowest
    # keep-out-admissible distance to reach_max_m - reach_allowance_m at <= one-cell steps. Same checks.
    candidate_generator: str = 'grid'
    # Planned reach is capped at reach_max_m - reach_allowance_m so the actual
    # reach stays inside the band after final-pose and target-reference error.
    reach_allowance_m: float = 0.0
    # Clearance a valid pose keeps to occupied map cells (G1's legs included): the live
    # LiDAR clearance margin plus the final-pose tolerance, so a pose the parking legs'
    # LiDAR check would veto on arrival is not planned. 0 disables it.
    min_obstacle_clearance_m: float = 0.0
    # Validation stage: the generated placement region (bearing-dependent upper edge, admitted
    # bearings). None keeps the annulus reach_min_m .. reach_max_m - reach_allowance_m.
    region: PlacementRegion | None = None


@dataclass
class CandidateDecision:
    task_x: float
    task_y: float
    base_x: float
    base_y: float
    yaw: float
    status: str           # valid | collision | rejected | selected (original semantics)
    reason: str
    reach_m: float
    reach_error_m: float | None = None
    clearance_m: float | None = None
    preference_label: str | None = None
    path_status: str = 'unchecked'
    path_reason: str | None = None
    path_length_m: float | None = None


@dataclass
class ParkingPlan:
    ok: bool
    failure_reason: str | None
    target: TargetReference
    keepout_radius_m: float
    free_cells: list[tuple[float, float]] = field(default_factory=list)
    occupied_cells: list[tuple[float, float]] = field(default_factory=list)
    unknown_cells: list[tuple[float, float]] = field(default_factory=list)
    candidates: list[CandidateDecision] = field(default_factory=list)
    selected: CandidateDecision | None = None
    radial_rays: list[tuple[float, str]] = field(default_factory=list)
    resolution_m: float = 0.0
    # Reach tie tolerance of the ranking (one map cell; NEAR_EDGE_REACH_TIE_M with a region).
    reach_tie_m: float | None = None
    # The planning band's near edge with a region (diagnostics and visualization); None otherwise.
    near_edge_m: float | None = None
    selected_path: object | None = None
    paths_checked: int = 0

    def counts(self) -> dict:
        by_reason: dict[str, int] = {}
        for c in self.candidates:
            by_reason[c.reason] = by_reason.get(c.reason, 0) + 1
        return {
            'donut_free': len(self.free_cells), 'donut_occupied': len(self.occupied_cells),
            'donut_unknown': len(self.unknown_cells), 'candidates': len(self.candidates),
            'valid': sum(c.status in ('valid', 'selected') for c in self.candidates),
            'by_reason': by_reason,
            'paths_checked': self.paths_checked,
            'path_valid': sum(c.path_status == 'valid' for c in self.candidates),
            'path_rejected': sum(c.path_status == 'rejected' for c in self.candidates),
        }


def keepout_radius_m(target: TargetReference, config: PlannerConfig) -> float:
    """Body envelope plus a reference-dependent margin; unknown references get the largest."""

    reference = (FOOT_MIDPOINT_REFERENCE
                 if target.is_foot_midpoint and target.reference == FOOT_MIDPOINT_REFERENCE
                 else GENERIC_TARGET_REFERENCE)
    margin = REFERENCE_MARGIN_M.get(reference, max(REFERENCE_MARGIN_M.values()))
    return config.g1_lower_body_radius_m + margin


def validate_inputs(
    target: TargetReference | None,
    grid: GridSnapshot | None,
    robot_pose: tuple[float, float, float, int] | None,
    *,
    now_ns: int,
    map_frame: str,
    max_target_age_s: float,
    max_map_age_s: float,
    max_pose_age_s: float,
    clock_skew_s: float = 0.0,
) -> list[str]:
    """Reasons the inputs are unusable; empty when planning may proceed.

    ``clock_skew_s`` tolerates sources stamped slightly ahead of this node's clock.
    """

    future_ns = now_ns + int(clock_skew_s * 1e9)
    reasons = []
    if target is None:
        reasons.append('target_unavailable')
    else:
        if target.frame_id != map_frame:
            reasons.append(f'target_frame_{target.frame_id}')
        if not all(math.isfinite(v) for v in (target.x, target.y)):
            reasons.append('target_nonfinite')
        if (now_ns - target.stamp_ns) * 1e-9 > max_target_age_s:
            reasons.append('target_stale')
        if target.stamp_ns > future_ns:
            reasons.append('target_from_future')
    if grid is None:
        reasons.append('map_unavailable')
    else:
        if grid.frame_id != map_frame:
            reasons.append(f'map_frame_{grid.frame_id}')
        if grid.resolution <= 0.0 or grid.width <= 0 or grid.height <= 0:
            reasons.append('map_empty')
        if (now_ns - grid.stamp_ns) * 1e-9 > max_map_age_s:
            reasons.append('map_stale')
        if grid.stamp_ns > future_ns:
            reasons.append('map_from_future')
    if robot_pose is None:
        reasons.append('robot_pose_unavailable')
    else:
        if not all(math.isfinite(v) for v in robot_pose[:3]):
            reasons.append('robot_pose_nonfinite')
        if (now_ns - robot_pose[3]) * 1e-9 > max_pose_age_s:
            reasons.append('robot_pose_stale')
        if robot_pose[3] > future_ns:
            reasons.append('robot_pose_from_future')
    return reasons


def points_in_polygon(px, py, polygon: Sequence[tuple[float, float]]):
    """Vectorized ``_point_in_polygon`` (ray casting; points on an edge count as inside)."""

    px, py = np.asarray(px, dtype=float), np.asarray(py, dtype=float)
    inside = np.zeros(px.shape, dtype=bool)
    on_edge = np.zeros(px.shape, dtype=bool)
    prev = polygon[-1]
    for cur in polygon:
        ex, ey = cur[0] - prev[0], cur[1] - prev[1]
        cross = (py - prev[1]) * ex - (px - prev[0]) * ey
        dot = (px - prev[0]) * ex + (py - prev[1]) * ey
        on_edge |= (np.abs(cross) <= 1e-9) & (dot >= 0.0) & (dot <= ex * ex + ey * ey)
        straddle = (cur[1] > py) != (prev[1] > py)
        with np.errstate(divide='ignore', invalid='ignore'):
            ix = (prev[0] - cur[0]) * (py - cur[1]) / (prev[1] - cur[1]) + cur[0]
        inside ^= straddle & (px < ix)
        prev = cur
    return inside | on_edge


def points_to_polygon_distance(px, py, polygon: Sequence[tuple[float, float]]):
    """Vectorized ``_point_to_polygon_distance_m``: zero inside, edge distance outside."""

    px, py = np.asarray(px, dtype=float), np.asarray(py, dtype=float)
    best = np.full(px.shape, np.inf)
    prev = polygon[-1]
    for cur in polygon:
        sx, sy = cur[0] - prev[0], cur[1] - prev[1]
        length2 = sx * sx + sy * sy
        if length2 == 0.0:
            d = np.hypot(px - prev[0], py - prev[1])
        else:
            t = np.clip(((px - prev[0]) * sx + (py - prev[1]) * sy) / length2, 0.0, 1.0)
            d = np.hypot(px - (prev[0] + t * sx), py - (prev[1] + t * sy))
        best = np.minimum(best, d)
        prev = cur
    return np.where(points_in_polygon(px, py, polygon), 0.0, best)


def footprint_rejection_reason(
    polygon: Sequence[tuple[float, float]],
    grid: GridSnapshot,
    occupied_threshold: int,
) -> str | None:
    """Original ``_rotated_footprint_rejection_reason``: occupied > unknown > other > ok."""

    if len(polygon) < 3:
        return 'other'
    lx, ly = grid.map_to_local([p[0] for p in polygon], [p[1] for p in polygon])
    if np.any(lx < 0.0) or np.any(ly < 0.0) or np.any(lx >= grid.width * grid.resolution) \
            or np.any(ly >= grid.height * grid.resolution):
        return 'out_of_bounds'
    res = grid.resolution
    c0 = max(0, int(math.floor(lx.min() / res)) - 1)
    c1 = min(grid.width - 1, int(math.ceil(lx.max() / res)) + 1)
    r0 = max(0, int(math.floor(ly.min() / res)) - 1)
    r1 = min(grid.height - 1, int(math.ceil(ly.max() / res)) + 1)
    window = grid.data[r0:r1 + 1, c0:c1 + 1]
    # Only non-free cells can reject a pose; most windows have few, which keeps planning
    # short of the odometry age that would restart motion settlement.
    rows, cols = np.nonzero((window >= occupied_threshold) | (window < 0))
    if not rows.size:
        return None
    cx, cy = grid.cell_centers(cols + c0, rows + r0)
    touching = points_to_polygon_distance(cx, cy, polygon) <= math.sqrt(2.0) * res * 0.5
    values = window[rows[touching], cols[touching]]
    if np.any(values >= occupied_threshold):
        return 'occupied'
    if np.any(values == -1):
        return 'unknown'
    if np.any(values < 0):
        return 'other'
    return None


def footprint_clearance_m(
    polygon: Sequence[tuple[float, float]],
    grid: GridSnapshot,
    unsafe_xy: tuple[np.ndarray, np.ndarray],
    cap_m: float,
) -> float:
    """Original ``_rotated_footprint_clearance_m``, capped at ``cap_m``."""

    lx, ly = grid.map_to_local([p[0] for p in polygon], [p[1] for p in polygon])
    boundary = max(0.0, min(lx.min(), ly.min(), grid.width * grid.resolution - lx.max(),
                            grid.height * grid.resolution - ly.max()))
    clearance = min(boundary, cap_m)
    if unsafe_xy[0].size:
        d = points_to_polygon_distance(unsafe_xy[0], unsafe_xy[1], polygon)
        clearance = min(clearance, max(0.0, float(d.min()) - math.sqrt(2.0) * grid.resolution * 0.5))
    return clearance


def preference(
    task_x: float,
    task_y: float,
    target: TargetReference,
    approach_pose: tuple[float, float, float] | None,
) -> tuple[int, str]:
    """Preference class of a pose: only an order of checking, never a validity decision.

    With a reliable G1 heading, by the bearing of the task point (the basket's
    interaction point) from G1 relative to that heading, positive to G1's left as seen
    standing at G1 facing that way. Labels (``G1_CLASSES``): G1's right (90 deg to its
    right, +-side half), its left, its front (0 deg, +-front half), its rear (180 deg,
    +-rear half), and ``g1_other``: diagonal positions between those sectors, and
    positions whose sector a heading error of ``heading_margin_rad`` could change into
    another named sector (never labelled as a side). The returned rank is the label's
    tier in ``target.direction_ranking``: G1's right and left share a tier. An enabled
    side preference is not part of this rank (see ``ranking_key``), so it never makes
    the mission explore for the preferred side.

    Without a heading, the original ``_parking_candidate_preference``: side, front,
    back of the approach (``APPROACH_CLASSES``), never G1's right or left.
    """

    task_angle = math.atan2(task_y - target.y, task_x - target.x)
    if target.facing_yaw_rad is not None:
        relative = normalize_angle(task_angle - target.facing_yaw_rad)
        nominal = _g1_sector(relative, target.facing_sectors_rad)
        margin = target.heading_margin_rad
        if nominal is not None and margin > 0.0:
            # Conservative: the bearing under any heading error smaller than the margin
            # (sampled at most one degree apart) must stay in this sector or the gaps
            # beside it.
            span = margin - 1e-6
            steps = max(2, math.ceil(2.0 * span / math.radians(1.0)) + 1)
            for k in range(steps):
                other = _g1_sector(relative - span + 2.0 * span * k / (steps - 1),
                                   target.facing_sectors_rad)
                if other is not None and other != nominal:
                    nominal = None
                    break
        label = nominal or 'g1_other'
        return target.direction_ranking.tier(label), label
    if approach_pose is None or math.hypot(approach_pose[0] - target.x,
                                           approach_pose[1] - target.y) < 0.10:
        return 1, 'front'
    reference_yaw = math.atan2(approach_pose[1] - target.y, approach_pose[0] - target.x)
    relative = normalize_angle(task_angle - reference_yaw)
    side_error = abs(abs(relative) - math.pi / 2.0)
    front_error = abs(relative)
    back_error = abs(abs(relative) - math.pi)
    if side_error <= front_error and side_error <= back_error:
        return 0, 'approach_side'
    if front_error <= back_error:
        return 1, 'approach_front'
    return 2, 'approach_back'


def ranking_key(
    task_x: float,
    task_y: float,
    target: TargetReference,
    approach_pose: tuple[float, float, float] | None,
) -> tuple[tuple[int, int], str, str]:
    """Checking order of a pose: ``((tier, side_rank), class name, label)``.

    ``side_rank`` is 1 only for the non-preferred lateral side with a side preference
    enabled, so the preferred side is checked first *inside* the lateral tier. Without
    a G1 heading there is no left or right of G1 and no preference applies.
    """

    rank, label = preference(task_x, task_y, target, approach_pose)
    if target.facing_yaw_rad is None:
        return (rank, 0), label, label
    ranking = target.direction_ranking
    return (rank, ranking.side_rank(label)), ranking.class_name(label), label


def _g1_sector(relative, sectors):
    """The named sector of a bearing relative to G1's heading, or None in a gap."""
    side_half, rear_half, front_half = sectors
    relative = normalize_angle(relative)
    if abs(abs(relative) - math.pi / 2.0) <= side_half:
        return 'g1_left' if relative > 0.0 else 'g1_right'
    if abs(relative) >= math.pi - rear_half:
        return 'g1_rear'
    if abs(relative) <= front_half:
        return 'g1_front'
    return None


# A ray takes the first class any of its positions has. Uncertainty wins over a
# definite "blocked" or "invalid": an unmapped position might still be valid.
RAY_PRIORITY = ('valid', 'unknown', 'occupied', 'pose_invalid')


def pose_geometry_passes(reach_m, config: PlannerConfig, keepout_m: float):
    """Whether poses with their task point ``reach_m`` from G1 pass plan_parking's G1
    keep-out and reach budget (element-wise for arrays).

    The base +x axis points from G1 through the task point, so G1 always lies at
    ``(task_point_x_base_m - reach, task_point_y_base_m)`` in the base frame: both
    checks depend only on the reach.
    """
    reach = np.asarray(reach_m, dtype=float)
    gap = points_to_polygon_distance(config.task_point_x_base_m - reach,
                                     np.full(reach.shape, config.task_point_y_base_m),
                                     config.footprint)
    return (gap >= keepout_m) & (reach <= config.reach_max_m - config.reach_allowance_m)


def undecided_parking_positions(grid: GridSnapshot, target: TargetReference,
                                config: PlannerConfig) -> int:
    """Donut positions that keep-out and reach allow, but unknown space leaves undecided.

    Uses plan_parking's cell rule and checks: an unknown task cell, or a free one whose
    parked footprint it would reject as unknown or outside the map. Occupied task cells
    and footprints that touch an obstacle are decided, so they do not count. With a
    known G1 heading, only positions ranked at least as high as the best valid one
    count: an unmapped right still counts beside a valid left, and nothing worse is
    worth mapping.
    """

    keepout = keepout_radius_m(target, config)
    rows, cols = np.mgrid[0:grid.height, 0:grid.width]
    cx, cy = grid.cell_centers(cols, rows)
    distance = np.hypot(cx - target.x, cy - target.y)
    values = grid.data
    # Unknown (-1) or free task cells; occupied and other negative values are not candidates.
    cells = ((distance >= config.reach_min_m) & (distance <= config.reach_max_m)
             & ((values == -1) | ((values >= 0) & (values < config.occupied_threshold))))
    cells[cells] = pose_geometry_passes(distance[cells], config, keepout)
    unknown = cells & (values == -1)
    undecided = list(zip(cx[unknown].tolist(), cy[unknown].tolist()))
    valid = []
    free = cells & (values >= 0)
    for task_x, task_y in zip(cx[free].tolist(), cy[free].tolist()):
        base_x, base_y, yaw = base_pose_from_task_point(
            task_x, task_y, target.x, target.y, config.task_point_x_base_m, config.task_point_y_base_m)
        polygon = rotated_footprint_vertices(config.footprint, base_x, base_y, yaw)
        rejection = footprint_rejection_reason(polygon, grid, config.occupied_threshold)
        if rejection in ('unknown', 'out_of_bounds'):
            undecided.append((task_x, task_y))
        elif rejection is None:
            valid.append((task_x, task_y))
    if target.facing_yaw_rad is None:
        return len(undecided)
    rank = lambda point: preference(point[0], point[1], target, None)[0]
    best_valid = min(map(rank, valid), default=PREFERENCE_RANKS)
    return sum(rank(point) <= best_valid for point in undecided)


def radial_profile(grid: GridSnapshot, target: TargetReference, config: PlannerConfig,
                   candidates: Sequence[CandidateDecision] = (),
                   step_deg: float = 1.0) -> list[tuple[float, str]]:
    """One ``(angle, class)`` per ray, from reach_min to reach_max (display only).

    Planner candidates sit at map-cell centres, each with its own bearing, and the reach
    band that keep-out and the budget allow is narrower than a cell. So cells cannot
    judge a direction: a ray is judged at its own poses instead, with the task point on
    the ray, at both ends of that band (and at most one cell apart between them), by
    plan_parking's own checks. A ray is ``valid`` if one of those poses passes, or if a
    valid planner candidate has that bearing, so a selected pose always lies on a green
    ray. Otherwise it takes the first class in ``RAY_PRIORITY`` that its poses have:
    ``unknown`` where the task cell or footprint is unmapped or off the map, ``occupied``
    where an obstacle blocks them, and ``pose_invalid`` when keep-out and reach allow no
    pose at all. This is not Nav2 path feasibility, and candidates are never derived from
    the rays: a green ray may have no cell-centred candidate exactly on it.
    """

    keepout = keepout_radius_m(target, config)
    fine = np.linspace(config.reach_min_m, config.reach_max_m, 301)
    allowed = fine[pose_geometry_passes(fine, config, keepout)]
    count = int(round(360.0 / step_deg))
    angles = [math.radians(k * step_deg) for k in range(count)]
    if not allowed.size:
        return [(angle, 'pose_invalid') for angle in angles]
    reaches = np.linspace(allowed[0], allowed[-1],
                          max(2, math.ceil((allowed[-1] - allowed[0]) / grid.resolution) + 1))
    valid_rays = {round(math.degrees(math.atan2(c.task_y - target.y, c.task_x - target.x))
                        / step_deg) % count
                  for c in candidates if c.status in ('valid', 'selected')}

    def pose_class(task_x, task_y):
        lx, ly = (float(v) for v in grid.map_to_local(task_x, task_y))
        col, row = math.floor(lx / grid.resolution), math.floor(ly / grid.resolution)
        if not (0 <= col < grid.width and 0 <= row < grid.height) or grid.data[row, col] < 0:
            return 'unknown'
        if grid.data[row, col] >= config.occupied_threshold:
            return 'occupied'
        base_x, base_y, yaw = base_pose_from_task_point(
            task_x, task_y, target.x, target.y, config.task_point_x_base_m, config.task_point_y_base_m)
        polygon = rotated_footprint_vertices(config.footprint, base_x, base_y, yaw)
        rejection = footprint_rejection_reason(polygon, grid, config.occupied_threshold)
        return {None: 'valid', 'occupied': 'occupied', 'unknown': 'unknown',
                'out_of_bounds': 'unknown'}.get(rejection, 'pose_invalid')

    rays = []
    for k, angle in enumerate(angles):
        found = {'valid'} if k in valid_rays else set()
        for reach in reaches.tolist():
            if 'valid' in found:
                break
            found.add(pose_class(target.x + reach * math.cos(angle),
                                 target.y + reach * math.sin(angle)))
        rays.append((angle, next(s for s in RAY_PRIORITY if s in found)))
    return rays


def plan_parking(
    grid: GridSnapshot,
    target: TargetReference,
    config: PlannerConfig,
    approach_pose: tuple[float, float, float] | None,
    *,
    rays: bool = True,
) -> ParkingPlan:
    """Generate, check and rank parking candidates exactly in the original order.

    ``rays=False`` leaves the display-only ``radial_rays`` for the caller to compute.
    """

    keepout = keepout_radius_m(target, config)
    plan = ParkingPlan(ok=False, failure_reason=None, target=target, keepout_radius_m=keepout,
                       resolution_m=grid.resolution)
    if config.region is not None:
        plan.near_edge_m = keepout + config.task_point_x_base_m - min(x for x, _ in config.footprint)

    # 1. Donut task cells, row-major like the original loop (this order is the final tie-break).
    rows, cols = np.mgrid[0:grid.height, 0:grid.width]
    cx, cy = grid.cell_centers(cols, rows)
    distance = np.hypot(cx - target.x, cy - target.y)
    in_donut = (distance >= config.reach_min_m) & (distance <= config.reach_max_m)
    values = grid.data
    if config.candidate_generator == 'polar':
        for (px, py), value in polar_task_points(grid, target, config, keepout):
            bucket = (plan.unknown_cells if value == -1 else plan.occupied_cells
                      if value >= config.occupied_threshold else plan.free_cells if value >= 0 else None)
            if bucket is not None:
                bucket.append((px, py))
    elif config.candidate_generator != 'grid':
        raise ValueError(f'unknown candidate_generator {config.candidate_generator!r}')
    else:
        for mask, bucket in (
            (in_donut & (values == -1), plan.unknown_cells),
            (in_donut & (values >= config.occupied_threshold), plan.occupied_cells),
            (in_donut & (values >= 0) & (values < config.occupied_threshold), plan.free_cells),
        ):
            bucket.extend(zip(cx[mask].tolist(), cy[mask].tolist()))
    if not plan.free_cells:
        if rays:
            plan.radial_rays = radial_profile(grid, target, config)
        plan.failure_reason = 'no_free_donut_cells'
        return plan

    # Unsafe cells near G1 for clearance (the original scanned the whole grid).
    near = np.hypot(cx - target.x, cy - target.y) <= (
        config.reach_max_m + abs(config.task_point_x_base_m) + _footprint_radius(config.footprint)
        + config.clearance_cap_m)
    unsafe = near & ((values == -1) | (values >= config.occupied_threshold))
    unsafe_xy = (cx[unsafe], cy[unsafe])
    occupied = near & (values >= config.occupied_threshold)
    occupied_xy = (cx[occupied], cy[occupied])
    if target.facing_yaw_rad is not None:
        # Quality only, never validity: the keep-out is a circle, but G1 is wider than deep.
        left_x = -math.sin(target.facing_yaw_rad) * G1_LEG_LATERAL_M
        left_y = math.cos(target.facing_yaw_rad) * G1_LEG_LATERAL_M
        unsafe_xy = (np.append(unsafe_xy[0], (target.x + left_x, target.x - left_x)),
                     np.append(unsafe_xy[1], (target.y + left_y, target.y - left_y)))

    # 2-4. Base pose per free task cell, footprint occupancy, then G1 keep-out.
    for task_x, task_y in plan.free_cells:
        base_x, base_y, yaw = base_pose_from_task_point(
            task_x, task_y, target.x, target.y,
            config.task_point_x_base_m, config.task_point_y_base_m)
        reach = math.hypot(task_x - target.x, task_y - target.y)
        decision = CandidateDecision(task_x, task_y, base_x, base_y, yaw, 'valid', 'footprint_free', reach)
        check_x, check_y = task_point_from_base_pose(
            base_x, base_y, yaw, config.task_point_x_base_m, config.task_point_y_base_m)
        polygon = rotated_footprint_vertices(config.footprint, base_x, base_y, yaw)
        if abs(check_x - task_x) > 1e-6 or abs(check_y - task_y) > 1e-6:
            decision.status, decision.reason = 'rejected', 'footprint_other'
        else:
            rejection = footprint_rejection_reason(polygon, grid, config.occupied_threshold)
            if rejection is not None:
                decision.status = 'collision' if rejection == 'occupied' else 'rejected'
                decision.reason = f'footprint_{rejection}'
            elif float(points_to_polygon_distance([target.x], [target.y], polygon)[0]) < keepout:
                decision.status, decision.reason = 'collision', 'g1_keepout'
            elif config.region is not None and relative_bearing_deg(task_x, task_y, target) is None:
                decision.status, decision.reason = 'rejected', 'bearing_unknown'
            elif (config.region is not None
                  and config.region.upper_m(relative_bearing_deg(task_x, task_y, target)) is None):
                decision.status, decision.reason = 'rejected', 'bearing_not_admitted'
            elif config.region is not None and reach > config.region.upper_m(
                    relative_bearing_deg(task_x, task_y, target)) + 1e-9:
                decision.status, decision.reason = 'rejected', 'reach_budget'
            elif config.region is None and reach > config.reach_max_m - config.reach_allowance_m:
                decision.status, decision.reason = 'rejected', 'reach_budget'
        if decision.status == 'valid':
            decision.clearance_m = footprint_clearance_m(polygon, grid, unsafe_xy, config.clearance_cap_m)
            # To occupied cell centres: the LiDAR returns that mapped a cell lie around its
            # centre, and SLAM already spreads G1's legs (0.17 m) over cells up to 0.23 m.
            if (config.min_obstacle_clearance_m > 0.0 and occupied_xy[0].size and float(
                    points_to_polygon_distance(occupied_xy[0], occupied_xy[1], polygon).min())
                    < config.min_obstacle_clearance_m):
                decision.status, decision.reason = 'rejected', 'obstacle_clearance'
        plan.candidates.append(decision)
    if rays:
        plan.radial_rays = radial_profile(grid, target, config, plan.candidates)

    valid = [c for c in plan.candidates if c.status == 'valid']
    if not valid:
        plan.failure_reason = 'no_valid_candidate'
        return plan

    # 5. Original tiers: checking class (ranking_key), preferred-reach error within one cell,
    # clearance within one cell, (Nav2 path length: not available), input order.
    preferred_reach = (config.reach_min_m + config.reach_max_m) / 2.0
    plan.reach_tie_m = grid.resolution
    if config.region is not None:
        # Pre-freeze proposal (2026-12-10): with a generated region, prefer the band's NEAR edge (the
        # keep-out-admissible minimum) and resolve reach at the generator's sampling step, not one map
        # cell (the 0.028 m band is narrower than a cell, so the reach tier never acted). Reach is the
        # planned pose's geometry relative to the G1 estimate, not a map measurement. Development data:
        # placement error true - planned = -0.005..+0.084 m (systematic +0.022 m stop-short), so the
        # outward margin is the scarce one; the inward margin to body contact is >= 0.109 m.
        preferred_reach = keepout + config.task_point_x_base_m - min(x for x, _ in config.footprint)
        plan.reach_tie_m = NEAR_EDGE_REACH_TIE_M
    ranked = []
    for c in valid:
        rank, _, c.preference_label = ranking_key(c.task_x, c.task_y, target, approach_pose)
        c.reach_error_m = abs(c.reach_m - preferred_reach)
        ranked.append((rank, c))
    best_rank = min(rank for rank, _ in ranked)
    tier = [c for rank, c in ranked if rank == best_rank]
    best_error = min(c.reach_error_m for c in tier)
    tier = [c for c in tier if c.reach_error_m <= best_error + plan.reach_tie_m]
    best_clearance = max(c.clearance_m for c in tier)
    tier = [c for c in tier if c.clearance_m >= best_clearance - grid.resolution]
    plan.selected = tier[0]
    plan.selected.status = 'selected'
    plan.ok = True
    return plan


def relative_bearing_deg(task_x, task_y, target):
    """|bearing| of a task point from G1's front (deg, 0..180), or None without a heading."""
    if target.facing_yaw_rad is None:
        return None
    return abs(math.degrees(normalize_angle(
        math.atan2(task_y - target.y, task_x - target.x) - target.facing_yaw_rad)))


def polar_task_points(grid, target, config, keepout):
    """((x, y), cell value) for the polar generator: radii from the lowest distance the keep-out
    admits for a radially parked robot (keep-out + rear overhang behind the task point) up to
    reach_max_m - reach_allowance_m, at most one cell apart (both ends included); bearings one
    cell of arc apart at the middle radius, starting at G1's heading when known (map +x otherwise).
    Points outside the grid are skipped. Grid-origin independent by construction."""
    overhang = config.task_point_x_base_m - min(x for x, _ in config.footprint)
    lo = max(config.reach_min_m, keepout + overhang)
    region = config.region
    if region is not None:
        if target.facing_yaw_rad is None:
            return []                       # no bearing can be shown admissible without a heading
        hi = max(r for _, r in region.upper_edge)
    else:
        hi = config.reach_max_m - config.reach_allowance_m
    if hi < lo:
        return []
    radii = np.linspace(lo, hi, max(1, math.ceil((hi - lo) / grid.resolution) + 1)) if hi > lo else [lo]
    mid = (lo + hi) / 2.0
    step = grid.resolution / mid
    if region is not None:
        # The admitted spans on G1's right and left: exactly +-90 deg, both span ends, and evenly
        # spaced bearings between them at most one cell of arc apart (P-0, 2026-12-10: steps of
        # one cell from 90 deg alone never reached the ends of the ~+-12 deg span).
        b_lo, b_hi = (math.radians(v) for v in region.bearing_abs_deg)
        offsets = [0.0]
        for span in (b_hi - math.pi / 2, b_lo - math.pi / 2):        # behind / in front of 90 deg
            n = math.ceil(abs(span) / step - 1e-9) if abs(span) > 1e-9 else 0
            offsets += [span * k / n for k in range(1, n + 1)]
        offsets.sort()
        angles = [target.facing_yaw_rad + side * (math.pi / 2 + o) for side in (1.0, -1.0) for o in offsets]
    else:
        n = max(8, math.ceil(2.0 * math.pi * mid / grid.resolution))
        start = target.facing_yaw_rad or 0.0
        angles = [start + 2.0 * math.pi * k / n for k in range(n)]
    out = []
    for a in angles:
        for r in radii:
            x, y = target.x + r * math.cos(a), target.y + r * math.sin(a)
            col, row = grid.world_to_cell(x, y) if hasattr(grid, 'world_to_cell') else _cell_of(grid, x, y)
            if 0 <= row < grid.height and 0 <= col < grid.width:
                out.append(((x, y), int(grid.data[row, col])))
    return out


def _cell_of(grid, x, y):
    lx, ly = grid.map_to_local([x], [y])
    return int(math.floor(lx[0] / grid.resolution)), int(math.floor(ly[0] / grid.resolution))


def _footprint_radius(footprint: Sequence[tuple[float, float]]) -> float:
    return max(math.hypot(x, y) for x, y in footprint)
