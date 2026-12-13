#!/usr/bin/env python3
"""Mission coordinator: detection, handoff, localization, parking plan and drive.

After physical settlement and localization, the manager evaluates a bounded
set of global paths and stops in ``PARKING_PATH_FEASIBLE`` or a failure state.
With ``parking_navigation_enabled`` (off by default; simulation launch only) it
then completes the original mission: pre-parking pose, final parking pose,
stop and wait, return to the saved start pose. Navigation failures return the
robot to the start pose, as the original mission did. The guarded
``ParkingExecutor`` remains a separate, disabled hardware path.
"""

from __future__ import annotations

from collections import OrderedDict, deque
from copy import deepcopy
from dataclasses import dataclass, replace
from enum import Enum
import json
import math
import os
import threading
import time

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from nav2_msgs.msg import CollisionMonitorState, CostmapFilterInfo
from action_msgs.msg import GoalStatus, GoalStatusArray
from clearpath_platform_msgs.msg import StopStatus
from controller_manager_msgs.srv import ListControllers
from lifecycle_msgs.srv import GetState
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String, Bool
from rclpy.parameter import parameter_value_to_python
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from rviz_2d_overlay_msgs.msg import OverlayText
from visualization_msgs.msg import MarkerArray

from ridgeback_interfaces.msg import TargetDetections, TargetMeasurements
from ridgeback_localization.contracts import (
    MASK_MEASUREMENTS_TOPIC,
    RAW_DETECTIONS_TOPIC,
)
from ridgeback_autonomy.mission.phase_clock import BACKSTOP, STALLED, Deadline, PhaseClock
from ridgeback_autonomy.mission.target_detection import (
    RELOCALIZATION_DETECTION_THRESHOLD,
    TargetDetectionAdapter,
    TargetDetectionCandidate,
)
from ridgeback_autonomy.mission.target_localization import (
    StabilizedTargetPosition,
    TargetAssociation,
    TargetLocalizationAdapter,
)
from ridgeback_autonomy.mission.target_orientation import (
    ABOVE_G1_HEIGHT_M, assess_heading, box_pixels, combined_axis, combined_head, combined_heading,
    depth_metres, depth_to_map_points, estimate_body_axis, G1_BODY_RADIUS_M, head_axis,
    HEAD_WIDE_COLUMNS_FRACTION, head_observation, lowest_visible_height, occupied_cells, overhead_obstacle_points,
    points_above_g1, surface_is_g1, surface_offset_from_head, taller_than_g1, torso_confirmed,
    torso_points, TORSO_HEIGHT_M,
)
from ridgeback_autonomy.mission.parking_planner import (
    GridSnapshot,
    ParkingPlan,
    PlannerConfig,
    TargetReference,
    footprint_rejection_reason,
    load_placement_region,
    keepout_radius_m,
    PREFERENCE_RANKS,
    DirectionRanking,
    parse_direction_tiers,
    ranking_key,
    plan_parking,
    points_to_polygon_distance,
    preference,
    radial_profile,
    undecided_parking_positions,
    validate_inputs,
)
from ridgeback_autonomy.mission.parking_geometry import (  # noqa: F401 (load_nav2_footprint re-exported)
    load_nav2_footprint, normalize_angle, parking_footprint, preparking_pose,
    rotated_footprint_vertices,
)
from ridgeback_autonomy.mission.parking_visualization import (
    clear_markers, legend_overlay, plan_markers,
)
from ridgeback_autonomy.mission.mission_state_diagram import state_diagram_overlay
from ridgeback_autonomy.mission.g1_viewpoint import closer_viewpoints
from ridgeback_localization.core.vehicle_frame import ROBOT_FRONT_OFFSET_M
from ridgeback_autonomy.mission.passage_host import MissionPassageHost
from ridgeback_autonomy.frontier_explorer.passage_navigation import PassageNavigator
from ridgeback_autonomy.mission.motion_settlement import MotionSettlement
from ridgeback_autonomy.mission.parking_clearance import (
    ClearanceLimits, ClearanceResult, clearance_reason, route_deviation, scan_points,
)
from ridgeback_autonomy.mission.parking_feasibility import (
    PlanningSnapshot, RouteCheckCache, _start_footprint_known, candidate_groups, driven_poses,
    path_rejection,
    describe_route_search, path_length, pose_xyyaw, route_search_summary,
    select_path_candidate_explained,
)
from ridgeback_autonomy.mission.parking_execution import (
    ExecutionContext, ExecutionLimits, ExecutionState, ParkingExecutor,
)
from ridgeback_autonomy.mission.parking_safety import (
    ParkingSafetyMonitor, LOCK_TOPICS, MANUAL_TOPICS, COMMAND_TOPICS, keepout_mask,
    target_execution_reason,
)
from ridgeback_autonomy.mission.parking_stage_paths import ParkingStagePaths
from ridgeback_autonomy.mission.parking_nav2_profile import (
    GOAL_CHECKER_PARAMETERS, goal_checker_reason, parking_tree_identity,
)


class MissionState(Enum):
    WAITING_FOR_START_POSE = 'waiting_for_start_pose'
    SEARCH_G1 = 'search_g1'
    STOPPING_EXPLORATION = 'stopping_exploration'
    SETTLING_MOTION = 'settling_motion'
    MOTION_SETTLEMENT_FAILED = 'motion_settlement_failed'
    LOCALIZE_G1 = 'localize_g1'
    G1_LOCALIZED = 'g1_localized'
    EXPLORING_AROUND_G1 = 'exploring_around_g1'
    RETURNING_TO_OBSERVATION = 'returning_to_observation'
    PARKING_CANDIDATES_READY = 'parking_candidates_ready'
    EVALUATING_PARKING_PATHS = 'evaluating_parking_paths'
    PARKING_PATH_FEASIBLE = 'parking_path_feasible'
    PARKING_PLANNING_FAILED = 'parking_planning_failed'
    PARKING_EXECUTION_FAILED = 'parking_execution_failed'
    NAVIGATING_TO_PREPARKING = 'navigating_to_preparking'
    NAVIGATING_TO_PARKING = 'navigating_to_parking'
    PARKED = 'parked'
    RETURNING_TO_START = 'returning_to_start'
    MISSION_COMPLETE = 'mission_complete'
    MISSION_FAILED = 'mission_failed'
    MISSION_CANCELED = 'mission_canceled'


# The two parking legs, monitored live against both LiDARs.
_PARKING_LEGS = (MissionState.NAVIGATING_TO_PREPARKING, MissionState.NAVIGATING_TO_PARKING)

# States in which the manager owns a NavigateToPose goal or a parked stop.
# States that wait for stop evidence; their restarts are logged (rate-limited).
_STOP_EVIDENCE_STATES = frozenset({
    MissionState.SETTLING_MOTION, MissionState.PARKING_CANDIDATES_READY,
    MissionState.EVALUATING_PARKING_PATHS, MissionState.PARKING_PATH_FEASIBLE,
    MissionState.PARKED})
_PARKING_DRIVE_STATES = (
    MissionState.NAVIGATING_TO_PREPARKING,
    MissionState.NAVIGATING_TO_PARKING,
    MissionState.PARKED,
    MissionState.RETURNING_TO_START,
)

# Drift allowed after Nav2 stops inside the observation goal checker (m, rad).
_OBSERVATION_STOP_ALLOWANCE = (0.01, 0.02)

# Localization noise allowed on G1's gap when a step back may not bring the robot nearer G1.
_STEP_BACK_GAP_TOLERANCE_M = 0.02

# Evaluation diagnostics: relative to the node namespace, read only by offline evaluation.
DIAGNOSTICS_TOPIC = 'parking_mission/diagnostics'
# The exact grid each planning round planned on (SLAM map + overhead mask + camera overhead
# points), as published for offline FR-05 checks; identified by the MD5 of its int8 cell bytes.
PLANNING_GRID_TOPIC = 'parking_mission/planning_grid'


def _diag_json(value):
    """JSON fallback for diagnostic records (numpy scalars and arrays, tuples, enums)."""
    if hasattr(value, 'tolist'):
        return value.tolist()
    if isinstance(value, Enum):
        return value.name
    return str(value)


def _diag_route(path):
    """[x, y, yaw] per pose of a nav_msgs Path or of a sequence of (x, y, yaw) poses."""
    poses = getattr(path, 'poses', path)
    out = []
    for p in poses or ():
        if hasattr(p, 'pose'):
            q = p.pose.orientation
            out.append([round(p.pose.position.x, 4), round(p.pose.position.y, 4),
                        round(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), 4)])
        else:
            out.append([round(float(v), 4) for v in tuple(p)[:3]])
    return out

# Longest gap between the explorer's repeated "exploration_complete" reports (s) that still
# counts as one continuous report; it repeats them every 0.5 s while it stays without a goal.
_SEARCH_COMPLETE_GAP_S = 2.0
# P7: a closer-view search blocks the single-threaded executor; scans queued meanwhile are
# only delivered after it. A staleness verdict right after the search is re-judged on later
# ticks, against the same candidates and fresh scans, within these bounds (host clock: this
# is sensor freshness, not mission-phase time).
_CLOSER_VIEW_FRESH_MIN_POLLS = 2
_CLOSER_VIEW_FRESH_MAX_POLLS = 10
_CLOSER_VIEW_STALE_REASONS = ('lidar_stale', 'odometry_stale')
_CLOSER_VIEW_POSE_TOLERANCE = (0.03, 0.03)   # m, rad: the robot stood still meanwhile

# Planning failures that more mapping around G1 can resolve.
# Departure goal beyond the interaction region's requirement (see _departure_offset).
DEPARTURE_GOAL_MARGIN_M = 0.05

_EXPLORABLE_PLANNING_FAILURES = ('no_free_donut_cells', 'no_valid_candidate',
                                 'bounded_search_exhausted', 'route_budget_exhausted')

# Route searches that ended before every ranked pose was checked (deadline or route-check
# budget): no evidence that no pose exists. The mission code each is reported under.
_INCOMPLETE_SEARCH_FAILURES = {'planner_timeout': 'planning_timeout',
                               'route_budget_exhausted': 'route_budget_exhausted'}

# Planning failures that leave the rejected plan on screen.
_DRAWN_PLANNING_FAILURES = _EXPLORABLE_PLANNING_FAILURES

# Parking leg failures worth another attempt in a different direction: what blocked
# this one is specific to it. Sensor, ownership, deadline and setup failures are not.
_RETRYABLE_PARKING_FAILURES = (
    'lidar_clearance: lidar_obstacle_on_route', 'lidar_clearance: lidar_obstacle_in_stopping_path',
    'lidar_clearance: g1_protected_region', 'final_pose_invalid: footprint_',
    'final_pose_invalid: g1_keepout',
    'replanned_route_invalid: ', 'settled_outside_budget: ',
    f'preparking_navigation_failed: status={GoalStatus.STATUS_ABORTED},',
    f'parking_navigation_failed: status={GoalStatus.STATUS_ABORTED},')

# Only these prove that Nav2 has stopped executing a goal and released it.
_TERMINAL_GOAL_STATUSES = (
    GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)


class FailureClass(Enum):
    RECOVERABLE = 'recoverable'
    TERMINAL = 'terminal'
    OPERATOR_CANCELED = 'operator_canceled'


@dataclass(frozen=True)
class MissionIssue:
    classification: FailureClass
    code: str
    reason: str


@dataclass(frozen=True)
class StateTransition:
    previous: MissionState
    current: MissionState
    reason: str
    monotonic_s: float


_ALLOWED_TRANSITIONS = {
    MissionState.WAITING_FOR_START_POSE: {
        MissionState.SEARCH_G1,
        MissionState.MISSION_FAILED,
        MissionState.MISSION_CANCELED,
    },
    MissionState.SEARCH_G1: {
        MissionState.STOPPING_EXPLORATION,
        MissionState.MISSION_FAILED,
        MissionState.MISSION_CANCELED,
    },
    MissionState.STOPPING_EXPLORATION: {
        MissionState.SETTLING_MOTION,
        MissionState.RETURNING_TO_OBSERVATION,
        MissionState.RETURNING_TO_START,
        MissionState.MISSION_FAILED,
        MissionState.MISSION_CANCELED,
    },
    MissionState.SETTLING_MOTION: {
        MissionState.LOCALIZE_G1,
        MissionState.RETURNING_TO_OBSERVATION,
        MissionState.RETURNING_TO_START,
        MissionState.MOTION_SETTLEMENT_FAILED,
        MissionState.MISSION_FAILED,
        MissionState.MISSION_CANCELED,
    },
    MissionState.MOTION_SETTLEMENT_FAILED: set(),
    MissionState.LOCALIZE_G1: {
        MissionState.G1_LOCALIZED,
        MissionState.RETURNING_TO_OBSERVATION,
        MissionState.RETURNING_TO_START,
        MissionState.MISSION_FAILED,
        MissionState.MISSION_CANCELED,
    },
    MissionState.EXPLORING_AROUND_G1: {
        MissionState.STOPPING_EXPLORATION, MissionState.MISSION_CANCELED},
    MissionState.RETURNING_TO_OBSERVATION: {
        MissionState.SETTLING_MOTION, MissionState.RETURNING_TO_START, MissionState.MISSION_FAILED,
        MissionState.MISSION_CANCELED},
    MissionState.G1_LOCALIZED: {
        MissionState.EXPLORING_AROUND_G1,
        MissionState.RETURNING_TO_OBSERVATION,
        MissionState.PARKING_CANDIDATES_READY,
        MissionState.PARKING_PLANNING_FAILED,
        MissionState.RETURNING_TO_START,
        MissionState.MISSION_CANCELED,
    },
    MissionState.PARKING_CANDIDATES_READY: {
        MissionState.EVALUATING_PARKING_PATHS, MissionState.PARKING_PLANNING_FAILED,
        MissionState.MISSION_CANCELED},
    MissionState.EVALUATING_PARKING_PATHS: {
        MissionState.PARKING_PATH_FEASIBLE, MissionState.PARKING_PLANNING_FAILED,
        MissionState.EXPLORING_AROUND_G1, MissionState.RETURNING_TO_START,
        MissionState.MISSION_CANCELED},
    MissionState.PARKING_PATH_FEASIBLE: {
        MissionState.PARKING_PLANNING_FAILED, MissionState.PARKING_EXECUTION_FAILED,
        MissionState.NAVIGATING_TO_PREPARKING, MissionState.MISSION_CANCELED},
    MissionState.PARKING_PLANNING_FAILED: set(),
    MissionState.PARKING_EXECUTION_FAILED: {MissionState.MISSION_CANCELED},
    MissionState.NAVIGATING_TO_PREPARKING: {
        MissionState.NAVIGATING_TO_PARKING, MissionState.RETURNING_TO_OBSERVATION,
        MissionState.RETURNING_TO_START, MissionState.MISSION_CANCELED},
    MissionState.NAVIGATING_TO_PARKING: {
        MissionState.PARKED, MissionState.RETURNING_TO_OBSERVATION,
        MissionState.RETURNING_TO_START, MissionState.MISSION_CANCELED},
    MissionState.PARKED: {MissionState.RETURNING_TO_START, MissionState.MISSION_FAILED,
                          MissionState.MISSION_CANCELED,
                          # C7: a validated corrective move, or a retry after a settled pose
                          # outside the plan's budget
                          MissionState.NAVIGATING_TO_PARKING, MissionState.RETURNING_TO_OBSERVATION},
    MissionState.RETURNING_TO_START: {
        MissionState.MISSION_COMPLETE, MissionState.MISSION_FAILED,
        MissionState.MISSION_CANCELED},
    MissionState.MISSION_COMPLETE: set(),
    MissionState.MISSION_FAILED: set(),
    MissionState.MISSION_CANCELED: set(),
}

_ALLOWED_STATE_NAMES = {state.name: frozenset(target.name for target in targets)
                        for state, targets in _ALLOWED_TRANSITIONS.items()}


# Planning states in which the robot stands still at its view of G1.
_REFRESH_STATES = (
    MissionState.G1_LOCALIZED,
    MissionState.PARKING_CANDIDATES_READY,
    MissionState.EVALUATING_PARKING_PATHS,
    MissionState.PARKING_PATH_FEASIBLE,
)


class MissionManagerNode(Node):
    """Coordinate the safe exploration-to-localization mission prefix."""

    def __init__(
        self,
        *,
        tf_buffer=None,
        pause_client=None,
        compute_path_client=None,
        navigation_client=None,
        goal_checker_client=None,
        resume_client=None,
        monotonic=time.monotonic,
        phase_clock=None,
        parameter_overrides=None,
    ) -> None:
        super().__init__(
            'mission_manager_node',
            parameter_overrides=parameter_overrides,
        )
        self._lock = threading.RLock()
        self._monotonic = monotonic

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_link')
        self.declare_parameter('target_detection_topic', RAW_DETECTIONS_TOPIC)
        self.declare_parameter('target_measurement_topic', MASK_MEASUREMENTS_TOPIC)
        self.declare_parameter('exploration_pause_service', 'mission/pause')
        self.declare_parameter('exploration_status_topic', 'mission/status')
        self.declare_parameter('state_topic', 'parking_mission/state')
        self.declare_parameter('handoff_timeout_s', 10.0)
        self.declare_parameter('target_localization_timeout_s', 5.0)
        # Reporting origin ahead of base_link that the measurement nodes subtracted; the
        # launch passes its one front_offset_m to both (single source of truth).
        self.declare_parameter('target_front_offset_m', ROBOT_FRONT_OFFSET_M)
        # C5: hold a measurement whose exact-stamp map->base transform is not yet available
        # (or whose stamp is ahead of this clock) and retry it until it is stale
        # (max_measurement_age_s); false reproduces the a08636e single lookup.
        self.declare_parameter('target_transform_wait', True)
        # C2: lower edge of the torso band the depth check counts above G1's axis
        # (a08636e: 0.85). Development candidate, Isaac-model derived (target_orientation.py).
        self.declare_parameter('target_torso_min_height_m', 0.93)
        # C3/C4: plan and park only from a verified estimate (position from G1's body axis,
        # and a G1 heading when parking_require_g1_heading). Otherwise the estimate is
        # provisional: at most target_max_reobservations active re-observations (closer
        # view or step back), then a safe refusal. The count is an operator bound on mission
        # time, not a physical requirement.
        self.declare_parameter('target_require_verified_estimate', True)
        self.declare_parameter('target_max_reobservations', 1)
        # No parking direction is admitted whose kinematic feasibility cannot be established:
        # without a reliable G1 heading, G1's sides are unknown. Set false only when the
        # kinematic study admits every bearing for the configured torso mode and basket.
        self.declare_parameter('parking_require_g1_heading', True)
        # C6: Nav2 replans the parking legs continuously (about 19 paths per pre-parking leg
        # in the benchmark), so the checked route is not the driven one. Every replacement
        # path is checked with the selection's own swept-footprint and keep-out check; a
        # failing one cancels the leg (stop first), and the LiDAR check then sweeps the
        # path actually being followed. False reproduces a08636e (checked route only).
        self.declare_parameter('parking_revalidate_replanned_paths', True)
        # C7: after the stop is confirmed, the settled pose is compared with the budget the
        # plan reserved for it (parking_final_xy_tolerance_m, parking_yaw_tolerance_rad: the
        # reach, keep-out and clearance margins assume it). Outside it, at most
        # parking_max_arrival_corrections corrective moves, each only after its straight
        # route passes the planning-map sweep, G1's keep-out and a fresh LiDAR check; else the
        # attempt fails (departure, then a retry or the guarded return). The budget is the
        # plan's assumption, not a physical requirement; the evaluator judges the physics.
        self.declare_parameter('parking_verify_settled_arrival', True)
        # Validation stage (2026-12-10). The generated placement region (bearing-dependent upper
        # edge, admitted bearings, task point; tools: generate_region.py). '' keeps the annulus.
        self.declare_parameter('parking_placement_region_file', '')
        # Candidate generator (C11): the generated region is a band of about 8 mm, far narrower
        # than a 0.05 m map cell, which the cell-centre generator cannot sample (no candidate on a
        # free synthetic map; 44 vs 49 rounds with a valid pose on the recorded grids). 'grid' keeps a08636e.
        self.declare_parameter('parking_candidate_generator', 'polar')
        # The route check also sweeps the headings the controller takes on the pre-parking part of
        # a route: the travel direction, forwards and reversed, +- this (rad). 0.6 rad = 33.9 deg,
        # the largest heading-to-travel-direction angle in the 32 recorded pre-parking legs,
        # rounded outward. 0 keeps the held-yaw model only.
        self.declare_parameter('parking_route_heading_envelope_rad', 0.6)
        # Every parking leg (pre-parking, final, corrective, departure) is driven by Nav2's
        # controller along exactly the path that passed the checks (FollowPath), re-validated
        # against the current pose, the latest map and fresh scans immediately before it is sent.
        # No planner replans it. False keeps NavigateToPose (a08636e; C6 then revalidates replans).
        self.declare_parameter('parking_execute_validated_path', True)
        # A verified estimate also needs the mission's reliable-view rule (head verified, camera
        # g1_reacquire_range_m from G1). Development choice; the range bound is provisional under
        # ideal depth.
        self.declare_parameter('target_verified_requires_reliable_view', True)
        # C13 (supervisor update 2): the task needs a safe departure from the handover and
        # continued autonomous navigation, not a return to an exact pose. The departure leaves
        # G1's interaction region: the robot outline ends at least departure_interaction_radius_m
        # (+ departure_radius_allowance_m) from G1's axis. Radius = largest found horizontal
        # fingertip reach of the Isaac G1 for the P1 torso mode (upright/waist yaw 0.694 m, full
        # waist 0.810 m; basket_study/results/interaction_radius.json). Allowance = the largest
        # measured near-side radial placement error (0.029 m, 31 benchmark parkings, development
        # data). 0 for either keeps the a08636e pre-parking-pose departure.
        self.declare_parameter('departure_interaction_radius_m', 0.694)
        self.declare_parameter('departure_radius_allowance_m', 0.029)
        self.declare_parameter('parking_max_arrival_corrections', 1)
        self.declare_parameter('nav2_plan_topic', 'plan')
        self.declare_parameter('association_history_size', 32)
        self.declare_parameter('control_period_s', 0.2)
        self.declare_parameter('startup_paused', False)
        self._startup_paused = bool(self.get_parameter('startup_paused').value)
        self.declare_parameter('parking_planning_enabled', True)
        self.declare_parameter('map_topic', 'map')
        self.declare_parameter('parking_visualization_topic', 'parking/visualization')
        self.declare_parameter('parking_legend_topic', 'parking/legend')
        self.declare_parameter('state_diagram_topic', 'parking_mission/state_diagram')
        self.declare_parameter(
            'nav2_params_path',
            os.path.join(get_package_share_directory('ridgeback_autonomy'),
                         'config', 'nav2_params.yaml'))
        # Timestamp age and explicit map-to-odom drift are checked separately.
        self.declare_parameter('parking_max_target_age_s', 5.0)
        self.declare_parameter('parking_max_map_age_s', 5.0)
        self.declare_parameter('parking_max_pose_age_s', 1.0)
        self.declare_parameter('parking_input_timeout_s', 10.0)
        # G1-centred mapping with the shared explorer before parking planning.
        self.declare_parameter('g1_exploration_enabled', True)
        # Exploration ends when unknown space leaves no parking position undecided that
        # keep-out and reach allow: its task cell and its whole parked footprint are
        # known. The unknown share of the area out to this radius is only reported.
        self.declare_parameter('g1_coverage_radius_m', 1.4)
        self.declare_parameter('g1_exploration_timeout_s', 240.0)
        # Parking is planned first from the map at hand; exploration resumes only when
        # unknown space leaves poses undecided. While exploring, the donut is refreshed
        # from new maps, and newly valid poses end a round to check their paths, at
        # most this many rounds, each at least the minimum time.
        self.declare_parameter('g1_exploration_max_rounds', 3)
        self.declare_parameter('g1_exploration_min_round_s', 5.0)
        self.declare_parameter('g1_exploration_refresh_s', 2.0)
        # After exploring or a failed attempt, G1 is relocalized by turning toward it in
        # place when it is within this camera range. Closer, the robot first steps straight
        # back to the near end of the range when that pose is free in the map; otherwise,
        # or if that fails, it returns to the observation pose. G1's feet leave the image
        # below about 1.65 m, but the position check uses its head and torso: G1 was
        # localized from 1.35 m (2026-11-09) and not detected at 1.01 m (2026-10-30).
        self.declare_parameter('g1_reacquire_min_range_m', 1.3)
        self.declare_parameter('g1_reacquire_max_range_m', 3.5)
        # One step back from G1 before planning when its heading is unknown from a view
        # whose camera is closer than the trigger range: G1's lower legs are then out of the
        # image (target_orientation's quality gate). The step puts the camera at the target
        # range, at most max_step from where the robot stands; the timeout bounds the move.
        self.declare_parameter('g1_reobservation_enabled', True)
        self.declare_parameter('g1_reobservation_trigger_range_m', 1.5)
        self.declare_parameter('g1_reobservation_camera_range_m', 1.6)
        self.declare_parameter('g1_reobservation_max_step_m', 1.5)
        self.declare_parameter('g1_reobservation_timeout_s', 60.0)
        # No reliable view of a detected G1 at hand (2026-11-21 RoboCup: 3.85 m away): at most
        # this many straight, checked, LiDAR-watched moves to a closer view (g1_viewpoint.py).
        self.declare_parameter('g1_viewpoint_max_moves', 2)
        self.declare_parameter('overhead_obstacles_topic', 'overhead_obstacles')
        self.declare_parameter('g1_exploration_protected_margin_m', 0.15)
        # G1's heading from the depth frames of each stationary localization; it only
        # orders parking candidates. Off, or without a reliable heading, ranking is undirected.
        self.declare_parameter('target_orientation_enabled', True)
        self.declare_parameter('target_depth_topic', 'sensors/camera_0/depth/image')
        self.declare_parameter('target_camera_info_topic', 'sensors/camera_0/color/camera_info')
        self.declare_parameter('target_orientation_frames', 5)
        # Half-widths around G1's right and left, rear and front, relative to its heading.
        self.declare_parameter('parking_side_sector_half_deg', 45.0)
        self.declare_parameter('parking_rear_sector_half_deg', 30.0)
        self.declare_parameter('parking_front_sector_half_deg', 30.0)
        # A position is ranked as a named side only if a heading error smaller than this
        # cannot move it into another named sector (a planning margin, not an error bound).
        self.declare_parameter('parking_heading_margin_deg', 15.0)
        # Order of G1-relative directions, best first; groups joined by ',' are equal.
        # Generated from the kinematic study (torso mode, release height); G1's right and
        # left are always one group ('lateral').
        self.declare_parameter('parking_direction_tiers', ['lateral', 'other', 'front,rear'])
        # Optional operator side preference: checked first within the lateral tier only.
        self.declare_parameter('parking_side_preference_enabled', False)
        self.declare_parameter('parking_preferred_side', 'right')
        # The legs' axis replaces the surface-based G1 position, unless it is this far off.
        self.declare_parameter('target_axis_max_shift_m', 0.25)
        # A localized position is used only when depth shows G1 there (head and torso);
        # false is for tests that model no depth image.
        self.declare_parameter('target_body_check', True)
        # Parking executions in total; a retry excludes the directions that failed.
        self.declare_parameter('parking_max_attempts', 3)
        self.declare_parameter('parking_retry_exclusion_deg', 20.0)
        # Return to the observation pose: G1 was detected from exactly there, and the
        # detector's score varies with the view. A temporary goal checker brings the
        # robot back to that view; the stop is verified before relocalization.
        self.declare_parameter('observation_xy_tolerance_m', 0.03)
        self.declare_parameter('observation_yaw_tolerance_rad', 0.10)
        self.declare_parameter('observation_camera_frame', 'camera_0_color_optical_frame')
        self.declare_parameter('observation_camera_half_view_rad', 0.60)
        # Before the first localization the robot turns its camera toward the confirmed
        # detection when the stop left it this far off the camera axis (an image edge or
        # out of view after the robot's stopping distance).
        self.declare_parameter('first_view_turn_min_deg', 10.0)
        self.declare_parameter('exploration_resume_service', 'mission/resume')
        self.declare_parameter('explorer_status_topic', 'explore/status')
        # The search ends without G1 once the explorer has reported no frontier (its
        # observation turns at the last stop done) continuously for this long.
        self.declare_parameter('search_exhausted_confirm_s', 10.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('odometry_topic', 'platform/odom/filtered')
        self.declare_parameter('motion_linear_limit_mps', 0.005)
        self.declare_parameter('motion_angular_limit_radps', 0.005)
        self.declare_parameter('motion_stable_s', 2.0)
        self.declare_parameter('motion_max_odom_age_s', 0.5)
        self.declare_parameter('motion_settlement_timeout_s', 10.0)
        # Mission-phase deadlines run on simulated time with use_sim_time (phase_clock.py).
        # Host-clock backstops: budget / this factor, and this long without /clock progress.
        self.declare_parameter('mission_phase_min_real_time_factor', 0.1)
        self.declare_parameter('mission_phase_clock_stall_s', 30.0)
        self.declare_parameter('parking_path_timeout_s', 3.0)
        self.declare_parameter('parking_path_batch_timeout_s', 10.0)
        self.declare_parameter('parking_path_candidates_per_class', 6)
        # Routes checked per planning, over all classes; a lower class is reached only
        # after every valid pose of the higher ones was checked.
        self.declare_parameter('parking_path_check_budget', 16)
        self.declare_parameter('parking_max_frame_shift_m', 0.05)
        self.declare_parameter('parking_max_frame_yaw_rad', 0.03)
        self.declare_parameter('parking_execution_enabled', False)
        self.declare_parameter('parking_xy_tolerance_m', 0.08)
        self.declare_parameter('parking_yaw_tolerance_rad', 0.12)
        self.declare_parameter('preparking_offset_m', 0.50)
        self.declare_parameter('parking_navigation_timeout_s', 90.0)
        self.declare_parameter('parking_progress_timeout_s', 20.0)
        # Original mission tail: pre-parking, final pose, wait, return to start.
        self.declare_parameter('parking_navigation_enabled', False)
        self.declare_parameter('parking_wait_s', 5.0)
        self.declare_parameter('return_navigation_timeout_s', 300.0)
        self.declare_parameter('goal_checker_plugin', 'general_goal_checker')
        self.declare_parameter('parking_final_xy_tolerance_m', 0.03)
        self.declare_parameter('parking_target_reach_allowance_m', 0.03)
        # Live LiDAR clearance during the two parking legs (the collision monitor's sources).
        self.declare_parameter('parking_lidar_topics',
                               ['sensors/lidar2d_0/scan', 'sensors/lidar2d_1/scan'])
        self.declare_parameter('parking_lidar_margin_m', 0.05)
        self.declare_parameter('parking_lidar_max_age_s', 0.5)

        self.map_frame = str(self.get_parameter('map_frame').value).strip()
        self.base_frame = str(self.get_parameter('robot_base_frame').value).strip()
        self.detection_topic = str(
            self.get_parameter('target_detection_topic').value
        ).strip()
        self.measurement_topic = str(
            self.get_parameter('target_measurement_topic').value
        ).strip()
        self.pause_service_name = str(
            self.get_parameter('exploration_pause_service').value
        ).strip()
        self.guard_status_topic = str(
            self.get_parameter('exploration_status_topic').value
        ).strip()
        self.state_topic = str(self.get_parameter('state_topic').value).strip()
        self.handoff_timeout_s = float(
            self.get_parameter('handoff_timeout_s').value
        )
        self.localization_timeout_s = float(
            self.get_parameter('target_localization_timeout_s').value
        )
        self.association_history_size = int(
            self.get_parameter('association_history_size').value
        )
        control_period_s = float(self.get_parameter('control_period_s').value)
        if not self.map_frame or not self.base_frame:
            raise ValueError('map_frame and robot_base_frame must be explicit')
        if any(
            not math.isfinite(value) or value <= 0.0
            for value in (
                self.handoff_timeout_s,
                self.localization_timeout_s,
                control_period_s,
            )
        ):
            raise ValueError('mission timeouts and control period must be positive')
        if self.association_history_size < 1:
            raise ValueError('association_history_size must be positive')
        self.parking_planning_enabled = bool(
            self.get_parameter('parking_planning_enabled').value)
        self.parking_max_target_age_s = float(
            self.get_parameter('parking_max_target_age_s').value)
        self.parking_max_map_age_s = float(self.get_parameter('parking_max_map_age_s').value)
        self.parking_max_pose_age_s = float(self.get_parameter('parking_max_pose_age_s').value)
        self.parking_input_timeout_s = float(
            self.get_parameter('parking_input_timeout_s').value)
        if any(not math.isfinite(value) or value <= 0.0 for value in (
            self.parking_max_target_age_s, self.parking_max_map_age_s,
            self.parking_max_pose_age_s, self.parking_input_timeout_s,
        )):
            raise ValueError('parking freshness limits and input timeout must be finite and positive')
        # The final leg stops as soon as it is inside this tolerance, approaching
        # from outside, so the error lengthens the reach; the reference allowance
        # covers the measured 2-4 cm offset of the camera-facing G1 estimate from
        # the true foot midpoint. Both are budgeted out of the 0.60 m reach limit.
        self.final_xy_tolerance_m = float(self.get_parameter('parking_final_xy_tolerance_m').value)
        reference_allowance_m = float(
            self.get_parameter('parking_target_reach_allowance_m').value)
        if not (0.0 < self.final_xy_tolerance_m <= 0.08 and 0.0 <= reference_allowance_m < 0.1):
            raise ValueError('parking final tolerance / reach allowance out of range')
        self.planner_config = PlannerConfig(
            footprint=parking_footprint(
                load_nav2_footprint(str(self.get_parameter('nav2_params_path').value))),
            reach_allowance_m=self.final_xy_tolerance_m + reference_allowance_m)
        region_file = str(self.get_parameter('parking_placement_region_file').value).strip()
        self.placement_region_file = region_file or None
        if region_file:
            region, task_x, task_y = load_placement_region(region_file)
            # The region's upper edge replaces the annulus maximum and its allowances (which are
            # built into the generated edge); the keep-out still sets the lower edge.
            self.planner_config = replace(
                self.planner_config, region=region, task_point_x_base_m=task_x,
                task_point_y_base_m=task_y, reach_max_m=max(r for _, r in region.upper_edge),
                reach_allowance_m=0.0)
        generator = str(self.get_parameter('parking_candidate_generator').value).strip()
        if generator not in ('grid', 'polar'):
            raise ValueError("parking_candidate_generator must be 'grid' or 'polar'")
        self.planner_config = replace(self.planner_config, candidate_generator=generator)
        self.parking_route_heading_envelope_rad = float(
            self.get_parameter('parking_route_heading_envelope_rad').value)
        if not 0.0 <= self.parking_route_heading_envelope_rad <= math.pi / 2:
            raise ValueError('parking_route_heading_envelope_rad must be within [0, pi/2]')
        self.parking_execute_validated_path = bool(self.get_parameter('parking_execute_validated_path').value)
        self.target_verified_requires_reliable_view = bool(
            self.get_parameter('target_verified_requires_reliable_view').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.motion = MotionSettlement(
            *[float(self.get_parameter(n).value) for n in (
                'motion_linear_limit_mps', 'motion_angular_limit_radps',
                'motion_stable_s', 'motion_max_odom_age_s')])
        for name in ('motion_settlement_timeout_s', 'parking_path_timeout_s',
                     'parking_path_batch_timeout_s', 'parking_max_frame_shift_m',
                     'parking_max_frame_yaw_rad'):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
            setattr(self, name, value)
        if any(not math.isfinite(v) or v <= 0 for v in (
            self.motion.linear_limit, self.motion.angular_limit, self.motion.stable_s,
            self.motion.max_age_s)):
            raise ValueError('motion thresholds must be finite and positive')
        self.path_candidates_per_class = int(self.get_parameter('parking_path_candidates_per_class').value)
        if not 1 <= self.path_candidates_per_class <= 12:
            raise ValueError('parking_path_candidates_per_class must be within [1, 12]')
        self.path_check_budget = int(self.get_parameter('parking_path_check_budget').value)
        if not self.path_candidates_per_class <= self.path_check_budget <= 48:
            raise ValueError('parking_path_check_budget must be within '
                             '[parking_path_candidates_per_class, 48]')
        with open(str(self.get_parameter('nav2_params_path').value), encoding='utf-8') as stream:
            nav2_params = yaml.safe_load(stream)
        self.planner_id = nav2_params['planner_server']['ros__parameters']['planner_plugins'][0]
        self.parking_navigation_enabled = bool(
            self.get_parameter('parking_navigation_enabled').value)
        self.goal_checker_plugin = str(self.get_parameter('goal_checker_plugin').value)
        shared_checker = nav2_params['controller_server']['ros__parameters'][self.goal_checker_plugin]
        # Restored after the parking legs so exploration/return keep the shared tuning.
        self._shared_goal_tolerance = (float(shared_checker['xy_goal_tolerance']),
                                       float(shared_checker['yaw_goal_tolerance']))
        for name in ('parking_wait_s', 'return_navigation_timeout_s',
                     'parking_navigation_timeout_s'):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
            setattr(self, name, value)
        self.phase_min_rtf = float(self.get_parameter('mission_phase_min_real_time_factor').value)
        if not 0.0 < self.phase_min_rtf <= 1.0:
            raise ValueError('mission_phase_min_real_time_factor must be within (0, 1]')
        self.phase_stall_s = float(self.get_parameter('mission_phase_clock_stall_s').value)
        if not math.isfinite(self.phase_stall_s) or self.phase_stall_s <= 0.0:
            raise ValueError('mission_phase_clock_stall_s must be finite and positive')
        self._phase_clock = phase_clock if phase_clock is not None else PhaseClock(
            lambda: self.get_clock().now().nanoseconds, self._monotonic,
            simulated=bool(self.get_parameter('use_sim_time').value))
        self._clock_backstops = []
        self.get_logger().info(
            'Mission-phase deadlines on ' + ('simulated time (host backstops: budget / '
            f'{self.phase_min_rtf:g}, {self.phase_stall_s:g} s without /clock progress)'
            if self._phase_clock.simulated else 'the host monotonic clock'))

        self.tf_buffer = tf_buffer if tf_buffer is not None else Buffer(node=self)
        self.tf_listener = (
            None
            if tf_buffer is not None
            # Own node and thread: TF stays current while this node's callbacks
            # run synchronous path checks (process-wide /tf remaps still apply).
            else TransformListener(self.tf_buffer, None, spin_thread=True)
        )
        self.detection_adapter = TargetDetectionAdapter()
        self.target_front_offset_m = float(self.get_parameter('target_front_offset_m').value)
        self.localization_adapter = TargetLocalizationAdapter(
            self.tf_buffer,
            map_frame=self.map_frame,
            base_frame=self.base_frame,
            front_offset_m=self.target_front_offset_m,
            transform_wait=bool(self.get_parameter('target_transform_wait').value),
        )
        # One-sample observations of the localized G1 while the robot stands still for
        # planning: they keep the estimate's stamp fresh, never move it.
        self._refresh_adapter = TargetLocalizationAdapter(
            self.tf_buffer,
            map_frame=self.map_frame,
            base_frame=self.base_frame,
            front_offset_m=self.target_front_offset_m,
        )

        status_qos = QoSProfile(depth=1)
        status_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.state_publisher = self.create_publisher(
            String,
            self.state_topic,
            status_qos,
        )
        # Evaluation diagnostics (parking_mission/diagnostics): one JSON record per event,
        # written for offline evaluation only. Nothing in the mission reads them back, and
        # recording them changes no decision, threshold, goal, command or retry (_diag).
        self.diagnostics_publisher = self.create_publisher(
            String, DIAGNOSTICS_TOPIC, QoSProfile(depth=1000))
        self.planning_grid_publisher = self.create_publisher(
            OccupancyGrid, PLANNING_GRID_TOPIC, QoSProfile(depth=10))
        self._diag_inflight = None
        self._diag_batch_open = None
        self._diag_released_generation = None
        self._diag_seq = 0
        self._diag_round = 0
        self._diag_batch = 0
        self._diag_ids = {}
        self._diag_path_t0 = {}
        self._diag_last_revalidation = None
        self._diag_scan_age_s = None
        self._diag_failed = False
        # Read-only RViz view of the state machine, redrawn when the state changes.
        self.state_diagram_publisher = self.create_publisher(
            OverlayText, str(self.get_parameter('state_diagram_topic').value), status_qos)
        self._state_diagram = self._state_diagram_key = None
        self.detection_subscription = self.create_subscription(
            TargetDetections,
            self.detection_topic,
            self._on_detections,
            10,
        )
        self.measurement_subscription = self.create_subscription(
            TargetMeasurements,
            self.measurement_topic,
            self._on_measurements,
            10,
        )
        self.guard_status_subscription = self.create_subscription(
            String,
            self.guard_status_topic,
            self._on_guard_status,
            status_qos,
        )
        map_qos = QoSProfile(depth=1)
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter('map_topic').value),
            self._on_map,
            map_qos,
        )
        self.parking_revalidate_replanned_paths = bool(
            self.get_parameter('parking_revalidate_replanned_paths').value)
        self._driven_route = None          # C6: the validated Nav2 path being followed
        self.parking_verify_settled_arrival = bool(
            self.get_parameter('parking_verify_settled_arrival').value)
        self.departure_interaction_radius_m = float(self.get_parameter('departure_interaction_radius_m').value)
        self.departure_radius_allowance_m = float(self.get_parameter('departure_radius_allowance_m').value)
        if self.departure_interaction_radius_m < 0.0 or self.departure_radius_allowance_m < 0.0:
            raise ValueError('departure_interaction_radius_m and departure_radius_allowance_m must be >= 0')
        self.parking_max_arrival_corrections = int(
            self.get_parameter('parking_max_arrival_corrections').value)
        if self.parking_max_arrival_corrections < 0:
            raise ValueError('parking_max_arrival_corrections must be non-negative')
        self._arrival_corrections = 0
        self._replans = {}                 # C6: per leg, replacement paths seen/validated/rejected
        self.nav2_plan_subscription = self.create_subscription(
            Path, str(self.get_parameter('nav2_plan_topic').value), self._on_nav2_plan, 10)
        # Simulation evaluation only: the ground-truth-assisted overhead obstacles that Nav2's
        # costmaps also get (RoboCup arena; tools/overhead_obstacle_map.py). Nothing publishes it
        # in any other world.
        self._overhead_mask = None
        self._planning_grid_cache = (None, None, None)
        self.create_subscription(OccupancyGrid, str(self.get_parameter('overhead_obstacles_topic').value),
                                 self._on_overhead_mask, map_qos)
        self.parking_marker_publisher = self.create_publisher(
            MarkerArray,
            str(self.get_parameter('parking_visualization_topic').value),
            status_qos,
        )
        # The colour legend never changes and lives outside the marker clears. It is
        # latched and resent each second: the overlay places a right/bottom-aligned panel
        # from its size, which is unknown when the first message arrives.
        self.parking_legend_publisher = self.create_publisher(
            OverlayText, str(self.get_parameter('parking_legend_topic').value), status_qos)
        self._legend = legend_overlay(self.planner_config)
        self._legend_next_s = 0.0
        self.parking_legend_publisher.publish(self._legend)
        self.pause_client = (
            pause_client
            if pause_client is not None
            else self.create_client(Trigger, self.pause_service_name)
        )
        self.resume_client = (
            resume_client if resume_client is not None else self.create_client(
                Trigger, str(self.get_parameter('exploration_resume_service').value)))
        self.focus_publisher = self.create_publisher(PointStamped, 'explore/focus', status_qos)
        self.g1_exploration_enabled = bool(self.get_parameter('g1_exploration_enabled').value)
        self.g1_coverage_radius_m = float(self.get_parameter('g1_coverage_radius_m').value)
        self.g1_exploration_timeout_s = float(self.get_parameter('g1_exploration_timeout_s').value)
        self.g1_protected_margin_m = float(
            self.get_parameter('g1_exploration_protected_margin_m').value)
        self.g1_exploration_max_rounds = int(self.get_parameter('g1_exploration_max_rounds').value)
        self.g1_exploration_min_round_s = float(
            self.get_parameter('g1_exploration_min_round_s').value)
        self.g1_exploration_refresh_s = float(self.get_parameter('g1_exploration_refresh_s').value)
        self.g1_reacquire_range_m = (
            float(self.get_parameter('g1_reacquire_min_range_m').value),
            float(self.get_parameter('g1_reacquire_max_range_m').value))
        self.g1_reobservation_enabled = bool(self.get_parameter('g1_reobservation_enabled').value)
        for name in ('g1_reobservation_trigger_range_m', 'g1_reobservation_camera_range_m',
                     'g1_reobservation_max_step_m', 'g1_reobservation_timeout_s'):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
            setattr(self, name, value)
        self.g1_viewpoint_max_moves = int(self.get_parameter('g1_viewpoint_max_moves').value)
        self._viewpoint_moves = 0
        self._closer_view_pending = None   # P7: a closer view waiting for fresh scans
        if self.g1_reobservation_camera_range_m < self.g1_reobservation_trigger_range_m:
            raise ValueError('g1_reobservation_camera_range_m must not be below the trigger range')
        self.facing_sectors_rad = tuple(math.radians(float(self.get_parameter(name).value)) for name in (
            'parking_side_sector_half_deg', 'parking_rear_sector_half_deg',
            'parking_front_sector_half_deg'))
        # Post-meeting region F: the kinematic study's no-rotation span decides which bearings count as
        # G1's right/left (lateral tier); wider lateral labels would park where G1 must turn.
        if self.placement_region_file:
            import yaml as _yaml
            half = ((_yaml.safe_load(open(self.placement_region_file)) or {}).get('planned') or {}).get(
                'lateral_sector_half_deg')
            if half and math.radians(float(half)) < self.facing_sectors_rad[0]:
                self.facing_sectors_rad = (math.radians(float(half)),) + self.facing_sectors_rad[1:]
                self.get_logger().info(f'Lateral sector from the placement region: +-{float(half):.1f} deg about '
                                       f'G1\'s sides (no-rotation span of the kinematic study)')
        margin_deg = float(self.get_parameter('parking_heading_margin_deg').value)
        if not 0.0 <= margin_deg <= 45.0:
            raise ValueError('parking_heading_margin_deg must be within [0, 45]')
        self.heading_margin_rad = math.radians(margin_deg)
        self.direction_ranking = DirectionRanking(
            tiers=parse_direction_tiers(self.get_parameter('parking_direction_tiers').value),
            side_preference_enabled=bool(self.get_parameter('parking_side_preference_enabled').value),
            preferred_side=str(self.get_parameter('parking_preferred_side').value).strip().lower())
        self.get_logger().info(f'Parking direction order: {self.direction_ranking.describe()}')
        self.target_axis_max_shift_m = float(self.get_parameter('target_axis_max_shift_m').value)
        torso_min = float(self.get_parameter('target_torso_min_height_m').value)
        if not 0.0 < torso_min < TORSO_HEIGHT_M[1]:
            raise ValueError('target_torso_min_height_m must be within (0, '
                             f'{TORSO_HEIGHT_M[1]})')
        self.target_torso_band_m = (torso_min, TORSO_HEIGHT_M[1])
        self.target_require_verified_estimate = bool(
            self.get_parameter('target_require_verified_estimate').value)
        self.target_max_reobservations = int(self.get_parameter('target_max_reobservations').value)
        if self.target_max_reobservations < 0:
            raise ValueError('target_max_reobservations must be non-negative')
        self.parking_require_g1_heading = bool(self.get_parameter('parking_require_g1_heading').value)
        self._verification_reobservations = 0
        self._target_evidence = None
        self.target_body_check = bool(self.get_parameter('target_body_check').value)
        self.parking_max_attempts = int(self.get_parameter('parking_max_attempts').value)
        self.parking_retry_exclusion_rad = math.radians(
            float(self.get_parameter('parking_retry_exclusion_deg').value))
        self._parking_attempts = 0
        self._failed_bearings = []
        self._failed_labels = []          # preference class of every failed attempt
        self._failed_sides = set()        # classes shown blocked as a whole
        self._last_veto_xy = None
        self._retry_after_stop = False
        # The observation fallback waits for a cancelled turn to be released first.
        self._observation_after_release = False
        self._g1_best_planned_rank = PREFERENCE_RANKS
        self._plan_rays_grid = None
        self.target_heading = None
        self._overhead_points = None
        self._localization_box = None
        self._target_surface_xy = None
        self._route_check = RouteCheckCache()
        self._depth_frames = deque(
            maxlen=int(self.get_parameter('target_orientation_frames').value))
        self._camera_intrinsics = None
        self.target_orientation_enabled = bool(self.get_parameter('target_orientation_enabled').value)
        if self.target_orientation_enabled:
            self.create_subscription(Image, str(self.get_parameter('target_depth_topic').value),
                                     self._on_depth, qos_profile_sensor_data)
            self.create_subscription(CameraInfo,
                                     str(self.get_parameter('target_camera_info_topic').value),
                                     self._on_camera_info, qos_profile_sensor_data)
        self._g1_explored = False
        self._g1_coverage_cache = (None, None, None)
        self._g1_rounds = 0
        self._g1_exploration_closed = False
        self._g1_exploration_elapsed_s = 0.0
        self._g1_preview_map = None
        self._g1_preview_next_s = 0.0
        self._g1_preview_new = 0
        self._g1_planned_cells = set()
        self._observation_pose = None
        # Whether the observation pose's view was reliable: G1 1.3-3.5 m from the camera and
        # its head, not what stands behind it, in the head region (_observe_target_body).
        self._observation_reliable = False
        self._observation_view = (False, None)
        self._last_view = None            # (reliable, camera range m) of the latest verification
        self._view_choice = None          # how the latest relocalization view was chosen
        self._after_stop = None           # what a confirmed stop in RETURNING_TO_OBSERVATION starts
        self._observation_goal = None
        self._observation_fallback = False
        self._observation_check_pending = False
        self.observation_tolerance = (
            float(self.get_parameter('observation_xy_tolerance_m').value),
            float(self.get_parameter('observation_yaw_tolerance_rad').value))
        self.observation_camera_frame = str(self.get_parameter('observation_camera_frame').value)
        self.observation_camera_half_view_rad = float(
            self.get_parameter('observation_camera_half_view_rad').value)
        self.first_view_turn_min_rad = math.radians(
            float(self.get_parameter('first_view_turn_min_deg').value))
        self._confirmed_ray = None
        self._planning_step_back_done = False
        # The step back before planning: its checked straight route (LiDAR-watched while
        # set), the G1 gap it must keep, whether it is stopping after ending early, and
        # what it found (published in the mission state).
        self._step_back_route = None
        self._step_back_g1_gap_m = None
        self._step_back_stopping = False
        self.g1_reobservation = None
        # The departure from G1 (after the parked wait, or after a failed final leg): its
        # checked straight route to the pre-parking pose (LiDAR-watched while set), goal and
        # G1 gap, what follows it, whether it is stopping after ending early, and what came
        # of it (published in the mission state).
        self._departure_route = self._departure_goal = self._departure_g1_gap_m = None
        self._departure_then = None
        self._depart_after_stop = False
        self._departure_stopping = False
        self._departure_wait_deadline_s = None
        self.departure = None
        # After a route search cut short (deadline or budget): the one return home it may
        # start, once stopped, sensors are fresh and Nav2 has planned a route home; its code
        # and what came of it.
        self.search_recovery = None
        self._timeout_return_pending = False
        self._home_route_deadline_s = None
        self._home_route_token = 0
        self._parking_failure_code = 'parking_failed'
        self.target_heading_quality = None
        self._g1_exploration_deadline_s = None
        self._g1_explorer_resumed = False
        self._g1_frontiers_exhausted = False
        self.search_exhausted_confirm_s = float(
            self.get_parameter('search_exhausted_confirm_s').value)
        if not math.isfinite(self.search_exhausted_confirm_s) or self.search_exhausted_confirm_s <= 0:
            raise ValueError('search_exhausted_confirm_s must be finite and positive')
        self._search_complete_since_s = self._search_complete_last_s = None
        self._search_complete_since_phase = None
        self._search_exhausted = None
        self._g1_exploration_started_s = None
        self.g1_exploration_result = None
        self.exploration_status_subscription = self.create_subscription(
            String, str(self.get_parameter('explorer_status_topic').value),
            self._on_exploration_status, 10)
        self.compute_path_client = (compute_path_client if compute_path_client is not None else
                                    ActionClient(self, ComputePathToPose, 'compute_path_to_pose'))
        self.odom_subscription = self.create_subscription(
            Odometry, str(self.get_parameter('odometry_topic').value), self._on_odometry, 10)

        self.state = MissionState.WAITING_FOR_START_POSE
        self.start_pose: PoseStamped | None = None
        self.confirmed_detection: TargetDetectionCandidate | None = None
        self.target_committed = False
        self.target_position: StabilizedTargetPosition | None = None
        self.latest_map: OccupancyGrid | None = None
        self.approach_pose: tuple[float, float, float] | None = None
        self.parking_plan: ParkingPlan | None = None
        self._planning_deadline_s: float | None = None
        self._motion_deadline_s = None
        self._path_generation = 0
        self._path_busy = False
        self._path_handle = None
        self._path_cancel_requested = False
        self._path_request_deadline = None
        self._path_batch_deadline = None
        self._path_groups = []
        self._path_approach = None
        self._path_class = None          # the class whose routes are being checked
        self._path_valid = []
        self._path_queue = []
        self._paths = {}
        self._planning_snapshot = None
        self._target_map_odom = None
        self.last_issue: MissionIssue | None = None
        self.transition_history: list[StateTransition] = []
        self._associations: OrderedDict[int, TargetAssociation] = OrderedDict()

        self._handoff_generation = 0
        self._handoff_deadline_s: float | None = None
        self._pause_request_in_flight = False
        self._pause_response_received = False
        self._pause_service_seen_ready = False
        self._pause_request_failed = False
        self._pause_status_min_sequence = 0
        self._guard_status_sequence = 0
        self._latest_guard_status: dict | None = None
        self._guard_failure_signature: tuple[str, bool] | None = None
        self._guard_failure_count = 0
        self._localization_deadline_s: float | None = None

        # No parameter or topic substitutes for verified platform/ownership
        # interlocks. Their production adapter is deliberately deferred.
        self.execution_safety = None
        self.safety_monitor = ParkingSafetyMonitor()
        self._execution_odometry = None
        self._execution_odom_received_s = None
        self.navigation_client = (navigation_client if navigation_client is not None else
            ActionClient(self, NavigateToPose, 'navigate_to_pose'))
        self.follow_path_client = ActionClient(self, FollowPath, 'follow_path')
        self._validated_legs = []          # per leg: what was re-validated and sent
        self.execution = ParkingExecutor(
            self.navigation_client, self._execution_context, self.planner_config,
            os.path.join(get_package_share_directory('ridgeback_autonomy'),
                         'config', 'parking_navigate_to_pose.xml'),
            enabled=bool(self.get_parameter('parking_execution_enabled').value),
            limits=ExecutionLimits(
                xy_tolerance_m=float(self.get_parameter('parking_xy_tolerance_m').value),
                yaw_tolerance_rad=float(self.get_parameter('parking_yaw_tolerance_rad').value),
                preparking_offset_m=float(self.get_parameter('preparking_offset_m').value),
                navigation_timeout_s=float(self.get_parameter('parking_navigation_timeout_s').value),
                progress_timeout_s=float(self.get_parameter('parking_progress_timeout_s').value),
                settlement_timeout_s=self.motion_settlement_timeout_s,
                max_target_age_s=self.parking_max_target_age_s,
                max_map_age_s=self.parking_max_map_age_s,
                max_pose_age_s=self.parking_max_pose_age_s,
                frame_shift_m=self.parking_max_frame_shift_m,
                frame_yaw_rad=self.parking_max_frame_yaw_rad),
            on_change=self._execution_changed, safety_check=self._execution_safety_check)
        self._parking_bt_identity, _ = parking_tree_identity(self.execution.behavior_tree, self.planner_id)
        self.stage_paths = ParkingStagePaths(self.compute_path_client, self.execution,
            lambda: replace(self._execution_context(), path_request_unresolved=self._path_busy),
            self.planner_id, timeout_s=self.parking_path_timeout_s)
        self._stage_last_published = self.stage_paths.reason
        self.stage_service = self.create_service(Trigger, 'parking_mission/prepare_stage', self._prepare_stage)
        self.mask_publisher = self.create_publisher(OccupancyGrid, 'parking/g1_keepout_mask', status_qos)
        self.mask_info_publisher = self.create_publisher(CostmapFilterInfo, 'parking/g1_keepout_info', status_qos)
        self._mask_key = None
        self._safety_subscriptions = []
        for topic in LOCK_TOPICS:
            self._safety_subscriptions.append(self.create_subscription(Bool, topic,
                lambda msg, t=topic: self._on_stop_lock(t, msg), qos_profile_sensor_data))
        for topic in MANUAL_TOPICS + COMMAND_TOPICS:
            self._safety_subscriptions.append(self.create_subscription(TwistStamped, topic,
                lambda msg, t=topic: self._on_command_evidence(t, msg), 10))
        self._safety_subscriptions.append(self.create_subscription(StopStatus,
            'platform/mcu/status/stop', self._on_platform_stop, qos_profile_sensor_data))
        for topic in ('navigate_to_pose/_action/status', 'navigate_through_poses/_action/status'):
            self._safety_subscriptions.append(self.create_subscription(GoalStatusArray, topic,
                lambda msg, t=topic: self._on_navigation_status(t, msg), status_qos))
        self._platform_client = self.create_client(ListControllers, 'controller_manager/list_controllers')
        self._checker_client = self.create_client(GetParameters, 'controller_server/get_parameters')
        self._checker_lifecycle_client = self.create_client(GetState, 'controller_server/get_state')
        self._probe_inflight, self._probe_values = {}, {}
        self._last_probe_s = -math.inf
        self.collision_subscription = self.create_subscription(
            CollisionMonitorState, 'collision_monitor_state', self._on_collision_state, 10)
        self._goal_checker_set_client = (
            goal_checker_client if goal_checker_client is not None
            else self.create_client(SetParameters, 'controller_server/set_parameters'))
        self._nav_generation = 0
        # A sent goal stays owned until its terminal result; a cancel request never releases it.
        self._nav_goal_generation = None
        self._nav_handle = None
        self._nav_canceling = False
        self._nav_cancel_deadline_s = None
        self._nav_deadline_s = None
        self._nav_pending_tolerance = None
        # Narrow passages on the mission's own goals (views of G1, the pre-parking pose, the way
        # home): the explorer's crossing protocol, its legs sent through this goal slot.
        self._nav_passage_leg = False         # the owned goal is a passage leg
        self._nav_cancel_by_passage = False   # its cancellation came from the crossing itself
        self._protected_nav = None            # the goal a crossing is on the way to
        self._passage_failure = None          # why, once a cancelled final leg is released
        self._last_goal_tolerance = None
        self.passage_host = MissionPassageHost(self)
        self.passages = PassageNavigator(self, self.passage_host)
        self._parked_settled_ns = None
        self._parking_failure = None
        self._arrival_errors = {}
        self._return_after_stop = False
        self.clearance_limits = ClearanceLimits(
            margin_m=float(self.get_parameter('parking_lidar_margin_m').value),
            scan_max_age_s=float(self.get_parameter('parking_lidar_max_age_s').value))
        # Planned poses keep the LiDAR check's margin to mapped obstacles at their final
        # tolerance; in the 2026-11-08 workstation runs the planner chose poses 0.017 and
        # 0.079 m from G1's mapped legs, and the LiDAR check vetoed both approaches.
        self.planner_config = replace(
            self.planner_config,
            min_obstacle_clearance_m=self.clearance_limits.margin_m + self.final_xy_tolerance_m)
        self._scans = {}
        self._laser_in_base = {}
        self._clearance = None
        self._clearance_legs = {}
        self.parking_lidar_topics = [str(t) for t in self.get_parameter('parking_lidar_topics').value]
        for topic in self.parking_lidar_topics:
            self.create_subscription(LaserScan, topic, lambda msg, topic=topic: self._on_scan(topic, msg),
                                     qos_profile_sensor_data)
        self._motion_fault_mark = 0
        self._motion_restart_s = None
        self._motion_log_total, self._motion_log_s = 0, float('-inf')

        # Safety deadlines must still be polled if /clock pauses or stops.
        self.control_timer = self.create_timer(
            control_period_s, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.start_service = self.create_service(Trigger, 'parking_mission/start', self._start_mission)
        self._publish_state('mission manager initialized', event='snapshot')

    def _start_mission(self, request, response):
        """Release demo startup admission after the launch has verified all prerequisites.

        Start-pose capture is allowed while paused; detections are not. This
        prevents a startup resume from racing the manager's G1 pause request.
        Normal launches retain immediate admission (startup_paused defaults false).
        """
        with self._lock:
            response.success = self.start_pose is not None
            response.message = ('mission startup released' if response.success
                                else 'waiting for the initial map-to-base pose')
            if response.success:
                self._startup_paused = False
                self._publish_state(response.message, event='startup_release')
            return response

    def tick(self, now_s: float | None = None) -> None:
        """Advance timeout/service polling without blocking ROS callbacks."""

        with self._lock:
            now_s = self._monotonic() if now_s is None else float(now_s)
            if (self.state == MissionState.LOCALIZE_G1
                    and self.localization_adapter.pending_stamp_ns is not None):
                retry_ns = self.get_clock().now().nanoseconds
                retried = self.localization_adapter.retry_pending(retry_ns)
                if retried is not None:
                    self._handle_localization_result(
                        retried[0], retried[1], retried[2], self.target_position, retry_ns)
            if now_s >= self._legend_next_s:
                self._legend_next_s = now_s + 1.0
                self.parking_legend_publisher.publish(self._legend)
                if self._state_diagram is not None:
                    self.state_diagram_publisher.publish(self._state_diagram)
            if self._plan_rays_grid is not None:
                self._draw_plan_rays()
            self._poll_safety_evidence(now_s)
            self._log_motion_restarts(now_s)
            if self.passages.active:
                self.passages.poll()
            self._publish_keepout_mask()
            stage_was_busy = self.stage_paths.busy
            if stage_was_busy:
                self.stage_paths.poll()
            if self.stage_paths.reason != self._stage_last_published:
                self._stage_last_published = self.stage_paths.reason
                self._publish_state(self.stage_paths.reason, event='stage_path_preparation')
            if stage_was_busy:
                return
            if self.execution.state not in (ExecutionState.IDLE, ExecutionState.FAILED):
                self.execution.poll()
                # Robot movement is expected during navigation, not frame drift.
                return
            if self._nav_cancel_deadline_s is not None:
                # Nothing drives or times out while Nav2 may still own a cancelled goal.
                if now_s >= self._nav_cancel_deadline_s:
                    self._navigation_ownership_unresolved(
                        'NavigateToPose cancellation produced no terminal result within '
                        f'{self.execution.limits.cancellation_timeout_s:.1f} s')
                return
            if self.state in _PARKING_DRIVE_STATES:
                self._poll_parking_navigation(now_s)
                return
            if self.state == MissionState.EXPLORING_AROUND_G1:
                self._poll_g1_exploration(now_s)
                return
            if self.state == MissionState.RETURNING_TO_OBSERVATION and self._retry_after_stop:
                self._poll_retry_stop(now_s)
                return
            if self.state == MissionState.RETURNING_TO_OBSERVATION and self._departure_stopping:
                self._poll_departure_stop(now_s)
                return
            if (self.state == MissionState.RETURNING_TO_OBSERVATION and self._departure_route is not None
                    and self._nav_cancel_deadline_s is None and self._check_departure_clearance()):
                return
            if self.state == MissionState.RETURNING_TO_OBSERVATION and self._step_back_stopping:
                self._poll_step_back_stop(now_s)
                return
            # The steady-clock tick keeps the step back's LiDAR check running if scans stop.
            if (self.state == MissionState.RETURNING_TO_OBSERVATION
                    and self._step_back_route is not None and self._check_step_back_clearance()):
                return
            if self.state == MissionState.RETURNING_TO_OBSERVATION and self._closer_view_pending:
                self._poll_closer_view(now_s)
                return
            if self.state == MissionState.RETURNING_TO_OBSERVATION:
                if self._deadline_expired(self._nav_deadline_s, 'observation return'):
                    self._cancel_navigation_goal()
                    self._navigation_finished(False, 'observation pose deadline expired'
                                              + self._phase_note())
                return
            if self.state == MissionState.SETTLING_MOTION:
                now_ns = self.get_clock().now().nanoseconds
                if self.motion.ready(now_ns, now_s):
                    if self._observation_check_pending:
                        self._observation_check_pending = False
                        failure = self._observation_view_failure()
                        if failure is not None and self._observation_fallback:
                            self._fall_back_to_observation_pose(failure[1])
                            return
                        if failure is not None and self._give_up_parking(*failure):
                            return
                        if failure is not None:
                            self._fail_terminal(*failure)
                            return
                    self.get_logger().info('Physical motion settled; starting fresh target localization')
                    self._start_localization('fresh odometry confirms physical motion settled')
                elif self._deadline_expired(self._motion_deadline_s, 'motion settlement'):
                    self.last_issue = MissionIssue(FailureClass.TERMINAL,
                        'motion_settlement_timeout', self.motion.explain() + self._phase_note())
                    self._transition(MissionState.MOTION_SETTLEMENT_FAILED,
                                     self.motion.explain() + self._phase_note())
                return
            if self.state == MissionState.PARKING_CANDIDATES_READY:
                if self.motion.ready(self.get_clock().now().nanoseconds, now_s):
                    self._motion_deadline_s = None
                    self._path_batch_deadline = now_s + self.parking_path_batch_timeout_s
                    self._diag_route_deadline('renewed: post-planning motion settled')
                    self._mark_motion_evidence()
                    self._transition(MissionState.EVALUATING_PARKING_PATHS,
                                     'fresh post-planning odometry confirms motion settled')
                    self._next_path()
                elif self._deadline_expired(self._motion_deadline_s, 'post-planning motion settlement'):
                    self._fail_planning('motion_settlement_timeout',
                        f'post-planning motion evidence unavailable: {self.motion.explain()}'
                        + self._phase_note())
                return
            if self.state in (MissionState.EVALUATING_PARKING_PATHS, MissionState.PARKING_PATH_FEASIBLE):
                reason = self._plan_invalid_reason()
                self._diag_revalidation('control_loop', reason)
                if reason:
                    self._fail_planning('parking_plan_invalidated', reason)
                elif self.state == MissionState.PARKING_PATH_FEASIBLE:
                    if self.parking_navigation_enabled:
                        self._begin_parking_when_stationary()
                elif self.state == MissionState.EVALUATING_PARKING_PATHS:
                    if (now_s >= self._path_batch_deadline or
                            self._path_busy and now_s >= self._path_request_deadline):
                        self._fail_planning('planner_timeout', 'ComputePathToPose deadline expired; '
                                            f'route search: {self._route_search_text()}')
                    elif not self._path_busy:
                        self._next_path()
                return
            if self.state == MissionState.WAITING_FOR_START_POSE:
                self._try_capture_start_pose()
                return
            if self.state == MissionState.SEARCH_G1:
                self._poll_search_exhaustion(now_s)
                return
            if self.state == MissionState.STOPPING_EXPLORATION:
                if self._handoff_deadline_s is not None and now_s >= self._handoff_deadline_s:
                    if not self._pause_service_seen_ready:
                        code = 'pause_service_unavailable'
                        reason = 'MissionGuard pause service was unavailable'
                    elif self._pause_request_failed and not self._pause_response_received:
                        code = 'pause_request_failed'
                        reason = 'MissionGuard pause requests failed'
                    else:
                        code = 'exploration_handoff_timeout'
                        reason = 'Exploration ownership remained unresolved'
                    self._fail_terminal(
                        code,
                        f'{reason} before the handoff timeout',
                    )
                    return
                self._request_exploration_pause()
                return
            if (
                self.state == MissionState.LOCALIZE_G1
                and self._localization_deadline_s is not None
                and self._deadline_expired(self._localization_deadline_s, 'target localization')
            ):
                if self._observation_fallback:
                    self._localization_deadline_s = None
                    self._fall_back_to_observation_pose(
                        'target localization did not stabilize in place')
                    return
                # A position refused by the depth check is a perception failure; say so.
                unverified = (self.last_issue is not None
                              and self.last_issue.code == 'target_position_unverified')
                detail = (f'; G1 position not verified in depth: {self.last_issue.reason}'
                          if unverified else '') + self._phase_note()
                if self._give_up_parking('target_localization_timeout',
                                         f'G1 not relocalized for the next parking attempt{detail}'):
                    self._localization_deadline_s = None
                    return
                self._fail_terminal(
                    'target_localization_timeout',
                    f'Target localization did not stabilize before the timeout{detail}',
                )
                return
            if self.state == MissionState.G1_LOCALIZED:
                self.try_plan_parking(now_s)

    def process_detection(self, msg: TargetDetections) -> None:
        with self._lock:
            if self._startup_paused:
                return
            if self.state not in (
                MissionState.SEARCH_G1,
                MissionState.STOPPING_EXPLORATION,
                MissionState.SETTLING_MOTION,
                MissionState.LOCALIZE_G1,
            ) + _REFRESH_STATES:
                self._guard_failed(
                    'target detection',
                    f'detections are ignored in {self.state.name}',
                )
                return

            # Search keeps the G1 floor. Once G1 is confirmed, its first localization and
            # later relocalizations may associate weaker views of the same G1, gated in
            # process_measurement by the confirmed detection's ray or the known position.
            result = self.detection_adapter.observe(
                msg,
                minimum_score=(
                    RELOCALIZATION_DETECTION_THRESHOLD
                    if self.target_position is not None or (
                        self._confirmed_ray is not None and self.state != MissionState.SEARCH_G1)
                    else None
                ),
                closest_to=self._expected_column_distance(msg),
            )
            if not result.message_valid:
                self._record_recoverable('invalid_detection', result.reason)
                return
            if result.selected is not None:
                self._remember_association(result.stamp_ns, result.selected)

            if self.state != MissionState.SEARCH_G1:
                return
            if not result.confirmed:
                return
            if result.selected is None:
                self._fail_terminal(
                    'invalid_detection_confirmation',
                    'Detection adapter confirmed without a selected target',
                )
                return

            self.confirmed_detection = result.selected
            self.target_committed = True
            self._confirmed_ray = self._detection_ray(
                result.selected, result.stamp_ns, int(msg.image_width))
            # The original ranked parking sides against the robot pose at commit.
            self.approach_pose = self._current_robot_pose()
            self.get_logger().info(
                'Target confirmed by detection adapter: '
                f'positives={result.positive_votes}/{len(result.vote_window)}, '
                f'label={result.selected.label}, score={result.selected.score:.3f}'
            )
            if self._transition(
                MissionState.STOPPING_EXPLORATION,
                'target confirmed; requesting explorer ownership release',
            ):
                self._begin_exploration_handoff()

    def process_guard_status(self, msg: String) -> None:
        with self._lock:
            self._guard_status_sequence += 1
            sequence = self._guard_status_sequence
            try:
                payload = json.loads(msg.data)
            except (TypeError, ValueError, json.JSONDecodeError):
                self._record_recoverable(
                    'invalid_guard_status',
                    'mission/status is not valid JSON',
                )
                return
            if not self._valid_guard_status(payload):
                self._record_recoverable(
                    'invalid_guard_status',
                    'mission/status is missing required ownership fields',
                )
                return
            self._latest_guard_status = payload
            if self.state != MissionState.STOPPING_EXPLORATION:
                return
            if not self._pause_response_received:
                return
            if sequence <= self._pause_status_min_sequence:
                return
            self._evaluate_guard_status(payload)

    def process_measurement(
        self,
        msg: TargetMeasurements,
        *,
        now_ns: int | None = None,
    ) -> None:
        with self._lock:
            if self.state in _REFRESH_STATES and self.target_position is not None:
                self._refresh_target(msg, now_ns)
                return
            if self.state != MissionState.LOCALIZE_G1:
                self._guard_failed(
                    'target measurement',
                    f'measurements are ignored in {self.state.name}',
                )
                return
            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(
                msg.header.stamp.nanosec
            )
            association = self._associations.get(stamp_ns)
            if association is None:
                self._record_recoverable(
                    'measurement_without_detection_association',
                    'TargetMeasurements has no matching validated detection frame',
                )
                return

            known = self.target_position
            result = self.localization_adapter.observe(
                msg,
                association=association,
                now_ns=(
                    self.get_clock().now().nanoseconds
                    if now_ns is None
                    else int(now_ns)
                ),
                known_target=(
                    None if known is None else (known.map_x_m, known.map_y_m)
                ),
                weak_minimum_score=(
                    None if known is None and self._confirmed_ray is None
                    else RELOCALIZATION_DETECTION_THRESHOLD
                ),
                known_ray=None if known is not None else self._confirmed_ray,
                gate_known_target=True,
            )
            self._handle_localization_result(msg, association, result, known, now_ns)

    def _handle_localization_result(self, msg, association, result, known, now_ns):
        """Shared by a measurement's first observation and a held measurement's retry (C5)."""
        if result.reason == 'transform_pending':
            # C5: held for its exact-stamp transform; retried from tick() until stale.
            return
        if not result.accepted:
            details = result.reason
            if result.source_failures:
                details += ': ' + ', '.join(
                    f'{source}={reason}'
                    for source, reason in result.source_failures
                )
            self._record_recoverable('localization_sample_rejected', details)
            return

        # The head-region check reads this view's detection box (stationary view).
        self._localization_box = (association.bbox_xyxy, (msg.image_width, msg.image_height))
        if result.stabilized is None:
            sample_count = self.localization_adapter.sample_count_for(
                result.observation.source
            )
            self.get_logger().info(
                'Target localization sample accepted: '
                f'{sample_count}/{self.localization_adapter.sample_count}, '
                f'source={result.observation.source}'
            )
            return

        self.target_position = result.stabilized
        unverified = self._observe_target_body()
        if unverified is not None:
            # Nothing is planned or parked against a position depth does not show as G1.
            # The samples start again; the localization deadline bounds the retries.
            self.target_position = known
            self.localization_adapter.reset()
            self._record_recoverable('target_position_unverified', unverified)
            self._diag('target_unverified', lambda: {'reason': unverified})
            return
        self._target_map_odom = self._map_odom(Time.from_msg(msg.header.stamp))
        self._localization_deadline_s = None
        self._clear_recoverable_issue()
        self.get_logger().info(
            'Target position stabilized: '
            f'x={result.stabilized.map_x_m:.3f}, '
            f'y={result.stabilized.map_y_m:.3f}, '
            f'source={result.stabilized.source}, '
            f'reference={result.stabilized.reference}, '
            f'is_foot_midpoint={result.stabilized.is_foot_midpoint}'
        )
        if self._transition(
            MissionState.G1_LOCALIZED,
            'generic target position stabilized',
        ):
            self.get_logger().warn(
                'Generic target position is not a validated G1 foot midpoint; '
                'planning uses the larger keep-out margin'
            )
            self._planning_deadline_s = self._phase_deadline(self.parking_input_timeout_s)
            if self._gate_unverified_estimate():
                return
            if self._step_back_before_planning():
                return
            # A later relocalization falls back to the latest pose G1 was localized and
            # verified from: the first one can be 10 m away (2026-11-09), and the return
            # to it then ran past its deadline.
            self._remember_observation_pose()
            # Plan from the map at hand first; a planning failure that more mapping
            # could resolve resumes the explorer instead (_fail_planning).
            if self.parking_planning_enabled or not self._maybe_explore_around_g1():
                self.try_plan_parking(self._monotonic(), now_ns=now_ns)

    def _refresh_target(self, msg, now_ns):
        """While the robot stands still for planning, a new observation of G1 within the
        localization's sample jump of its estimate renews the estimate's stamp: the
        freshness limit then means that G1 was seen there recently. The position, its depth
        check and the plan are unchanged; an observation elsewhere renews nothing."""
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        association = self._associations.get(stamp_ns)
        if association is None:
            return
        known = self.target_position
        # New samples measure what the localization's samples measured from this same
        # stationary view: compare them with that surface estimate, not with the
        # verified position, which the head check may have moved off a table edge
        # (2026-11-14: 1.0 m, and the plan went stale with G1 in view).
        reference = self._target_surface_xy or (known.map_x_m, known.map_y_m)
        self._refresh_adapter.reset()
        result = self._refresh_adapter.observe(
            msg, association=association,
            now_ns=self.get_clock().now().nanoseconds if now_ns is None else int(now_ns),
            known_target=reference,
            weak_minimum_score=RELOCALIZATION_DETECTION_THRESHOLD)
        if not result.accepted or result.observation is None or stamp_ns <= known.last_stamp_ns:
            return
        seen = result.observation
        if math.hypot(seen.map_x_m - reference[0], seen.map_y_m - reference[1]) > \
                self._refresh_adapter.max_sample_jump_m:
            return
        self.target_position = replace(known, last_stamp_ns=stamp_ns)
        plan = self.parking_plan
        if plan is not None and (plan.target.x, plan.target.y) == (known.map_x_m, known.map_y_m):
            plan.target = replace(plan.target, stamp_ns=stamp_ns)

    def reset_mission(self, *, clear_start_pose: bool = True) -> None:
        """Reset manager-local state; MissionGuard resume remains explicit."""

        with self._lock:
            if self.stage_paths.busy:
                self.stage_paths.cancel('mission_reset_requested')
                self._guard_failed('mission reset', 'stage path termination pending')
                return
            if self.execution.busy or self.execution.state == ExecutionState.SETTLING:
                self.execution.cancel('operator_reset_requested')
                self._guard_failed('mission reset', 'navigation termination/physical settlement pending')
                return
            if self._nav_goal_generation is not None:
                # Nav2 may still execute the goal; a retry succeeds after its terminal result.
                self.cancel_mission('reset requested while Nav2 owns a goal')
                self._guard_failed('mission reset', 'navigation goal termination pending')
                return
            if not self.execution.reset():
                self._guard_failed('mission reset', 'fresh physical stop evidence required')
                return
            if self.state in _PARKING_DRIVE_STATES + (MissionState.RETURNING_TO_OBSERVATION,):
                self._stop_parking_navigation()
            if self.state == MissionState.EXPLORING_AROUND_G1:
                self._stop_g1_exploration()
            self._g1_explored = False
            self._g1_rounds, self._g1_exploration_closed = 0, False
            self._g1_exploration_elapsed_s = 0.0
            self._g1_preview_map, self._g1_planned_cells = None, set()
            self.target_heading = None
            self._overhead_points = None
            self._localization_box = None
            self._target_surface_xy = None
            self._route_check.clear()
            self._g1_best_planned_rank = PREFERENCE_RANKS
            self._parking_attempts, self._failed_bearings = 0, []
            self._failed_labels, self._failed_sides, self._last_veto_xy = [], set(), None
            self._retry_after_stop = False
            self._observation_after_release = False
            self._plan_rays_grid = None
            self._depth_frames.clear()
            self._observation_pose = self._observation_goal = None
            self._observation_reliable, self._last_view, self._after_stop = False, None, None
            self._closer_view_pending = None
            self._observation_view = (False, None)
            self._observation_fallback = False
            self._observation_check_pending = False
            self._g1_exploration_deadline_s = None
            self._g1_explorer_resumed = self._g1_frontiers_exhausted = False
            self._search_complete_since_s = self._search_complete_last_s = None
            self._search_exhausted = None
            self._g1_exploration_started_s = None
            self.g1_exploration_result = None
            self._parking_failure = None
            self._arrival_errors = {}
            self._return_after_stop = False
            self._clearance = None
            self._clearance_legs = {}
            self.stage_paths.reset()
            self.execution_safety = None
            self._execution_odometry = self._execution_odom_received_s = None
            previous = self.state
            self._handoff_generation += 1
            self._invalidate_path_requests()
            self.motion.reset()
            self._motion_deadline_s = None
            self._planning_snapshot = self._target_map_odom = None
            self.detection_adapter.reset()
            self.localization_adapter.reset()
            self.confirmed_detection = None
            self._confirmed_ray = None
            self._planning_step_back_done = False
            self._step_back_route = self._step_back_g1_gap_m = None
            self._step_back_stopping = False
            self.g1_reobservation = self.target_heading_quality = None
            self._departure_route = self._departure_goal = self._departure_g1_gap_m = None
            self._departure_then = None
            self._depart_after_stop = False
            self._departure_stopping = False
            self._departure_wait_deadline_s = None
            self.departure = None
            self.search_recovery = None
            self._timeout_return_pending = False
            self._home_route_deadline_s = None
            self._home_route_token += 1
            self._parking_failure_code = 'parking_failed'
            self.target_committed = False
            self.target_position = None
            self.approach_pose = None
            self.parking_plan = None
            self._planning_deadline_s = None
            self.parking_marker_publisher.publish(clear_markers())
            self.last_issue = None
            self._associations.clear()
            self._clear_handoff_state()
            self._localization_deadline_s = None
            if clear_start_pose:
                self.start_pose = None
            self.state = (
                MissionState.WAITING_FOR_START_POSE
                if self.start_pose is None
                else MissionState.SEARCH_G1
            )
            self.transition_history.append(StateTransition(
                previous=previous,
                current=self.state,
                reason='explicit manager reset',
                monotonic_s=self._monotonic(),
            ))
            self.get_logger().info(
                f'Mission state transition: {previous.name} -> {self.state.name}; '
                'reason=explicit manager reset; explorer resume is still explicit'
            )
            self._publish_state('explicit manager reset')

    def cancel_mission(self, reason: str = 'explicit operator cancellation') -> None:
        with self._lock:
            self.stage_paths.cancel(reason)
            if self.state in (
                MissionState.MISSION_FAILED,
                MissionState.MISSION_CANCELED,
                MissionState.MISSION_COMPLETE,
            ):
                return
            if self.state in _PARKING_DRIVE_STATES + (MissionState.RETURNING_TO_OBSERVATION,):
                self._stop_parking_navigation()
            if self.state == MissionState.EXPLORING_AROUND_G1:
                self._stop_g1_exploration()
            self.last_issue = MissionIssue(
                FailureClass.OPERATOR_CANCELED,
                'operator_canceled',
                reason,
            )
            self._invalidate_path_requests()
            self.parking_marker_publisher.publish(clear_markers())
            self._transition(MissionState.MISSION_CANCELED, reason)
            self.execution.cancel(reason)

    def _try_capture_start_pose(self) -> bool:
        if self.start_pose is not None:
            return True
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                Time(),
            )
        except TransformException:
            self._guard_failed(
                'start pose capture',
                f'{self.map_frame} -> {self.base_frame} transform unavailable',
            )
            return False

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        values = (
            translation.x,
            translation.y,
            translation.z,
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w,
        )
        norm = math.sqrt(
            float(rotation.x) ** 2
            + float(rotation.y) ** 2
            + float(rotation.z) ** 2
            + float(rotation.w) ** 2
        )
        if not all(math.isfinite(float(value)) for value in values) or norm < 1e-9:
            self._record_recoverable(
                'invalid_start_pose_transform',
                'map-to-base transform contains invalid values',
            )
            return False

        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = transform.header.stamp
        pose.pose.position.x = float(translation.x)
        pose.pose.position.y = float(translation.y)
        pose.pose.position.z = float(translation.z)
        pose.pose.orientation.x = float(rotation.x) / norm
        pose.pose.orientation.y = float(rotation.y) / norm
        pose.pose.orientation.z = float(rotation.z) / norm
        pose.pose.orientation.w = float(rotation.w) / norm
        self.start_pose = pose
        self._clear_recoverable_issue()
        self.get_logger().info(
            'Saved mission start pose: '
            f'frame={self.map_frame}, x={pose.pose.position.x:.3f}, '
            f'y={pose.pose.position.y:.3f}'
        )
        self._diag('start_pose_saved', lambda: {
            'frame': self.map_frame, 'pose_map': _diag_route([pose])[0],
            'stamp_ns': Time.from_msg(pose.header.stamp).nanoseconds})
        self.detection_adapter.reset()
        return self._transition(
            MissionState.SEARCH_G1,
            'valid initial map-to-base transform captured',
        )

    def _begin_exploration_handoff(self) -> None:
        self._handoff_generation += 1
        self._handoff_deadline_s = self._monotonic() + self.handoff_timeout_s
        self._pause_request_in_flight = False
        self._pause_response_received = False
        self._pause_service_seen_ready = False
        self._pause_request_failed = False
        self._pause_status_min_sequence = self._guard_status_sequence
        self._request_exploration_pause()

    def _request_exploration_pause(self) -> None:
        if self.state != MissionState.STOPPING_EXPLORATION:
            return
        if self._pause_request_in_flight or self._pause_response_received:
            return
        if not self.pause_client.service_is_ready():
            return

        self._pause_service_seen_ready = True
        generation = self._handoff_generation
        self._pause_request_in_flight = True
        self.get_logger().info('Requesting exploration pause from MissionGuard')
        try:
            future = self.pause_client.call_async(Trigger.Request())
        except Exception as error:
            self._pause_request_in_flight = False
            self._pause_request_failed = True
            self._record_recoverable('pause_request_failed', str(error))
            return
        future.add_done_callback(
            lambda done, token=generation: self._on_pause_response(done, token)
        )

    def _on_pause_response(self, future, generation: int) -> None:
        with self._lock:
            if generation != self._handoff_generation:
                return
            if self.state != MissionState.STOPPING_EXPLORATION:
                return
            self._pause_request_in_flight = False
            try:
                response = future.result()
            except Exception as error:
                self._pause_request_failed = True
                self._record_recoverable('pause_request_failed', str(error))
                return

            self._pause_request_failed = False
            self._pause_response_received = True
            self._pause_status_min_sequence = self._guard_status_sequence
            if response.success:
                self.get_logger().info(
                    'MissionGuard acknowledged an immediate safe exploration handoff'
                )
                self._enter_localization('explorer ownership released by pause response')
                return
            self.get_logger().info(
                'Exploration pause latched; waiting for terminal ownership status: '
                f'{response.message}'
            )

    def _evaluate_guard_status(self, payload: dict) -> None:
        cancellation = payload['cancellation']
        if cancellation in ('failed', 'rejected') or payload['cancellation_overdue']:
            signature = (cancellation, payload['cancellation_overdue'])
            if signature == self._guard_failure_signature:
                self._guard_failure_count += 1
            else:
                self._guard_failure_signature = signature
                self._guard_failure_count = 1
            if self._guard_failure_count < 2:
                self._record_recoverable(
                    'guard_failure_pending_confirmation',
                    'MissionGuard reported an ownership failure; waiting for one '
                    'fresh repeated status before failing the mission',
                )
                return
            if payload['cancellation_overdue']:
                self._fail_terminal(
                    'exploration_cancellation_timeout',
                    f'MissionGuard cancellation is overdue: '
                    f'{payload.get("reason", "no reason")}',
                )
            else:
                self._fail_terminal(
                    'exploration_cancellation_failed',
                    f'MissionGuard cancellation state is {cancellation}: '
                    f'{payload.get("reason", "no reason")}',
                )
            return
        self._guard_failure_signature = None
        self._guard_failure_count = 0
        if not payload['pause_requested'] or not payload['handoff_safe']:
            return
        if (
            payload['goal_pending']
            or payload['goal_active']
            or cancellation != 'none'
        ):
            self._record_recoverable(
                'inconsistent_guard_status',
                'handoff_safe was true while explorer ownership remained unresolved',
            )
            return
        # A transient-local sample can be delivered late. Verify the reported
        # safe state with a fresh idempotent service call before transferring
        # Nav2 ownership.
        self._pause_response_received = False
        self._pause_status_min_sequence = self._guard_status_sequence
        self.get_logger().info(
            'MissionGuard reported handoff_safe; verifying with a fresh pause request'
        )
        self._request_exploration_pause()

    def _enter_localization(self, reason: str) -> None:
        if self.state != MissionState.STOPPING_EXPLORATION:
            self._guard_failed('localization transition', reason)
            return
        self._clear_handoff_state()
        if self._search_exhausted is not None:
            self._end_search_without_g1()
            return
        if self._g1_explored and self._observation_pose is not None:
            # G1 must be in view again for the fresh localization: turn toward it where the
            # robot stands, falling back once to the pose it was last reliably localized from.
            # The explorer's cancelled goal may still be decelerating (0.5 m/s on 2026-11-21):
            # the view is chosen only once the stop is confirmed.
            if self._transition(MissionState.RETURNING_TO_OBSERVATION,
                                f'{reason}; stopping before choosing the view of G1'):
                self._retry_after_stop = True
                self._after_stop = self._send_relocalization_view
                self._settle_before_return()
            return
        turn = self._first_view_turn() if self.target_position is None else None
        if turn is not None:
            goal, how = turn
            # If G1 is not localized after the turn, the robot turns back once: the detector's
            # score depends on the exact view, and the centred view can score lower.
            self._observation_pose = self._current_robot_pose()
            self._observation_goal, self._observation_fallback = goal, self._observation_pose is not None
            if self._transition(MissionState.RETURNING_TO_OBSERVATION, f'{reason}; {how}'):
                self._set_goal_tolerance(self.observation_tolerance, self._send_observation_goal)
            return
        self.motion.reset()
        self._motion_deadline_s = self._phase_deadline(self.motion_settlement_timeout_s)
        self._transition(MissionState.SETTLING_MOTION,
                         f'{reason}; waiting for physical motion settlement')

    def _expected_column_distance(self, msg):
        """For a frame with several humanoids: how far a detection's centre column lies from
        where the chosen G1 (its position, else the confirmed ray) should appear, or None
        before a G1 is chosen or without camera geometry."""
        if self.target_position is None and self._confirmed_ray is None:
            return None
        if self._camera_intrinsics is None or int(msg.detected and msg.count or 0) < 2:
            return None
        stamp = Time(nanoseconds=int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec))
        view = self._camera_view_at(stamp) or self._camera_view_at(Time())
        if view is None:
            return None
        if self.target_position is not None:
            bearing = math.atan2(self.target_position.map_y_m - view[1],
                                 self.target_position.map_x_m - view[0])
        else:
            _, (ux, uy) = self._confirmed_ray
            bearing = math.atan2(uy, ux)
        offset = normalize_angle(bearing - view[2])
        if abs(offset) >= math.pi / 2:
            return None
        fx, _, cx, _ = self._camera_intrinsics
        scale = (2.0 * cx / msg.image_width) if msg.image_width > 0 and cx > 0 else 1.0
        expected = cx - fx * math.tan(offset)
        return lambda c: abs(0.5 * (c.bbox_xyxy[0] + c.bbox_xyxy[2]) * scale - expected)

    def _detection_ray(self, candidate, stamp_ns, image_width):
        """((x, y), (ux, uy)): the map camera ray through the detection's centre column,
        from the camera pose at the detection's stamp."""
        if self._camera_intrinsics is None:
            return None
        view = self._camera_view_at(Time(nanoseconds=int(stamp_ns))) or self._camera_view_at(Time())
        if view is None:
            return None
        fx, _, cx, _ = self._camera_intrinsics
        scale = (2.0 * cx / image_width) if image_width > 0 and cx > 0 else 1.0
        u = 0.5 * (candidate.bbox_xyxy[0] + candidate.bbox_xyxy[2]) * scale
        bearing = view[2] - math.atan2(u - cx, fx)
        return (view[0], view[1]), (math.cos(bearing), math.sin(bearing))

    def _first_view_turn(self):
        """(goal, description) turning the camera in place parallel to the confirmed
        detection's ray, or None when it already points within the limit or no ray exists.
        The robot stops within its stopping distance of the ray's origin, small against the
        detection ranges, so the ray's direction is the bearing to G1."""
        if self._confirmed_ray is None:
            return None
        robot, view = self._current_robot_pose(), self._camera_view()
        if robot is None or view is None:
            return None
        _, (ux, uy) = self._confirmed_ray
        offset = normalize_angle(math.atan2(uy, ux) - view[2])
        if abs(offset) < self.first_view_turn_min_rad:
            return None
        return ((robot[0], robot[1], normalize_angle(robot[2] + offset)),
                f'turning toward the confirmed G1 detection in place ({math.degrees(offset):+.0f} deg)')

    def _reacquisition_goal(self):
        """(goal, description): the current position facing G1, when the camera range allows
        it and the robot is not already at the observation pose; else the observation pose."""
        robot, view, target = self._current_robot_pose(), self._camera_view(), self.target_position
        origin = self._observation_pose
        if robot is None or view is None or target is None:
            return origin, 'returning to the G1 observation pose (current view unavailable)'
        if (math.hypot(robot[0] - origin[0], robot[1] - origin[1]) <= self.observation_tolerance[0]
                and abs(normalize_angle(robot[2] - origin[2])) <= self.observation_tolerance[1]):
            return origin, 'returning to the G1 observation pose'
        distance = math.hypot(target.map_x_m - view[0], target.map_y_m - view[1])
        low, high = self.g1_reacquire_range_m
        if distance < low:
            step = self._step_back_goal(robot, view, target, low + 0.2)
            if step is not None:
                return step, (f'stepping {math.hypot(step[0] - robot[0], step[1] - robot[1]):.2f} m '
                              f'back to view G1 ({distance:.2f} m from the camera, below {low:.1f} m)')
        if not low <= distance <= high:
            return origin, (f'returning to the G1 observation pose (G1 {distance:.2f} m from the '
                            f'camera, outside {low:.1f}-{high:.1f} m)')
        # Turn the camera's optical axis, not the base, toward the G1 estimate. The camera is
        # mounted ahead of the base, so the turn also moves it: judge the range from where it
        # will stand (2026-11-21: 1.51 m before a turn left it 0.94 m from G1, then rejected).
        yaw, camera = self._turn_toward(robot, view, target)
        after = math.hypot(target.map_x_m - camera[0], target.map_y_m - camera[1])
        if not low <= after <= high:
            return origin, (f'returning to the G1 observation pose (turning toward G1 would leave '
                            f'the camera {after:.2f} m from it, outside {low:.1f}-{high:.1f} m)')
        return (robot[0], robot[1], yaw), (f'turning toward G1 in place ({distance:.2f} m away; '
                                           f'{after:.2f} m after the turn)')

    @staticmethod
    def _turn_toward(robot, view, target):
        """(base yaw, camera xy after the turn) pointing the optical axis at the target, for a
        camera offset from the base as ``view`` shows it now (a few fixed-point refinements)."""
        dx, dy = view[0] - robot[0], view[1] - robot[1]
        c, s = math.cos(-robot[2]), math.sin(-robot[2])
        offset = (c * dx - s * dy, s * dx + c * dy)                  # camera in the base frame
        axis = normalize_angle(view[2] - robot[2])
        camera = view[:2]
        for _ in range(5):
            bearing = math.atan2(target.map_y_m - camera[1], target.map_x_m - camera[0])
            yaw = normalize_angle(bearing - axis)
            camera = (robot[0] + math.cos(yaw) * offset[0] - math.sin(yaw) * offset[1],
                      robot[1] + math.sin(yaw) * offset[0] + math.cos(yaw) * offset[1])
        return yaw, camera

    def _step_back_before_planning(self):
        """Once per localization cycle, step straight back from G1 and relocalize before planning:

        * when the robot stands inside G1's keep-out plus the planner's clearance: every route
          from there is rejected (path_g1_keepout), as on 2026-11-11 when the search ended with
          the camera 0.4 m from G1;
        * when G1's heading is unknown from a view closer than the re-observation trigger
          range: G1's lower legs were out of the image, as in the final Isaac demonstration
          of 2026-11-19 (0.86 m), which also biases G1's position toward its far leg.

        One attempt per cycle, whatever its outcome. The robot moves only when the step's pose
        and its straight route are free in the planning map, never nearer G1 than it stands,
        and fresh scans and odometry show nothing on that route; both LiDARs then watch the
        move as they watch the parking legs (_check_step_back_clearance). Anything else plans
        from where the robot stands, as before. True when the step back was started."""
        if self._planning_step_back_done:
            return False
        robot, view, target = self._current_robot_pose(), self._camera_view(), self.target_position
        if robot is None or view is None or target is None:
            return False
        polygon = rotated_footprint_vertices(self.planner_config.footprint, *robot[:3])
        gap = float(points_to_polygon_distance([target.map_x_m], [target.map_y_m], polygon)[0])
        reference = TargetReference(
            x=target.map_x_m, y=target.map_y_m, frame_id=self.map_frame, stamp_ns=target.last_stamp_ns,
            reference=target.reference, is_foot_midpoint=target.is_foot_midpoint, source=target.source)
        keepout = keepout_radius_m(reference, self.planner_config)
        camera_range = math.hypot(target.map_x_m - view[0], target.map_y_m - view[1])
        status = None if self.target_heading_quality is None else self.target_heading_quality.status
        if gap < keepout + self.planner_config.min_obstacle_clearance_m:
            trigger, purpose = f'G1 localized {gap:.2f} m from the robot, inside its keep-out', 'plan'
            camera_goal = self.g1_reacquire_range_m[0] + 0.2
        elif (self.g1_reobservation_enabled and self.target_orientation_enabled
              and self.target_heading is None and camera_range < self.g1_reobservation_trigger_range_m):
            trigger = f'G1 heading unknown ({status}) from {camera_range:.2f} m'
            purpose, camera_goal = 'observe G1 again', self.g1_reobservation_camera_range_m
        else:
            return False
        self._planning_step_back_done = True
        self.g1_reobservation = {
            'trigger': trigger, 'started': False, 'outcome': None,
            'camera_range_before_m': round(camera_range, 2), 'heading_status_before': status,
            'position_before': [round(target.map_x_m, 3), round(target.map_y_m, 3)]}
        # Never nearer G1 than now (a robot already inside the keep-out may only leave it).
        route_gap = min(keepout, gap - _STEP_BACK_GAP_TOLERANCE_M)
        live_gap = min(keepout - self.final_xy_tolerance_m, gap - _STEP_BACK_GAP_TOLERANCE_M)
        goal = self._step_back_goal(robot, view, target, camera_goal,
                                    max_step_m=self.g1_reobservation_max_step_m)
        route = None if goal is None else self._straight_step(robot, goal)
        if goal is None:
            problem = (f'no free pose {camera_goal:.1f} m from G1 on its line through the robot '
                       f'within {self.g1_reobservation_max_step_m:.1f} m')
        else:
            problem = self._step_back_route_problem(route, target, route_gap)
        if problem is None:
            # Fresh scans and odometry, and nothing on the route now; else no move at all.
            check = self._lidar_clearance(lambda _robot: route, (target.map_x_m, target.map_y_m), live_gap)
            reason = check.reason if isinstance(check, ClearanceResult) else check
            problem = None if reason is None else f'lidar_clearance: {reason}'
        if problem is not None:
            self.g1_reobservation['outcome'] = f'not started: {problem}'
            self.get_logger().warning(f'{trigger}; no step back ({problem}); planning from here')
            self._publish_state(f'step back not started: {problem}', event='g1_reobservation')
            return False
        self.g1_reobservation['started'] = True
        self._step_back_route, self._step_back_g1_gap_m = route, live_gap
        self._observation_goal, self._observation_fallback = goal, False
        if self._transition(MissionState.RETURNING_TO_OBSERVATION,
                            f'{trigger}; stepping {math.hypot(goal[0] - robot[0], goal[1] - robot[1]):.2f} m '
                            f'back to {purpose} (camera {camera_goal:.1f} m from G1)'):
            self._set_goal_tolerance(self.observation_tolerance, self._send_observation_goal)
        return True

    def _straight_step(self, robot, goal):
        """The straight step from ``robot`` to ``goal`` at half-cell / 0.05 rad steps."""
        dyaw = normalize_angle(goal[2] - robot[2])
        n = max(1, math.ceil(math.hypot(goal[0] - robot[0], goal[1] - robot[1]) / 0.025),
                math.ceil(abs(dyaw) / 0.05))
        return [(robot[0] + (goal[0] - robot[0]) * k / n, robot[1] + (goal[1] - robot[1]) * k / n,
                 normalize_angle(robot[2] + dyaw * k / n)) for k in range(n + 1)]

    def _step_back_route_problem(self, route, target, min_g1_gap_m):
        """Why the swept planning footprint (basket included) of the straight step is not
        free in the planning map, or comes nearer G1 than ``min_g1_gap_m``; None when clear.
        Unknown cells reject, except under the footprint the robot stands on."""
        if self.latest_map is None:
            return 'map unavailable'
        try:
            grid = self._planning_grid(self.latest_map)
        except ValueError as exc:
            return f'map invalid: {exc}'
        grid = _start_footprint_known(grid, route[0], self.planner_config)
        for pose in route[1:]:
            polygon = rotated_footprint_vertices(self.planner_config.footprint, *pose)
            reason = footprint_rejection_reason(polygon, grid, self.planner_config.occupied_threshold)
            if reason is not None:
                return f'route_footprint_{reason} at ({pose[0]:.2f}, {pose[1]:.2f})'
            if points_to_polygon_distance([target.map_x_m], [target.map_y_m], polygon)[0] < min_g1_gap_m:
                return f'route_g1_keepout at ({pose[0]:.2f}, {pose[1]:.2f})'
        return None

    def _check_step_back_clearance(self):
        """The parking legs' LiDAR check on the step back: fresh scans and odometry, the
        stopping path, the rest of the straight route and G1's gap. On a veto the move is
        cancelled and ends; True then."""
        target = self.target_position
        result = self._lidar_clearance(lambda _robot: self._step_back_route,
                                       (target.map_x_m, target.map_y_m), self._step_back_g1_gap_m)
        reason = result
        if isinstance(result, ClearanceResult):
            reason = result.reason
            self._clearance = result
            leg = self._clearance_legs.setdefault('step_back', {
                'checks': 0, 'min_nearest_m': None, 'min_g1_gap_m': None})
            leg['checks'] += 1
            for key, value in (('min_nearest_m', result.nearest_m), ('min_g1_gap_m', result.g1_gap_m)):
                if value is not None and (leg[key] is None or value < leg[key]):
                    leg[key] = round(value, 3)
        if reason is None:
            return False
        self.get_logger().error(f'Step back LiDAR veto: {reason}')
        self._diag_veto('step_back', reason, result if isinstance(result, ClearanceResult) else None)
        self._cancel_navigation_goal()
        self._finish_step_back(False, f'lidar_clearance: {reason}')
        return True

    def _finish_step_back(self, ok, detail):
        """End the step back: reached, localize G1 there; otherwise stop first and localize G1
        from wherever the robot stopped. It is never restarted in this cycle."""
        self._step_back_route = None
        self.get_logger().info(f'LiDAR clearance during the step back: {self._clearance_legs.get("step_back")}')
        if ok:
            self.g1_reobservation['outcome'] = 'reached'
            self.motion.reset()
            self._motion_deadline_s = self._phase_deadline(self.motion_settlement_timeout_s)
            self._observation_check_pending = False
            self._transition(MissionState.SETTLING_MOTION,
                             'step back reached; waiting for physical motion settlement')
            self._restore_shared_tolerance('the step back')
            return
        self.g1_reobservation['outcome'] = f'ended early: {detail}'
        self.get_logger().warning(f'Step back ended early: {detail}; stopping, then localizing G1 '
                                  'from where the robot stands')
        self._step_back_stopping = True
        if self._nav_goal_generation is None:
            self._settle_before_return()

    def _poll_step_back_stop(self, now_s):
        """After a step back ended early: once Nav2 released the goal and the robot stopped,
        localize G1 from there; no confirmed stop fails the mission, as after a parking veto."""
        if self._nav_goal_generation is not None:
            return   # the cancelled step has not been released by Nav2 yet
        if self.motion.ready(self.get_clock().now().nanoseconds, now_s):
            self._step_back_stopping = False
            self._nav_deadline_s = None
            self.motion.reset()
            self._motion_deadline_s = self._phase_deadline(self.motion_settlement_timeout_s)
            self._observation_check_pending = False
            self._transition(MissionState.SETTLING_MOTION,
                             'stopped after the step back ended early; localizing G1 from here')
            self._restore_shared_tolerance('the step back')
        elif self._deadline_expired(self._nav_deadline_s, 'stop confirmation after the step back'):
            self._step_back_stopping = False
            self._nav_deadline_s = None
            self.last_issue = MissionIssue(FailureClass.TERMINAL, 'stop_not_confirmed',
                                           self.motion.explain() + self._phase_note())
            self._transition(MissionState.MISSION_FAILED,
                             f'no confirmed stop after the step back ended: {self.motion.explain()}')

    def _step_back_goal(self, robot, view, target, camera_range_m, *, max_step_m=1.0):
        """A pose on the line from G1 through the robot that puts the camera
        ``camera_range_m`` from G1, facing it: only when it is less than 1 m away and its
        footprint is free in the latest map, else None. Nav2 plans the route to it."""
        dx, dy = robot[0] - target.map_x_m, robot[1] - target.map_y_m
        norm = math.hypot(dx, dy)
        if norm < 0.05 or self.latest_map is None:
            return None
        ux, uy = dx / norm, dy / norm
        mount = normalize_angle(view[2] - robot[2])           # camera axis relative to the base
        ahead = math.hypot(view[0] - robot[0], view[1] - robot[1])
        base_range = camera_range_m + ahead
        x, y = target.map_x_m + ux * base_range, target.map_y_m + uy * base_range
        yaw = normalize_angle(math.atan2(-uy, -ux) - mount)
        if math.hypot(x - robot[0], y - robot[1]) > max_step_m:
            return None
        try:
            grid = self._planning_grid(self.latest_map)
        except ValueError:
            return None
        polygon = rotated_footprint_vertices(self.planner_config.footprint, x, y, yaw)
        if footprint_rejection_reason(polygon, grid, self.planner_config.occupied_threshold) is not None:
            return None
        return x, y, yaw

    def _fall_back_to_observation_pose(self, reason):
        """After a failed in-place relocalization: the single return to the observation pose,
        only when that pose gave a reliable view; driving back to a distant view whose head
        region showed the background cannot give one (2026-11-21). Otherwise the mission
        fails here, stopped, as ``g1_relocalization_failed``. Before the first localization
        (the turn toward a confirmed detection) the pose is the pre-turn view the detector
        found G1 from, and the single turn back to it is kept."""
        if self.target_position is not None and not self._observation_reliable:
            detail = (f'G1 not relocalized in place ({reason}), and the observation pose gave no '
                      f'reliable view of G1 ({self._observation_view_text()}): not returning there')
            self.get_logger().error(detail)
            if self._nav_goal_generation is None and self._give_up_parking(
                    'g1_relocalization_failed', detail):
                return
            self._fail_terminal('g1_relocalization_failed', detail)
            return
        self._observation_goal, self._observation_fallback = self._observation_pose, False
        self.get_logger().warning(f'G1 not reacquired in place ({reason}); '
                                  'returning to the observation pose')
        if (self.state == MissionState.RETURNING_TO_OBSERVATION or self._transition(
                MissionState.RETURNING_TO_OBSERVATION,
                f'{reason}; returning to the G1 observation pose')):
            if self._nav_goal_generation is not None:
                # The cancelled turn is still Nav2's: send nothing until it is released.
                self._observation_after_release = True
                return
            self._set_goal_tolerance(self.observation_tolerance, self._send_observation_goal)

    def _remember_observation_pose(self):
        """G1 was just localized and verified from here: the fallback view for later
        relocalizations, unless a reliable view is already kept and this one is not."""
        if self._last_view is None:
            # No depth verification ran (target_body_check off): only the range can be judged.
            view, target = self._camera_view(), self.target_position
            camera_range = (None if view is None or target is None else
                            math.hypot(target.map_x_m - view[0], target.map_y_m - view[1]))
            low, high = self.g1_reacquire_range_m
            self._last_view = (not self.target_body_check and (
                camera_range is None or low <= camera_range <= high), camera_range)
        reliable, camera_range = self._last_view
        if self._observation_pose is not None and self._observation_reliable and not reliable:
            self.get_logger().info(
                f'Keeping the reliable G1 observation pose; this view ({self._view_text(reliable, camera_range)}) '
                'is not one')
            return
        self._observation_pose = self._current_robot_pose() or self._observation_pose
        self._observation_reliable = reliable
        self._observation_view = (reliable, camera_range)

    def _view_text(self, reliable, camera_range):
        where = 'range unknown' if camera_range is None else f'G1 {camera_range:.2f} m from the camera'
        return f'{where}, {"head verified" if reliable else "head not verified or out of range"}'

    def _observation_view_text(self):
        return self._view_text(*self._observation_view)

    def _start_localization(self, reason: str) -> None:
        if self.state != MissionState.SETTLING_MOTION:
            return
        self._motion_deadline_s = None
        self._depth_frames.clear()
        self._localization_box = None
        self._last_view = None
        self.localization_adapter.reset()
        self._clear_recoverable_issue()
        self._localization_deadline_s = self._phase_deadline(self.localization_timeout_s)
        self._transition(MissionState.LOCALIZE_G1, reason)

    def _remember_association(
        self,
        stamp_ns: int,
        candidate: TargetDetectionCandidate,
    ) -> None:
        if self.confirmed_detection is not None and (
            candidate.label.strip().casefold()
            != self.confirmed_detection.label.strip().casefold()
        ):
            return
        association = TargetAssociation(
            stamp_ns=int(stamp_ns),
            label=candidate.label,
            bbox_xyxy=candidate.bbox_xyxy,
        )
        self._associations[int(stamp_ns)] = association
        self._associations.move_to_end(int(stamp_ns))
        while len(self._associations) > self.association_history_size:
            self._associations.popitem(last=False)

    def _transition(self, new_state: MissionState, reason: str) -> bool:
        if new_state == self.state:
            self._guard_failed(
                'state transition',
                f'already in {self.state.name}: {reason}',
            )
            return False
        if new_state not in _ALLOWED_TRANSITIONS[self.state]:
            self._guard_failed(
                'state transition',
                f'{self.state.name} -> {new_state.name} is not allowed: {reason}',
            )
            return False
        previous = self.state
        self.state = new_state
        self._closer_view_pending = None   # P7: a deferred closer view belongs to one state visit
        transition = StateTransition(
            previous=previous,
            current=new_state,
            reason=reason,
            monotonic_s=self._monotonic(),
        )
        self.transition_history.append(transition)
        self.get_logger().info(
            f'Mission state transition: {previous.name} -> {new_state.name}; '
            f'reason={reason}'
        )
        self._publish_state(reason)
        self._diag('transition', lambda: {'previous': previous.name, 'current': new_state.name,
                                          'reason': reason})
        if new_state in (MissionState.RETURNING_TO_START, MissionState.MISSION_COMPLETE,
                         MissionState.MISSION_FAILED) \
                and getattr(self, 'parking_marker_publisher', None) is not None:
            # Post-meeting RViz cleanup: the latched plan (donut, selection, route, status) is consumed
            # once the robot departs or the mission ends; leaving it latched showed a stale plan.
            # (A cancel already clears them on its own path.)
            self.parking_marker_publisher.publish(clear_markers())
        return True

    def _record_recoverable(self, code: str, reason: str) -> None:
        self.last_issue = MissionIssue(FailureClass.RECOVERABLE, code, reason)
        self.get_logger().warning(f'Recoverable mission issue [{code}]: {reason}')
        self._publish_state(reason, event='recoverable_error')

    def _clear_recoverable_issue(self) -> None:
        if (
            self.last_issue is not None
            and self.last_issue.classification == FailureClass.RECOVERABLE
        ):
            self.last_issue = None

    def _fail_terminal(self, code: str, reason: str) -> None:
        if self.state in (
            MissionState.MISSION_FAILED,
            MissionState.MISSION_CANCELED,
            MissionState.G1_LOCALIZED,
        ):
            return
        self.last_issue = MissionIssue(FailureClass.TERMINAL, code, reason)
        self._clear_handoff_state()
        self._localization_deadline_s = None
        self.get_logger().error(f'Terminal mission failure [{code}]: {reason}')
        self._transition(MissionState.MISSION_FAILED, reason)

    def _guard_failed(self, operation: str, reason: str) -> None:
        self.get_logger().debug(f'Mission guard rejected {operation}: {reason}')
        self._publish_state(reason, event='guard_rejected')

    def _clear_handoff_state(self) -> None:
        self._handoff_deadline_s = None
        self._pause_request_in_flight = False
        self._pause_response_received = False
        self._pause_service_seen_ready = False
        self._pause_request_failed = False
        self._pause_status_min_sequence = self._guard_status_sequence
        self._guard_failure_signature = None
        self._guard_failure_count = 0

    def _publish_state_diagram(self) -> None:
        key = (self.state, len(self.transition_history))
        if key == self._state_diagram_key:
            return
        self._state_diagram_key = key
        self._state_diagram = state_diagram_overlay(
            self.state.name,
            [(t.previous.name, t.current.name, t.reason) for t in self.transition_history],
            _ALLOWED_STATE_NAMES)
        self.state_diagram_publisher.publish(self._state_diagram)

    def _publish_state(self, reason: str, *, event: str = 'transition') -> None:
        self._publish_state_diagram()
        issue = self.last_issue
        position = self.target_position
        payload = {
            'state': self.state.name,
            'state_value': self.state.value,
            'event': event,
            'reason': reason,
            'target_committed': self.target_committed,
            'start_pose_saved': self.start_pose is not None,
            'startup_paused': self._startup_paused,
            'parking_navigation_enabled': self.execution.enabled or self.parking_navigation_enabled,
            'parking_execution': self.execution.summary(),
            'parking_safety': self.safety_monitor.summary(),
            'parking_stage_path': self.stage_paths.reason,
            'parking_goal_checker': self._goal_checker_diagnostic(),
            'parking_behavior_tree': self._parking_bt_diagnostic(),
            'parking_target_admission': target_execution_reason(
                self.parking_plan.target if self.parking_plan is not None else None),
            'failure_class': None if issue is None else issue.classification.value,
            'failure_code': None if issue is None else issue.code,
            'target_reference': None if position is None else position.reference,
            'target_source': None if position is None else position.source,
            'is_foot_midpoint': None if position is None else position.is_foot_midpoint,
            'parking_plan': self._plan_summary(),
            'g1_exploration': self.g1_exploration_result,
            'parking_attempts': self._parking_attempts,
            'failed_parking_bearings_deg': [round(math.degrees(b), 1) for b in self._failed_bearings],
            'failed_parking_sides': sorted(self._failed_sides),
            'g1_heading': None if self.target_heading is None else {
                'yaw_rad': round(self.target_heading.yaw_rad, 3),
                'support_points': self.target_heading.support_points,
                'inlier_fraction': self.target_heading.inlier_fraction},
            # Why the heading is missing (or 'estimated'); without one, no pose is a G1 side.
            'g1_heading_quality': None if self.target_heading_quality is None else {
                'status': self.target_heading_quality.status,
                'detail': self.target_heading_quality.detail},
            'g1_reobservation': self.g1_reobservation,
            'departure': self.departure,
            'search_recovery': self.search_recovery,
            'parking_mission_navigation': {
                'enabled': self.parking_navigation_enabled,
                'failure': self._parking_failure,
                'arrival_errors': self._arrival_errors,
                'goal_owned': self._nav_goal_generation is not None,
                'cancel_pending': self._nav_canceling,
            },
            'motion_status': self.motion.reason,
            'motion_evidence': self.motion.diagnostics(),
            'parking_clearance': None if self._clearance is None else {
                'reason': self._clearance.reason, 'points': self._clearance.points,
                'nearest_m': None if self._clearance.nearest_m is None
                else round(self._clearance.nearest_m, 3),
                'g1_gap_m': None if self._clearance.g1_gap_m is None
                else round(self._clearance.g1_gap_m, 3),
                'legs': self._clearance_legs},
            'path_request_unresolved': self._path_busy,
        }
        self.state_publisher.publish(String(data=json.dumps(payload, sort_keys=True)))

    # Mission-phase deadlines (phase_clock.py). Communication, cancellation, freshness and
    # watchdog timeouts stay on the host clock; see SIMULATION_CLOCK_IMPLEMENTATION.md.

    def _phase_deadline(self, budget_s):
        return Deadline(self._phase_clock, budget_s, min_rtf=self.phase_min_rtf,
                        stall_s=self.phase_stall_s)

    def _wall_deadline(self, budget_s):
        return Deadline.wall(self._phase_clock, budget_s)

    def _deadline_expired(self, deadline, label):
        """True once ``deadline`` (None: never) has expired. A host-clock backstop expiry is
        handled by the caller exactly like the phase timeout it guards, and is reported
        here as an infrastructure event (log, state, diagnostics)."""
        if deadline is None:
            return False
        kind = deadline.expired()
        if kind is None:
            return False
        self._last_expiry = kind
        if kind in (BACKSTOP, STALLED):
            info = {'label': label, 'expiry': kind, **deadline.describe(),
                    'clock': self._phase_clock.summary()}
            self._clock_backstops.append(info)
            note = ('simulation_clock_backstop: host time reached budget / '
                    f'{self.phase_min_rtf:g}' if kind == BACKSTOP else
                    'simulation_clock_stalled: no /clock progress for '
                    f'{self.phase_stall_s:g} s')
            self.get_logger().error(f'{label}: {note} ({info})')
            self._publish_state(f'{label}: {note}', event='simulation_clock_backstop')
            self._diag('phase_clock_backstop', lambda: dict(info))
        return True

    def _phase_note(self):
        """Suffix for a timeout reason when the last expiry was a host-clock backstop."""
        kind = getattr(self, '_last_expiry', None)
        if kind not in (BACKSTOP, STALLED):
            return ''
        return f' [{"simulation_clock_backstop" if kind == BACKSTOP else "simulation_clock_stalled"}]'

    def _diag(self, event: str, build=None, **fields) -> None:
        """Publish one evaluation record; diagnostic only.

        It only reads mission state and writes its own ``_diag_*`` counters, which no
        decision reads; any failure is swallowed so that recording can never change or
        stop the mission. Call sites pass anything that could fail to evaluate as
        ``build``, a callable returning a dict, evaluated here inside that protection.
        ``stamp_ns`` is the node clock (simulation time with use_sim_time), ``wall_ns``
        the host clock, so the two can be told apart."""
        try:
            if build is not None:
                fields = {**build(), **fields}
            self._diag_seq = getattr(self, '_diag_seq', 0) + 1
            state = getattr(self, 'state', None)
            record = {'event': event, 'seq': self._diag_seq,
                      'stamp_ns': self.get_clock().now().nanoseconds, 'wall_ns': time.time_ns(),
                      'monotonic_s': self._monotonic(),
                      'phase_s': (self._phase_clock.now() if getattr(self, '_phase_clock', None)
                                  is not None else None),
                      'state': None if state is None else state.name,
                      'planning_round': getattr(self, '_diag_round', 0),
                      'route_batch': getattr(self, '_diag_batch', 0),
                      'attempt': getattr(self, '_parking_attempts', 0)}
            record.update(fields)
            self.diagnostics_publisher.publish(
                String(data=json.dumps(record, default=_diag_json, sort_keys=True)))
        except Exception as exc:   # never let evaluation recording affect the mission
            if not getattr(self, '_diag_failed', True):
                self._diag_failed = True
                try:
                    self.get_logger().warning(f'Evaluation diagnostic record dropped: {exc}')
                except Exception:
                    pass

    def _diag_new_round(self, plan, grid, robot, counts):
        """Number a new planning round and record every candidate's geometric decision and
        the map snapshot it was made on (stamp, geometry and a hash of the cell values)."""
        try:
            self._diag_round += 1
            self._diag_batch = 0
            self._diag_batch_open = None
            self._diag_inflight = None
            self._diag_ids = {id(c): i for i, c in enumerate(plan.candidates)}
            self._diag_path_t0 = {}
            self._diag_last_revalidation = None
        except Exception:
            return
        snapshot = self._diag_publish_grid(grid)
        self._diag('planning_round', lambda: {
            'target_map': [plan.target.x, plan.target.y], 'target_reference': plan.target.reference,
            'target_source': plan.target.source, 'facing_yaw_rad': plan.target.facing_yaw_rad,
            'keepout_radius_m': plan.keepout_radius_m, 'robot_map': list(robot[:3]),
            'map': {'frame_id': grid.frame_id, 'stamp_ns': grid.stamp_ns, 'resolution': grid.resolution,
                    'width': grid.width, 'height': grid.height,
                    'origin': [grid.origin_x, grid.origin_y, grid.origin_yaw],
                    'snapshot': snapshot},
            'counts': counts, 'ok': plan.ok, 'failure_reason': plan.failure_reason,
            'candidates': [{'id': f'{self._diag_round}:{i}', 'task': [c.task_x, c.task_y],
                            'base': [c.base_x, c.base_y, c.yaw], 'status': c.status, 'reason': c.reason,
                            'reach_m': c.reach_m, 'clearance_m': c.clearance_m,
                            'preference': c.preference_label}
                           for i, c in enumerate(plan.candidates)]})

    def _diag_publish_grid(self, grid):
        """Publish the exact planning grid of this round; returns its identity (or why not).

        Cost: one int8 copy of the cells, one MD5 and one publish (no per-cell Python loop);
        measured offline in the infrastructure report."""
        try:
            import array
            import hashlib
            raw = np.ascontiguousarray(grid.data, dtype=np.int8).tobytes()
            digest = hashlib.md5(raw).hexdigest()
            msg = OccupancyGrid()
            msg.header.frame_id = grid.frame_id
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(int(grid.stamp_ns), 1_000_000_000)
            now = self.get_clock().now().nanoseconds
            msg.info.map_load_time.sec, msg.info.map_load_time.nanosec = divmod(int(now), 1_000_000_000)
            msg.info.resolution = float(grid.resolution)
            msg.info.width, msg.info.height = int(grid.width), int(grid.height)
            msg.info.origin.position.x, msg.info.origin.position.y = float(grid.origin_x), float(grid.origin_y)
            msg.info.origin.orientation.z = math.sin(grid.origin_yaw / 2.0)
            msg.info.origin.orientation.w = math.cos(grid.origin_yaw / 2.0)
            msg.data = array.array('b', raw)
            self.planning_grid_publisher.publish(msg)
            return {'published': True, 'md5_int8': digest, 'planning_stamp_ns': now,
                    'topic': PLANNING_GRID_TOPIC}
        except Exception as exc:
            return {'published': False, 'error': str(exc)}

    def _diag_new_batch(self, queue):
        self._diag_end_batch('next_batch')
        try:
            self._diag_batch += 1
            self._diag_batch_open = (self._diag_batch, self._monotonic(), self.get_clock().now().nanoseconds)
        except Exception:
            return
        self._diag('route_batch', lambda: {
            'candidate_ids': [self._diag_candidate(c) for c in queue], 'size': len(queue),
            'preference': queue[0].preference_label if queue else None,
            'start_monotonic_s': self._diag_batch_open[1]})

    def _diag_end_batch(self, reason):
        """Close the open route batch (if any) with its duration in monotonic and node time."""
        try:
            opened, self._diag_batch_open = self._diag_batch_open, None
        except Exception:
            return
        if opened is None:
            return
        self._diag('route_batch_end', lambda: {
            'batch': opened[0], 'reason': reason, 'start_monotonic_s': opened[1],
            'duration_monotonic_s': self._monotonic() - opened[1],
            'duration_sim_s': (self.get_clock().now().nanoseconds - opened[2]) * 1e-9})

    def _diag_route_deadline(self, context):
        self._diag('route_evaluation_deadline', lambda: {
            'context': context, 'timeout_s': self.parking_path_batch_timeout_s,
            'deadline_monotonic_s': self._path_batch_deadline,
            'note': 'one shared deadline for the route evaluation of this planning round: the planning '
                    'call time + timeout_s, renewed once if post-planning motion settlement was awaited; '
                    'not renewed per batch or per class'})

    def _diag_route_request(self, candidate, robot):
        """Start of one route check: its candidate, goal, start and both clocks."""
        try:
            self._diag_path_t0[id(candidate)] = (self.get_clock().now().nanoseconds,
                                                 self._monotonic())
            self._diag_inflight = candidate
        except Exception:
            pass
        self._diag('route_check_request', lambda: {
            'candidate_id': self._diag_candidate(candidate), 'preference': candidate.preference_label,
            'check_index': self.parking_plan.paths_checked,
            'request_deadline_monotonic_s': self._path_request_deadline,
            'request_timeout_s': self.parking_path_timeout_s,
            'start_map': list(robot[:3]),
            'preparking_goal_map': list(preparking_pose(
                candidate.base_x, candidate.base_y, candidate.yaw,
                self.execution.limits.preparking_offset_m)),
            'final_pose_map': [candidate.base_x, candidate.base_y, candidate.yaw]})

    def _diag_route_result(self, candidate, outcome, reason, route=None):
        """End of one route check: outcome and duration in simulation and monotonic time.
        outcome: valid | rejected | goal_rejected | cancelled | late_discarded | timeout_enforced |
        abandoned_stale | acceptance_unknown | result_unknown | result_unavailable | transport_failed."""
        try:
            if self._diag_inflight is candidate:
                self._diag_inflight = None
        except Exception:
            pass

        def build():
            t0 = self._diag_path_t0.get(id(candidate))
            return {'candidate_id': self._diag_candidate(candidate), 'outcome': outcome,
                    'reason': reason,
                    'duration_sim_s': None if t0 is None else
                    (self.get_clock().now().nanoseconds - t0[0]) * 1e-9,
                    'duration_monotonic_s': None if t0 is None else self._monotonic() - t0[1],
                    'path_length_m': candidate.path_length_m,
                    'route_map': None if route is None else _diag_route(route)}
        self._diag('route_check_result', build)

    def _diag_revalidation(self, context, reason):
        """Record a periodic route revalidation only when its result or state changes."""
        try:
            sel = None if self.parking_plan is None else self.parking_plan.selected
            key = (self.state, self._diag_candidate(sel), reason)
            if key == self._diag_last_revalidation:
                return
            self._diag_last_revalidation = key
        except Exception:
            return
        self._diag('route_revalidation', lambda: {
            'context': context, 'candidate_id': key[1], 'result': reason or 'valid'})

    def _diag_veto(self, context, reason, result):
        """A motion veto at its decision time, with the inputs of the check that made it.

        scan_age_s and odometry_twist are the values of the latest clearance check
        (_lidar_clearance); when the veto reason is a missing or stale input they may
        belong to an earlier check and are flagged by inputs_from_this_check=False."""
        def build():
            fresh = isinstance(result, ClearanceResult)
            robot = self._current_robot_pose()
            return {'context': context, 'reason': reason, 'generation': self._nav_goal_generation,
                    'inputs_from_this_check': fresh,
                    'nearest_return_m': result.nearest_m if fresh else None,
                    'g1_gap_m': result.g1_gap_m if fresh else None,
                    'points': result.points if fresh else None,
                    'vetoing_return_base': (list(result.vetoed_by[0:2]) if fresh and result.vetoed_by
                                            else None),
                    'vetoing_route_pose_map': (None if not fresh or not result.vetoed_by
                                               or result.vetoed_by[2] is None
                                               else list(result.vetoed_by[2])),
                    'scan_age_s': getattr(self, '_diag_scan_age_s', None),
                    'odometry_twist': list(getattr(self, '_diag_twist', ()) or ()) or None,
                    'robot_map': None if robot is None else list(robot[:3]),
                    'candidate_id': self._diag_candidate(
                        None if self.parking_plan is None else self.parking_plan.selected)}
        self._diag('motion_veto', build)

    def _diag_goal_purpose(self, passage_leg):
        """What a navigation goal is for, from the mission's own state (read only)."""
        if passage_leg:
            return 'passage_leg'
        if self.state == MissionState.NAVIGATING_TO_PREPARKING:
            return 'preparking'
        if self.state == MissionState.NAVIGATING_TO_PARKING:
            return 'final'
        if self._departure_route is not None:
            after_parking = (self.state == MissionState.RETURNING_TO_START and self._parking_failure is None
                             and self.search_recovery is None)
            return 'departure_after_parking' if after_parking else 'departure_recovery'
        if self._step_back_route is not None:
            return 'step_back'
        if self.state == MissionState.RETURNING_TO_OBSERVATION:
            return 'reobservation'
        if self.state == MissionState.RETURNING_TO_START:
            return ('return_after_interaction' if self._parking_failure is None and self.search_recovery is None
                    else 'guarded_return')
        return self.state.name.lower()

    def _diag_candidate(self, candidate):
        """A stable identifier '<planning round>:<index in the plan>' for a candidate, or None."""
        try:
            index = getattr(self, '_diag_ids', {}).get(id(candidate))
            return None if index is None else f'{self._diag_round}:{index}'
        except Exception:
            return None

    @staticmethod
    def _valid_guard_status(payload) -> bool:
        if not isinstance(payload, dict):
            return False
        bool_fields = (
            'pause_requested',
            'handoff_safe',
            'goal_pending',
            'goal_active',
            'cancellation_overdue',
        )
        return (
            all(type(payload.get(field)) is bool for field in bool_fields)
            and isinstance(payload.get('cancellation'), str)
        )

    def try_plan_parking(self, now_s: float, *, now_ns: int | None = None) -> None:
        """Plan once from fresh inputs; wait for missing inputs up to a bounded timeout."""

        with self._lock:
            if self.state != MissionState.G1_LOCALIZED or not self.parking_planning_enabled:
                return
            now_ns = self.get_clock().now().nanoseconds if now_ns is None else int(now_ns)
            position = self.target_position
            target = None if position is None else TargetReference(
                x=position.map_x_m, y=position.map_y_m, frame_id=self.map_frame,
                stamp_ns=position.last_stamp_ns, reference=position.reference,
                is_foot_midpoint=position.is_foot_midpoint, source=position.source,
                facing_yaw_rad=self._facing_yaw_rad(), facing_sectors_rad=self.facing_sectors_rad,
                heading_margin_rad=self.heading_margin_rad, direction_ranking=self.direction_ranking)
            try:
                grid = None if self.latest_map is None else self._planning_grid(self.latest_map)
            except ValueError as exc:
                self._fail_planning('parking_inputs_invalid', f'map_invalid: {exc}')
                return
            # TF arrives on its own thread; its newest sample can be ahead of
            # this callback's /clock sample. Request our actual snapshot time
            # first. The fallback still passes the unchanged future/age checks.
            robot = self._frame_pose(self.base_frame, Time(nanoseconds=now_ns))
            if robot is None:
                robot = self._current_robot_pose(with_stamp=True)
            reasons = validate_inputs(
                target, grid, robot, now_ns=now_ns, map_frame=self.map_frame,
                max_target_age_s=self.parking_max_target_age_s,
                max_map_age_s=self.parking_max_map_age_s,
                max_pose_age_s=self.parking_max_pose_age_s)
            if reasons:
                # A stale or wrong-frame target cannot improve by waiting.
                waitable = {'map_unavailable', 'map_stale', 'robot_pose_unavailable',
                            'robot_pose_stale'}
                expired = self._deadline_expired(self._planning_deadline_s, 'parking inputs')
                if set(reasons) <= waitable and not expired:
                    # Waiting is not an error; report it without raising an issue.
                    self.get_logger().debug(f'Parking inputs pending: {reasons}')
                    self._publish_state(', '.join(reasons), event='planning_pending')
                    return
                self._fail_planning('parking_inputs_invalid',
                                    ', '.join(reasons) + (self._phase_note() if expired else ''))
                return

            approach = self.approach_pose or robot[:3]
            # The rays follow on the next tick: planning must stay short of the odometry
            # age that restarts motion settlement, or the target expires before driving.
            plan = plan_parking(grid, target, self.planner_config, approach, rays=False)
            self._path_approach = approach   # the classes of this plan's route search
            self._exclude_failed_directions(plan)
            self.parking_plan = plan
            self._plan_rays_grid = grid
            self._planning_deadline_s = None
            # A later exploration checkpoint needs poses no attempt has considered yet.
            self._g1_planned_cells |= {
                (round(c.task_x / grid.resolution), round(c.task_y / grid.resolution))
                for c in plan.candidates if c.status in ('valid', 'selected')}
            counts = plan.counts()
            self._diag_new_round(plan, grid, robot, counts)
            if not plan.ok:
                self._fail_planning(plan.failure_reason, f'no feasible parking pose: {counts}')
                return
            # The geometric selection is provisional, not a path-feasible selection.
            if plan.selected is not None:
                plan.selected.status = 'valid'
            plan.selected = None
            plan.ok = False
            if target.facing_yaw_rad is not None:
                self._g1_best_planned_rank = min(self._g1_best_planned_rank, min(
                    preference(c.task_x, c.task_y, target, None)[0]
                    for c in plan.candidates if c.status == 'valid'))
                if self._maybe_explore_around_g1('better-ranked parking poses are still unmapped'):
                    return
            self._planning_snapshot = PlanningSnapshot(robot, self._target_map_odom)
            if self._target_map_odom is None:
                self._fail_planning('parking_tf_unavailable', 'source-time map-to-odom unavailable')
                return
            self._path_groups = candidate_groups(plan, approach, self.path_candidates_per_class)
            self._path_class = None
            self._path_queue = []
            self._path_valid = []
            self._paths = {}
            self._path_batch_deadline = now_s + self.parking_path_batch_timeout_s
            self._diag_route_deadline('geometric candidates ready')
            self._clear_recoverable_issue()
            self.get_logger().info(f'Geometric parking candidates ready: {counts}')
            self.get_logger().info('Valid parking poses by class, in checking order: ' + (', '.join(
                f"{e['class']} {e['valid']}" for e in route_search_summary(plan, approach)) or 'none'))
            self._transition(
                MissionState.PARKING_CANDIDATES_READY,
                'geometric candidates generated; path feasibility pending')
            # Geometry runs synchronously: odometry may be queued while this
            # callback works. Yield and require new real stop evidence if stale.
            if not self.motion.ready(self.get_clock().now().nanoseconds, self._monotonic()):
                self._motion_deadline_s = self._phase_deadline(self.motion_settlement_timeout_s)
                self.get_logger().info(
                    'Waiting for fresh post-planning odometry before path evaluation')
                return
            self._mark_motion_evidence()
            self._transition(MissionState.EVALUATING_PARKING_PATHS,
                             'bounded sequential ComputePathToPose evaluation; no driving')
            self._next_path(now_ns=now_ns)

    def _fail_planning(self, code: str, reason: str) -> None:
        # Recorded before the existing handling decides between more exploration, recovery
        # after an incomplete search, a return without parking, or terminal failure.
        if getattr(self, '_diag_inflight', None) is not None:
            self._diag_route_result(self._diag_inflight,
                                    'timeout_enforced' if code == 'planner_timeout' else 'abandoned_planning_failed',
                                    f'{code}: {reason}')
        self._diag_end_batch(f'planning_failure:{code}')
        self._diag('planning_failure', lambda: {
            'code': code, 'reason': reason,
            'incomplete_search': code in _INCOMPLETE_SEARCH_FAILURES,
            'explorable': code in _EXPLORABLE_PLANNING_FAILURES,
            'paths_checked': None if self.parking_plan is None else self.parking_plan.paths_checked})
        if code in _EXPLORABLE_PLANNING_FAILURES and self._maybe_explore_around_g1(
                f'{code}: {reason}'):
            return
        if code in _INCOMPLETE_SEARCH_FAILURES and self._recover_from_incomplete_search(code, reason):
            return
        if code in _EXPLORABLE_PLANNING_FAILURES and self._return_without_parking(code, reason):
            return
        self.last_issue = MissionIssue(FailureClass.TERMINAL, code, reason)
        self._invalidate_path_requests()
        self._planning_deadline_s = None
        if self.parking_plan is not None:
            self.parking_plan.ok = False
            self.parking_plan.selected = None
            self.parking_plan.selected_path = None
            self.parking_plan.failure_reason = code
        if code in _DRAWN_PLANNING_FAILURES and self.parking_plan is not None:
            self._publish_parking_markers()
        else:
            self.parking_marker_publisher.publish(clear_markers())
        self.get_logger().error(f'Parking planning failed [{code}]: {reason}')
        self._transition(MissionState.PARKING_PLANNING_FAILED, reason)

    def _return_without_parking(self, code, reason):
        """No safe pose exists: go back to the saved start through the guarded return
        (``_begin_safe_return``) and report the original code. False, for a plain planning
        failure, when driving is off or Nav2 may still own a goal."""
        if (not self.parking_navigation_enabled or self.start_pose is None
                or self._nav_goal_generation is not None or self.search_recovery is not None):
            return False
        self._invalidate_path_requests()
        self._planning_deadline_s = None
        if self.parking_plan is not None:
            plan = self.parking_plan
            plan.ok, plan.selected, plan.selected_path, plan.failure_reason = False, None, None, code
            self._publish_parking_markers()
        self._parking_failure = f'{code}: {reason}'
        if self._parking_attempts:
            self._parking_failure = (f'no alternative after {self._parking_attempts} parking attempts, '
                                     f'directions that failed excluded: {self._parking_failure}')
        self._begin_safe_return(code, reason, 'No feasible parking pose')
        return True

    def _recover_from_incomplete_search(self, code, reason):
        """A route search cut short by its deadline or its route-check budget says nothing about
        whether a parking pose exists: stop checking, then return home once only if that is
        shown safe (``_check_timeout_return``), else stay stopped. Either way the mission fails
        under the search's own code (``_INCOMPLETE_SEARCH_FAILURES``). False when driving is
        off: the plain planning failure stands and nothing moves."""
        if not self.parking_navigation_enabled or self.search_recovery is not None:
            return False
        issue = _INCOMPLETE_SEARCH_FAILURES[code]
        self._invalidate_path_requests()
        self._planning_deadline_s = None
        if self.parking_plan is not None:
            plan = self.parking_plan
            plan.ok, plan.selected, plan.selected_path = False, None, None
            plan.failure_reason = code
            self._publish_parking_markers()
        self._parking_failure = f'{issue}: {reason}'
        self._begin_safe_return(issue, reason, 'Parking route search incomplete')
        return True

    def _begin_safe_return(self, issue, reason, headline, *, cancel_owned=False):
        """The guarded return home after a failed mission (incomplete route search, no feasible
        parking pose, G1 not found): confirm the stop, then fresh scans and odometry, Nav2
        ready, the robot outside G1's protected region and a route home Nav2 plans now
        (``_check_timeout_return``); only then the collision-monitored return. Otherwise
        nothing moves. The mission fails under ``issue`` whether or not it returns. With
        ``cancel_owned`` (a failed parking leg) the leg's own goal is cancelled first and the
        stop is confirmed only after Nav2 releases it; near G1 the checked straight departure
        comes first (``_depart_after_stop``), then a fresh stop and these checks."""
        self._parking_failure_code = issue
        self.search_recovery = {'code': issue, 'outcome': None, 'reason': reason}
        self.get_logger().error(f'{headline} [{issue}]: {reason}; returning home only if the '
                                'robot is stopped, its sensors are fresh and a route home exists')
        if self.start_pose is None:
            self._timeout_return_refused('start pose unavailable')
        elif self._nav_goal_generation is not None and not cancel_owned:
            self._timeout_return_refused('a navigation goal may still be executing')
        else:
            self._timeout_return_pending = True
            self._start_return(f'{issue}: {reason}; confirming the stop and a safe route home',
                               stop_first=True)

    def _timeout_return_refused(self, problem):
        """No return home after the incomplete search: nothing is commanded, nothing retried."""
        self._timeout_return_pending = False
        self._home_route_deadline_s = None
        self._home_route_token += 1
        recovery = self.search_recovery
        recovery['outcome'] = f'not started: {problem}'
        self.last_issue = MissionIssue(FailureClass.TERMINAL, recovery['code'],
                                       f'{recovery["reason"]}; return home not '
                                       f'started: {problem}; remaining stopped')
        self.get_logger().error(f'Return home after {recovery["code"]} not started: {problem}; '
                                'the robot stays stopped')
        planning = MissionState.PARKING_PLANNING_FAILED in _ALLOWED_TRANSITIONS.get(self.state, ())
        self._transition(MissionState.PARKING_PLANNING_FAILED if planning and self.state
                         != MissionState.RETURNING_TO_START else MissionState.MISSION_FAILED,
                         f'{recovery["code"]}; return home not safe: {problem}; remaining stopped')

    def _inside_g1_protection(self, robot):
        """Why the robot may not take a Nav2 route home from here: its footprint is inside a
        known G1's keep-out, where only the checked straight departure may move it (a failed
        final leg departs first, ``_depart_after_stop``). The pre-parking pose the departure
        ends at lies outside it (0.40 m from G1 against 0.29 m). None otherwise."""
        position = self.target_position
        if position is None:
            return None
        target = TargetReference(position.map_x_m, position.map_y_m, self.map_frame, 0,
                                 position.reference, position.is_foot_midpoint, '')
        keepout = keepout_radius_m(target, self.planner_config)
        polygon = rotated_footprint_vertices(self.planner_config.footprint, *robot)
        gap = float(points_to_polygon_distance([target.x], [target.y], polygon)[0])
        if gap < keepout:
            return (f'g1_protected_region: footprint {gap:.2f} m from G1, inside its '
                    f'{keepout:.2f} m keep-out; only the straight departure may leave it')
        return None

    def _timeout_return_sensors(self):
        """Why the scans, odometry or robot pose cannot support the return now, or None."""
        target = self.target_position
        g1 = (target.map_x_m, target.map_y_m) if target is not None else (1e9, 1e9)
        check = self._lidar_clearance(lambda _robot: [], g1, 0.0)
        reason = check.reason if isinstance(check, ClearanceResult) else check
        return None if reason is None else f'lidar_clearance: {reason}'

    def _check_timeout_return(self):
        """Stopped after the incomplete route search: fresh scans and odometry with nothing in the
        stopping margin, both Nav2 action servers up, then a route home that Nav2 can plan
        now. Only then the existing collision-monitored return starts."""
        problem = self._timeout_return_sensors()
        if problem is None and not (self.compute_path_client.server_is_ready()
                                    and self.navigation_client.server_is_ready()):
            problem = 'nav2_unavailable: planner or navigate_to_pose server not ready'
        robot = None if problem else self._current_robot_pose()
        if problem is None and robot is None:
            problem = 'robot_pose_unavailable'
        if problem is None:
            problem = self._inside_g1_protection(robot)
        if problem:
            self._timeout_return_refused(problem)
            return
        start = self.start_pose.pose
        request = ComputePathToPose.Goal()
        request.goal = self._pose_stamped(start.position.x, start.position.y, _yaw(start.orientation))
        request.start = self._pose_stamped(*robot)
        request.use_start = True
        request.planner_id = self.planner_id
        self._home_route_token += 1
        token = self._home_route_token
        self._home_route_deadline_s = self._monotonic() + self.parking_path_timeout_s
        try:
            future = self.compute_path_client.send_goal_async(request)
        except Exception as exc:
            self._timeout_return_refused(f'home_route_unavailable: {exc}')
            return
        future.add_done_callback(lambda f: self._home_route_accepted(f, token))

    def _home_route_accepted(self, future, token):
        with self._lock:
            if (token != self._home_route_token or not self._timeout_return_pending
                    or self.state != MissionState.RETURNING_TO_START):
                return   # superseded, cancelled or already decided
            try:
                handle = future.result()
            except Exception as exc:
                self._timeout_return_refused(f'home_route_unavailable: {exc}')
                return
            if not handle.accepted:
                self._timeout_return_refused('home_route_unavailable: request rejected')
                return
            handle.get_result_async().add_done_callback(lambda f: self._home_route_result(f, token))

    def _home_route_result(self, future, token):
        with self._lock:
            if (token != self._home_route_token or not self._timeout_return_pending
                    or self.state != MissionState.RETURNING_TO_START):
                return   # superseded, cancelled or already decided
            self._home_route_deadline_s = None
            try:
                wrapped = future.result()
                status, path = wrapped.status, wrapped.result.path
            except Exception as exc:
                self._timeout_return_refused(f'home_route_unavailable: {exc}')
                return
            if status != GoalStatus.STATUS_SUCCEEDED or not path.poses:
                self._timeout_return_refused(
                    f'home_route_unavailable: status={status}, error_code={wrapped.result.error_code}')
                return
            problem = self._timeout_return_sensors()   # still fresh now that it will move
            if problem:
                self._timeout_return_refused(problem)
                return
            self._timeout_return_pending = False
            self.search_recovery['outcome'] = 'returning'
            code = self.search_recovery['code']
            self.get_logger().info(f'Route home found ({len(path.poses)} poses); returning to start '
                                   f'after {code}')
            self._publish_state(f'{code}: stopped, sensors fresh, route home found; '
                                'returning to start', event='search_recovery')
            self._send_shared_return()

    def _current_robot_pose(self, *, with_stamp: bool = False):
        pose = self._frame_pose(self.base_frame, Time())
        return pose if with_stamp or pose is None else pose[:3]

    def _map_odom(self, stamp=None):
        return self._frame_pose(self.odom_frame, stamp if stamp is not None else
                                Time(nanoseconds=self.get_clock().now().nanoseconds))

    def _recent_map_odom(self, now_ns):
        """map->odom at ``now_ns``, else the newest transform within the pose-age bound.

        slam_toolbox may not have published a transform for the exact current
        time yet; one such miss must not abort an otherwise valid plan.
        """
        pose = self._map_odom(Time(nanoseconds=now_ns))
        if pose is None:
            pose = self._frame_pose(self.odom_frame, Time())
            if pose is not None and not 0 <= (now_ns - pose[3]) * 1e-9 <= self.parking_max_pose_age_s:
                pose = None
        return pose

    def _frame_pose(self, frame, stamp):
        try:
            transform = self.tf_buffer.lookup_transform(self.map_frame, frame, stamp)
        except TransformException:
            return None
        t, q = transform.transform.translation, transform.transform.rotation
        values = (t.x, t.y, t.z, q.x, q.y, q.z, q.w)
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in values) or norm < 1e-9:
            return None
        x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        pose = (float(t.x), float(t.y), yaw)
        stamp = transform.header.stamp
        return pose + (int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec),)

    def _on_odometry(self, msg):
        with self._lock:
            self._execution_odometry = msg
            self._execution_odom_received_s = self._monotonic()
            if self.execution.state == ExecutionState.IDLE and self.state not in (
                                  MissionState.SETTLING_MOTION, MissionState.LOCALIZE_G1,
                                  MissionState.RETURNING_TO_OBSERVATION,
                                  MissionState.G1_LOCALIZED, MissionState.PARKING_CANDIDATES_READY,
                                  MissionState.EVALUATING_PARKING_PATHS,
                                  MissionState.PARKING_PATH_FEASIBLE) + _PARKING_DRIVE_STATES:
                return
            t = msg.twist.twist
            self.motion.observe((t.linear.x, t.linear.y, t.linear.z,
                                 t.angular.x, t.angular.y, t.angular.z),
                                Time.from_msg(msg.header.stamp).nanoseconds,
                                self.get_clock().now().nanoseconds, self._monotonic(),
                                frame_valid=(msg.child_frame_id == self.base_frame and
                                             msg.header.frame_id == self.odom_frame))

    def _prepare_stage(self, request, response):
        with self._lock:
            if self.state != MissionState.PARKING_PATH_FEASIBLE:
                response.success, response.message = False, 'no current path-feasible parking selection'
                return response
            final = self.execution.state == ExecutionState.READY_FOR_FINAL
            response.success = self.stage_paths.request(final=final)
            response.message = self.stage_paths.reason
            self._publish_state(response.message, event='stage_path_preparation')
            return response

    def _safety_intervention(self):
        reason = self.safety_monitor.intervention(self.get_clock().now().nanoseconds,
            self._monotonic(), self.execution.goal_uuid if self.execution.busy else None)
        if reason:
            if self.execution.busy or self.execution.state == ExecutionState.PREPARED:
                self.execution.cancel(reason)
            if self.stage_paths.busy:
                self.stage_paths.cancel(reason)

    def _on_stop_lock(self, topic, msg):
        with self._lock:
            self.safety_monitor.observe_lock(topic, msg.data,
                self.get_clock().now().nanoseconds, self._monotonic())
            self._safety_intervention()

    def _on_command_evidence(self, topic, msg):
        with self._lock:
            self.safety_monitor.observe_command(topic, msg,
                self.get_clock().now().nanoseconds, self._monotonic())
            self._safety_intervention()

    def _on_platform_stop(self, msg):
        with self._lock:
            self.safety_monitor.observe_stop_status(msg, self._monotonic())
            if (msg.needs_reset or not msg.stop_power_status) and self.execution.busy:
                self.execution.cancel('stop_loop_fault')

    def _on_navigation_status(self, topic, msg):
        with self._lock:
            self.safety_monitor.observe_action_status(topic, msg,
                self.get_clock().now().nanoseconds, self._monotonic())
            self._safety_intervention()

    def _read_safety_service(self, name, client, request, decode):
        if self._probe_inflight.get(name) or not client.service_is_ready():
            return
        deadline = self._monotonic() + 2.0
        self._probe_inflight[name] = True
        try:
            future = client.call_async(request)
        except Exception:
            self._probe_inflight[name] = False
            self._probe_values.pop(name, None)
            return

        def done(f):
            with self._lock:
                self._probe_inflight[name] = False
                try:
                    value = decode(f.result()) if self._monotonic() < deadline else None
                except Exception:
                    value = None
                now_ns, wall_s = self.get_clock().now().nanoseconds, self._monotonic()
                self._probe_values[name] = (value, now_ns, wall_s)
                if name == 'platform':
                    self.safety_monitor.observe_controller(value is True, now_ns, wall_s)
                    if value is not True and self.execution.busy:
                        self.execution.cancel('platform_controller_fault_or_unavailable')
                self._publish_state('read-only safety evidence updated', event='safety_probe')
        future.add_done_callback(done)

    def _poll_safety_evidence(self, wall_s):
        if wall_s - self._last_probe_s < 1.0:
            return
        self._last_probe_s = wall_s
        self._read_safety_service('platform', self._platform_client, ListControllers.Request(),
            lambda r: any(c.name == 'platform_velocity_controller' and c.state == 'active'
                          for c in r.controller))
        req = GetParameters.Request(names=list(GOAL_CHECKER_PARAMETERS))
        self._read_safety_service('checker', self._checker_client, req,
            lambda r: dict(zip(GOAL_CHECKER_PARAMETERS,
                              (parameter_value_to_python(v) for v in r.values))))
        self._read_safety_service('checker_lifecycle', self._checker_lifecycle_client,
            GetState.Request(), lambda r: r.current_state.id == 3)

    def _goal_checker_diagnostic(self):
        now_ns, wall_s = self.get_clock().now().nanoseconds, self._monotonic()
        for key in ('checker', 'checker_lifecycle'):
            item = self._probe_values.get(key)
            if (item is None or not 0 <= wall_s - item[2] <= 1.5
                    or not 0 <= (now_ns - item[1])*1e-9 <= 1.5):
                return 'parking_goal_checker_evidence_unknown_or_stale'
        if self._probe_values['checker_lifecycle'][0] is not True:
            return 'parking_controller_not_active'
        values = self._probe_values['checker'][0]
        return goal_checker_reason(values or {}, self.execution.limits.xy_tolerance_m,
                                    self.execution.limits.yaw_tolerance_rad,
                                    general=self._shared_goal_tolerance)

    def _execution_safety_check(self, ctx, moving):
        reason = target_execution_reason(ctx.plan.target) or self._parking_bt_diagnostic()
        if reason:
            return reason
        reason = self.safety_monitor.check(ctx, self.planner_config, moving=moving,
            own_goal=self.execution.goal_uuid if self.execution.busy else None)
        return reason or self._goal_checker_diagnostic()

    def _parking_bt_diagnostic(self):
        identity, reason = parking_tree_identity(self.execution.behavior_tree, self.planner_id)
        if reason:
            return reason
        if self._parking_bt_identity is None or identity != self._parking_bt_identity:
            return 'parking_bt_changed_restart_and_requalify'
        return None

    def _publish_keepout_mask(self):
        if self.parking_plan is None or self.latest_map is None:
            return
        plan = self.parking_plan
        if plan.target is None or not 0 <= (self.get_clock().now().nanoseconds - plan.target.stamp_ns)*1e-9 <= self.parking_max_target_age_s:
            return  # Retain the last mask; never clear protection on target loss.
        try:
            grid = GridSnapshot.from_msg(self.latest_map)
            if grid.frame_id != self.map_frame:
                return
            key = (plan.target, grid.origin_x, grid.origin_y, grid.origin_yaw,
                   grid.resolution, grid.width, grid.height, plan.keepout_radius_m)
            if key == self._mask_key:
                return
            msg = keepout_mask(grid, plan.target, plan.keepout_radius_m)
        except ValueError:
            return
        info = CostmapFilterInfo()
        info.header = msg.header
        info.type, info.base, info.multiplier = 0, 0.0, 1.0
        info.filter_mask_topic = self.resolve_topic_name('parking/g1_keepout_mask')
        self.mask_publisher.publish(msg)
        self.mask_info_publisher.publish(info)
        self._mask_key = key

    def _execution_context(self):
        try:
            grid = None if self.latest_map is None else GridSnapshot.from_msg(self.latest_map)
        except ValueError:
            grid = None
        now_ns = self.get_clock().now().nanoseconds
        target_robot = None
        if self.parking_plan is not None and self.parking_plan.target is not None:
            target_robot = self._frame_pose(self.base_frame,
                Time(nanoseconds=self.parking_plan.target.stamp_ns))
        return ExecutionContext(
            plan=self.parking_plan, grid=grid,
            robot=self._current_robot_pose(with_stamp=True),
            map_odom=self._map_odom(Time(nanoseconds=now_ns)),
            snapshot=self._planning_snapshot, motion=self.motion,
            now_ns=now_ns, wall_s=self._monotonic(), safety=self.execution_safety,
            path_request_unresolved=self._path_busy or bool(getattr(self, 'stage_paths', None)
                and self.stage_paths.busy), map_frame=self.map_frame,
            odom_frame=self.odom_frame, base_frame=self.base_frame,
            odometry=self._execution_odometry,
            odometry_received_s=self._execution_odom_received_s, target_robot=target_robot)

    def prepare_parking_navigation(self, path_result=None, *, final=False):
        """Accept a terminal stage ComputePathToPose result; never invent a route."""
        with self._lock:
            if self.state != MissionState.PARKING_PATH_FEASIBLE:
                return False
            ready = self.execution.prepare(path_result, final=final)
            self.get_logger().info(
                f'Parking execution preparation: {self.execution.reason}; no goal sent')
            self._publish_state(self.execution.reason, event='execution_preparation')
            return ready

    def request_parking_navigation(self):
        """Explicit internal request, never called by a timer or launch action.

        A future trusted safety adapter and separately qualified stage path are
        mandatory even when the execution parameter is enabled.
        """
        with self._lock:
            if self.state != MissionState.PARKING_PATH_FEASIBLE:
                return False
            return self.execution.start()

    def _execution_changed(self):
        self.get_logger().info(
            f'Parking execution: {self.execution.state.name}; {self.execution.reason}')
        if (self.execution.state == ExecutionState.FAILED
                and self.state == MissionState.PARKING_PATH_FEASIBLE):
            self.last_issue = MissionIssue(FailureClass.TERMINAL,
                'parking_execution_failed', self.execution.reason)
            if self.parking_plan is not None:
                self.parking_plan.ok = False
                self.parking_plan.selected = None
                self.parking_plan.selected_path = None
                self.parking_plan.failure_reason = 'parking_execution_failed'
            self.parking_marker_publisher.publish(clear_markers())
            self._transition(MissionState.PARKING_EXECUTION_FAILED, self.execution.reason)
        self._publish_state(self.execution.reason, event='parking_execution')

    def _on_collision_state(self, msg):
        with self._lock:
            self.execution.collision_state(msg.action_type,
                self.get_clock().now().nanoseconds, self._monotonic())

    def _log_motion_restarts(self, wall_s):
        """While the mission waits for stop evidence, say why it restarted: at most one
        line per 2 s, and only when it restarted since the last line. Diagnostics only."""
        total = self.motion.restart_total
        if total == self._motion_log_total or wall_s - self._motion_log_s < 2.0:
            return
        waiting = (self.state in _STOP_EVIDENCE_STATES or self._return_after_stop
                   or self._departure_stopping or self._retry_after_stop or self._step_back_stopping)
        summary = self.motion.summary()
        if not waiting or not summary:
            return
        self._motion_log_total, self._motion_log_s = total, wall_s
        self.get_logger().info(f'Stationary evidence restarted ({self.state.name}): {summary}')

    def _mark_motion_evidence(self):
        """A plan stays valid only while no motion fault follows this point."""
        self._motion_fault_mark = self.motion.faults
        self._motion_restart_s = None

    def _begin_parking_when_stationary(self, now_ns=None):
        # Driving needs complete stationary evidence, not just an unfaulted restart.
        now_ns = self.get_clock().now().nanoseconds if now_ns is None else now_ns
        if self.motion.ready(now_ns, self._monotonic()):
            self._begin_parking_navigation()

    def _plan_invalid_reason(self, now_ns=None):
        now_ns = self.get_clock().now().nanoseconds if now_ns is None else now_ns
        wall_s = self._monotonic()
        if self.motion.ready(now_ns, wall_s):
            self._motion_restart_s = None
        elif self.motion.faults != self._motion_fault_mark:
            # Name the fault itself: by now later samples may read as collecting again.
            return f'motion_evidence_lost: motion fault {self.motion.describe(self.motion.last_fault)}'
        else:
            # Synchronous path checks can delay odometry callbacks past the
            # evidence window; the interval then restarts without any motion.
            # Wait a bounded time for it to complete instead of discarding the plan.
            # The interval accumulates in simulated time, so the allowance is a
            # settlement budget on phase time like every other one (P2).
            if self._motion_restart_s is None:
                self._motion_restart_s = self._phase_deadline(self.motion_settlement_timeout_s)
            elif self._deadline_expired(self._motion_restart_s, 'motion evidence restart'):
                return (f'motion_evidence_lost: restart allowance of '
                        f'{self.motion_settlement_timeout_s:.1f} s expired without motion; '
                        f'now {self.motion.explain()}{self._phase_note()}')
        plan = self.parking_plan
        if plan is None:
            return 'plan_unavailable'
        try:
            grid = None if self.latest_map is None else self._planning_grid(self.latest_map)
        except ValueError as exc:
            return f'map_invalid: {exc}'
        robot = self._current_robot_pose(with_stamp=True)
        # TF keeps updating on its own thread while this node's clock callback can
        # wait behind a path check; stamps that far ahead are not future data.
        reasons = validate_inputs(plan.target, grid, robot, now_ns=now_ns,
                                  map_frame=self.map_frame, max_target_age_s=self.parking_max_target_age_s,
                                  max_map_age_s=self.parking_max_map_age_s,
                                  max_pose_age_s=self.parking_max_pose_age_s,
                                  clock_skew_s=self.parking_max_pose_age_s)
        if reasons:
            return ', '.join(reasons)
        reason = self._planning_snapshot.changed(
            robot, self._recent_map_odom(now_ns),
            self.parking_max_frame_shift_m, self.parking_max_frame_yaw_rad)
        if reason:
            return reason
        # Revalidate the selected route against the latest map, including same-stamp changes.
        if plan.selected is not None and plan.selected_path is not None:
            # Reused while the route, its map cells and the robot pose are unchanged
            # (RouteCheckCache); SLAM's updates elsewhere in the map do not sweep again.
            return self._route_check.check(plan.selected_path, plan.selected, robot, grid,
                                           plan.target, self.planner_config, plan.keepout_radius_m,
                                           occupied=self._start_footprint_poses(),
                                           sweep=path_rejection)
        return None

    def _draw_plan_rays(self):
        grid, self._plan_rays_grid = self._plan_rays_grid, None
        plan = self.parking_plan
        plan.radial_rays = radial_profile(grid, plan.target, self.planner_config, plan.candidates)
        if plan.ok or plan.failure_reason is None or plan.failure_reason in _DRAWN_PLANNING_FAILURES:
            self._publish_parking_markers()

    def _publish_parking_markers(self):
        self.parking_marker_publisher.publish(plan_markers(
            self.parking_plan, self.planner_config, self.get_clock().now().to_msg()))

    def _next_path(self, now_ns=None):
        if self.state != MissionState.EVALUATING_PARKING_PATHS or self._path_busy:
            return
        reason = self._plan_invalid_reason(now_ns)
        if reason:
            self._fail_planning('parking_plan_invalidated', reason)
            return
        budget_spent = self.parking_plan.paths_checked >= self.path_check_budget
        # A safe route in hand is not risked on the rest of its batch: no new check
        # starts unless it can finish (one request timeout) before the batch deadline.
        late = (self._path_valid and self._path_batch_deadline is not None
                and self._monotonic() + self.parking_path_timeout_s > self._path_batch_deadline)
        if not self._path_queue or budget_spent or late:
            if self._path_valid:
                # Every higher class was checked in full; this is the best class with a route.
                self._diag_end_batch('selection' if not (budget_spent or late) else
                                     'selection_budget_spent' if budget_spent else 'selection_deadline_near')
                robot_now = self._current_robot_pose()
                selected, tie_break = select_path_candidate_explained(
                    self._path_valid, self.parking_plan.resolution_m,
                    None if robot_now is None else robot_now[:2], self.parking_plan.reach_tie_m)
                plan = self.parking_plan
                plan.selected, plan.selected_path, plan.ok = selected, self._paths[id(selected)], True
                selected.status = 'selected'
                reason = self._plan_invalid_reason(now_ns)
                self._diag('route_revalidation', lambda: {
                    'context': 'selection', 'candidate_id': self._diag_candidate(selected),
                    'result': reason or 'valid'})
                if reason:
                    self._fail_planning('parking_plan_invalidated', reason)
                    return
                self._diag('candidate_selected', lambda: {
                    'candidate_id': self._diag_candidate(selected),
                    'preference': selected.preference_label,
                    'direction_order': self.direction_ranking.describe(),
                    'tie_break': tie_break,
                    'final_pose_map': [selected.base_x, selected.base_y, selected.yaw],
                    'task_map': [selected.task_x, selected.task_y],
                    'preparking_pose_map': list(preparking_pose(
                        selected.base_x, selected.base_y, selected.yaw,
                        self.execution.limits.preparking_offset_m)),
                    'planned_reach_m': selected.reach_m, 'clearance_m': selected.clearance_m,
                    'path_length_m': selected.path_length_m,
                    'feasible_ids': [self._diag_candidate(c) for c in self._path_valid],
                    'route_search': route_search_summary(plan, self._path_approach),
                    'validated_route_map': _diag_route(plan.selected_path),
                    'validated_route_note': ('ComputePathToPose path to the pre-parking pose with '
                                             'the straight final connector appended (_path_result)')})
                self._publish_parking_markers()
                self.get_logger().info(
                    f'Path-feasible parking pose selected: x={selected.base_x:.3f}, '
                    f'y={selected.base_y:.3f}, yaw={selected.yaw:.3f}, '
                    f'path_length={selected.path_length_m:.3f} m, {selected.preference_label}')
                self.get_logger().info(f'Route search by class: {self._route_search_text()}')
                if selected.preference_label.startswith('g1_'):
                    self.get_logger().info(
                        f'Parking at {selected.preference_label}: within the reach band; nothing '
                        "here verifies that G1's hands can reach the rear bin from this side")
                else:
                    self.get_logger().info(
                        f'Parking at {selected.preference_label}: G1-relative ranking unavailable '
                        f'({self._heading_unavailable_reason()}); ranked by the approach '
                        "direction, not labelled as G1's right or left")
                self._transition(MissionState.PARKING_PATH_FEASIBLE,
                                 'path-feasible snapshot selected')
                if not self.parking_navigation_enabled:
                    self.prepare_parking_navigation()
                else:
                    self._begin_parking_when_stationary(now_ns)
                return
            if budget_spent:
                # A class with goals left unchecked is not shown blocked, and lower
                # classes were never compared with it: no pose is selected.
                self._diag_end_batch('route_budget_exhausted')
                self._fail_planning('route_budget_exhausted',
                    f'route check budget of {self.path_check_budget} spent before any safe '
                    f'route; untested poses remain: {self._route_search_text()}')
                return
            if not self._path_groups:
                self._diag_end_batch('bounded_search_exhausted')
                self._fail_planning('bounded_search_exhausted',
                    f'no safe route to any valid pose: {self._route_search_text()}')
                return
            self._path_queue = list(self._path_groups.pop(0))
            self._diag_new_batch(self._path_queue)
            first = self._path_queue[0]
            label = ranking_key(first.task_x, first.task_y, self.parking_plan.target,
                                self._path_approach)[1]
            if label != self._path_class:
                if self._path_class is not None:
                    self.get_logger().info(
                        f'No safe route in {self._path_class}; checking {label} next. '
                        f'Route search so far: {self._route_search_text()}')
                self._path_class = label
        if not self.compute_path_client.server_is_ready():
            return
        candidate = self._path_queue.pop(0)
        robot = self._current_robot_pose(with_stamp=True)
        request = ComputePathToPose.Goal()
        # Plan the route actually driven: Nav2 to pre-parking, then straight in.
        request.goal = self._pose_stamped(*preparking_pose(
            candidate.base_x, candidate.base_y, candidate.yaw,
            self.execution.limits.preparking_offset_m))
        request.start = self._pose_stamped(*robot[:3])
        request.use_start = True
        request.planner_id = self.planner_id
        self._path_busy = True
        self._path_request_deadline = self._monotonic() + self.parking_path_timeout_s
        generation = self._path_generation
        self.parking_plan.paths_checked += 1
        self.get_logger().info(f'Checking parking path {self.parking_plan.paths_checked} '
                               f'({candidate.preference_label}): '
                               f'x={candidate.base_x:.3f}, y={candidate.base_y:.3f}')
        self._diag_route_request(candidate, robot)
        try:
            future = self.compute_path_client.send_goal_async(request)
        except Exception as exc:
            self._path_busy = False
            self._diag_route_result(candidate, 'transport_failed', str(exc))
            self._fail_planning('planner_transport', str(exc))
            return
        future.add_done_callback(lambda f: self._path_goal_response(f, generation, candidate, robot))

    def _route_search_text(self):
        plan = self.parking_plan
        if plan is None:
            return 'no plan'
        return describe_route_search(route_search_summary(plan, self._path_approach))

    def _heading_unavailable_reason(self):
        if not self.target_orientation_enabled:
            return 'target_orientation_enabled is false'
        quality = self.target_heading_quality
        return 'G1 heading unknown' if quality is None else f'G1 heading {quality.status}'

    def _start_footprint_poses(self):
        """The saved mission start: the robot stood there, so its footprint held no obstacle."""
        return () if self.start_pose is None else (pose_xyyaw(self.start_pose.pose),)

    def _pose_stamped(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return msg

    def _path_goal_response(self, future, generation, candidate, robot):
        with self._lock:
            try:
                handle = future.result()
            except Exception as exc:
                # Acceptance is unknown: retain unresolved ownership, do not send another request.
                self._diag_route_result(candidate, 'acceptance_unknown', str(exc))
                if generation == self._path_generation:
                    self._fail_planning('planner_acceptance_unknown', str(exc))
                return
            if not handle.accepted:
                self._path_busy = False
                if generation == self._path_generation:
                    candidate.path_status, candidate.path_reason = 'rejected', 'goal_rejected'
                    self._diag_route_result(candidate, 'rejected', 'goal_rejected')
                    self._publish_parking_markers()
                return
            self._path_handle = handle
            try:
                result_future = handle.get_result_async()
                result_future.add_done_callback(
                    lambda f: self._path_result(f, generation, candidate, robot, handle))
            except Exception as exc:
                self._diag_route_result(candidate, 'result_unavailable', str(exc))
                if generation == self._path_generation:
                    self._fail_planning('planner_result_unavailable', str(exc))
                return
            if generation != self._path_generation or self.state != MissionState.EVALUATING_PARKING_PATHS:
                self._cancel_path_request()

    def _path_result(self, future, generation, candidate, robot, handle):
        with self._lock:
            if handle is not self._path_handle:
                return
            try:
                wrapped = future.result()
                if wrapped.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                                           GoalStatus.STATUS_CANCELED):
                    raise ValueError('nonterminal path result')
            except Exception as exc:
                self._diag_route_result(candidate, 'result_unknown', str(exc))
                if generation == self._path_generation:
                    self._fail_planning('planner_result_unknown', str(exc))
                return
            self._path_handle = None
            self._path_busy = self._path_cancel_requested = False
            if generation != self._path_generation or self.state != MissionState.EVALUATING_PARKING_PATHS:
                self._diag_route_result(candidate, 'cancelled' if wrapped.status == GoalStatus.STATUS_CANCELED
                                        else 'abandoned_stale', f'status {wrapped.status}; superseded request')
                return
            if (self._monotonic() >= self._path_request_deadline or
                    self._monotonic() >= self._path_batch_deadline):
                self._diag_route_result(candidate, 'late_discarded', 'result after its deadline')
                self._fail_planning('planner_timeout', 'late ComputePathToPose result discarded')
                return
            reason = self._plan_invalid_reason()
            if reason:
                self._fail_planning('parking_plan_invalidated', reason)
                return
            result = wrapped.result
            reason = None
            route = None
            if wrapped.status != GoalStatus.STATUS_SUCCEEDED or result.error_code != 0:
                reason = f'nav2_status_{wrapped.status}_error_{result.error_code}: {result.error_msg}'
            elif not result.path.poses:
                reason = 'empty_path'
            else:
                # Append the straight final approach so the swept-footprint and
                # keep-out checks cover the whole driven route to the parking pose.
                route = deepcopy(result.path)
                route.poses.append(self._pose_stamped(candidate.base_x, candidate.base_y,
                                                      candidate.yaw))
                grid = self._planning_grid(self.latest_map)
                path_stamp = Time.from_msg(result.path.header.stamp).nanoseconds
                now = self.get_clock().now().nanoseconds
                if path_stamp > now or now - path_stamp > int(self.parking_max_pose_age_s * 1e9):
                    reason = 'path_timestamp'
                else:
                    reason = path_rejection(route, candidate, robot, grid, self.parking_plan.target,
                                            self.planner_config, self.parking_plan.keepout_radius_m,
                                            occupied=self._start_footprint_poses(),
                                            heading_envelope_rad=self.parking_route_heading_envelope_rad)
            candidate.path_status = 'rejected' if reason else 'valid'
            candidate.path_reason = reason
            if reason:
                self.get_logger().info(f'Parking path rejected ({candidate.preference_label}): {reason}')
            else:
                candidate.path_length_m = path_length(route)
                self._path_valid.append(candidate)
                self._paths[id(candidate)] = route
            self._diag_route_result(candidate, 'cancelled' if wrapped.status == GoalStatus.STATUS_CANCELED
                                    else 'rejected' if reason else 'valid', reason, route)
            self._publish_parking_markers()
            # The existing control timer sends the next request: no callback recursion.

    def _cancel_path_request(self):
        if self._path_handle is not None and not self._path_cancel_requested:
            self._diag('route_check_cancel_request', lambda: {
                'candidate_id': self._diag_candidate(self._diag_inflight)})
            self._path_cancel_requested = True
            try:
                self._path_handle.cancel_goal_async()
            except Exception as exc:
                self.get_logger().error(f'Path cancellation unresolved: {exc}')

    def _invalidate_path_requests(self):
        self._path_generation += 1
        self._cancel_path_request()
        self._path_groups, self._path_queue, self._path_valid = [], [], []

    def destroy_node(self):
        self._invalidate_path_requests()
        if self.state in _PARKING_DRIVE_STATES or self._nav_goal_generation is not None:
            self._stop_parking_navigation()
        if self._nav_goal_generation is not None:
            self.get_logger().error('Shutting down before Nav2 confirmed a terminal NavigateToPose '
                                    'result; cancellation was requested but not confirmed')
        self.stage_paths.cancel('manager_shutdown')
        if self.execution.busy:
            self.execution.cancel('manager_shutdown')
        if self.tf_listener is not None:
            # Join the dedicated TF executor before destroying the ROS context.
            self.tf_listener.executor.shutdown()
            self.tf_listener.dedicated_listener_thread.join()
            self.tf_listener.unregister()
            self.tf_listener.node.destroy_node()
            self.tf_listener = None
        return super().destroy_node()

    # Original mission tail: pre-parking -> final -> stop and wait -> return to start.

    def _begin_parking_navigation(self):
        self._parking_attempts += 1
        self._arrival_corrections = 0
        self._transition(MissionState.NAVIGATING_TO_PREPARKING,
                         f'path-feasible parking pose selected; parking attempt '
                         f'{self._parking_attempts}/{self.parking_max_attempts}')
        # The original parked with a 0.08 m / 0.12 rad goal checker; the shared
        # profile is far looser, so tighten it for the two parking legs only.
        limits = self.execution.limits
        self._set_goal_tolerance((limits.xy_tolerance_m, limits.yaw_tolerance_rad),
                                 self._send_preparking_goal)

    def _send_preparking_goal(self, ok):
        if not ok:
            self._parking_navigation_failed('goal_checker_tolerance_not_applied')
            return
        self._driven_route = None
        sel = self.parking_plan.selected
        pose = preparking_pose(sel.base_x, sel.base_y, sel.yaw,
                               self.execution.limits.preparking_offset_m)
        if self.parking_execute_validated_path:
            self._follow_validated_leg('preparking')
            return
        self._send_navigation_goal(pose, self.parking_navigation_timeout_s, protected=True)

    def _send_final_goal(self, ok):
        if not ok:
            self._parking_navigation_failed('final_goal_tolerance_not_applied')
            return
        self._driven_route = None
        sel = self.parking_plan.selected
        if self.parking_execute_validated_path:
            self._follow_validated_leg('final')
            return
        self._send_navigation_goal((sel.base_x, sel.base_y, sel.yaw),
                                   self.parking_navigation_timeout_s)

    def _path_msg(self, poses):
        path = Path()
        path.header.frame_id = self.map_frame
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = [self._pose_stamped(*pose[:3]) for pose in poses]
        return path

    def _follow_validated_leg(self, leg):
        """Validated-path execution: re-check, then send exactly the checked path to FollowPath.

        preparking: the selected route (ComputePathToPose path + straight connector), re-checked
        whole from the robot's current pose on the latest map; its pre-parking part is driven.
        final (and a C7 corrective move): the straight connector from the current pose to the
        parking pose, swept with the held yaw (the connector's measured behaviour).
        Both then need a fresh LiDAR check of the route. Any failure fails the attempt with the
        robot stopped; nothing unchecked is ever sent."""
        plan, sel, robot = self.parking_plan, self.parking_plan.selected, self._current_robot_pose()
        reason, route_msg, drive = None, None, None
        if robot is None or self.latest_map is None:
            reason = 'robot pose or map unavailable'
        else:
            try:
                grid = self._planning_grid(self.latest_map)
            except ValueError as exc:
                grid, reason = None, f'map invalid: {exc}'
            if grid is not None:
                if leg == 'preparking':
                    route_msg = plan.selected_path
                    reason = path_rejection(route_msg, sel, robot, grid, plan.target, self.planner_config,
                                            plan.keepout_radius_m, occupied=self._start_footprint_poses(),
                                            heading_envelope_rad=self.parking_route_heading_envelope_rad)
                    driven = driven_poses(route_msg, sel, robot)
                    pre = preparking_pose(sel.base_x, sel.base_y, sel.yaw, self.execution.limits.preparking_offset_m)
                    drive = [p for p in driven[:-1]]
                    drive[-1] = (pre[0], pre[1], sel.yaw)
                else:
                    drive = self._straight_step(robot, (sel.base_x, sel.base_y, sel.yaw))
                    route_msg = self._path_msg(drive)
                    reason = path_rejection(route_msg, sel, robot, grid, plan.target, self.planner_config,
                                            plan.keepout_radius_m, occupied=self._start_footprint_poses())
        if reason is None:
            check = self._lidar_clearance(lambda _robot: driven_poses(route_msg, sel, _robot)[1:],
                                          (plan.target.x, plan.target.y),
                                          plan.keepout_radius_m - self.final_xy_tolerance_m)
            lidar = check.reason if isinstance(check, ClearanceResult) else check
            reason = None if lidar is None else f'lidar_clearance: {lidar}'
        record = {'leg': leg, 'state': self.state.value, 'result': reason or 'sent',
                  'poses': 0 if drive is None else len(drive),
                  'robot_map': None if robot is None else [round(v, 4) for v in robot[:3]],
                  'heading_envelope_rad': self.parking_route_heading_envelope_rad if leg == 'preparking' else 0.0}
        self._validated_legs.append(record)
        self._diag('validated_leg', lambda: dict(record))
        if reason is not None:
            self.get_logger().error(f'{leg} leg not sent: re-validation failed ({reason})')
            self._parking_navigation_failed(f'route_revalidation_failed: {reason}', stop_first=True)
            return
        if not self.follow_path_client.server_is_ready():
            self._parking_navigation_failed('follow_path server unavailable', stop_first=True)
            return
        self._driven_route = route_msg
        goal = FollowPath.Goal()
        goal.path = self._path_msg(drive)
        goal.controller_id = 'FollowPath'
        self._send_goal(self.follow_path_client, goal, self._phase_deadline(self.parking_navigation_timeout_s),
                        f'FollowPath validated {leg} path ({len(drive)} poses)')

    def _send_observation_goal(self, ok):
        if not ok:
            # Never return loosely: the view, not just the place, must be restored.
            self._navigation_finished(False, 'observation goal tolerance not applied')
            return
        # The step back and departure are straight, LiDAR-watched moves of their own.
        self._send_navigation_goal(self._observation_goal,
                                   self.g1_reobservation_timeout_s if self._step_back_route is not None
                                   else self.parking_navigation_timeout_s,
                                   protected=self._step_back_route is None and self._departure_route is None)

    def _restore_shared_tolerance(self, context):
        def done(ok):
            log = self.get_logger().info if ok else self.get_logger().error
            log(f'Shared goal checker {"restored" if ok else "NOT restored"} after {context}')
        self._set_goal_tolerance(self._shared_goal_tolerance, done)

    def _camera_view(self):
        """(x, y, heading) in the map of the camera's optical axis (+z), or None."""
        return self._camera_view_at(Time())

    def _camera_view_at(self, stamp):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.observation_camera_frame, stamp)
        except TransformException:
            return None
        t, q = transform.transform.translation, transform.transform.rotation
        forward_x = 2.0 * (q.x * q.z + q.w * q.y)
        forward_y = 2.0 * (q.y * q.z - q.w * q.x)
        if math.hypot(forward_x, forward_y) < 0.5:   # not looking horizontally
            return None
        return float(t.x), float(t.y), math.atan2(forward_y, forward_x)

    def _observation_view_failure(self):
        """(code, reason) unless the stopped robot views G1 as intended. A return to the
        observation pose must reproduce that pose (its view was verified before). A turn or
        step chosen from where the robot stood has no such reference: its stopped camera
        must see G1 within the relocalization range instead, wherever Nav2 left it."""
        robot, goal = self._current_robot_pose(), self._observation_goal
        if robot is None:
            return 'observation_pose_unverified', 'robot pose unavailable after the observation return'
        xy = math.hypot(robot[0] - goal[0], robot[1] - goal[1])
        yaw = abs(normalize_angle(robot[2] - goal[2]))
        in_place = goal is not self._observation_pose
        xy_limit, yaw_limit = (limit + allowance for limit, allowance in
                               zip(self.observation_tolerance, _OBSERVATION_STOP_ALLOWANCE))
        if not in_place and (xy > xy_limit or yaw > yaw_limit):
            return ('observation_pose_not_reached',
                    f'stopped {xy:.3f} m / {yaw:.3f} rad from the observation pose '
                    f'(limits {xy_limit:.3f} m / {yaw_limit:.3f} rad)')
        view = self._camera_view()
        if view is None:
            return 'observation_view_unverified', f'{self.observation_camera_frame} transform unavailable'
        target = self.target_position
        if in_place:
            distance = math.hypot(target.map_x_m - view[0], target.map_y_m - view[1])
            low, high = self.g1_reacquire_range_m
            if not low <= distance <= high:
                return ('g1_outside_camera_range',
                        f'stopped {xy:.3f} m from the chosen view, G1 {distance:.2f} m from the '
                        f'camera (usable {low:.1f}-{high:.1f} m)')
        bearing = normalize_angle(math.atan2(target.map_y_m - view[1], target.map_x_m - view[0])
                                  - view[2])
        if abs(bearing) > self.observation_camera_half_view_rad:
            return ('g1_outside_camera_view',
                    f'G1 estimate {bearing:.2f} rad off the camera axis '
                    f'(usable {self.observation_camera_half_view_rad:.2f} rad)')
        self.get_logger().info(f'Observation view verified: {xy:.3f} m / {yaw:.3f} rad from the pose, '
                               f'G1 {bearing:.2f} rad off the camera axis')
        return None

    def _set_goal_tolerance(self, tolerance, on_done):
        """Set the controller's goal checker; ``on_done(ok)`` runs for the current request only."""
        self._nav_generation += 1
        generation, state = self._nav_generation, self.state
        if not self._goal_checker_set_client.service_is_ready():
            on_done(False)
            return
        request = SetParameters.Request()
        request.parameters = [
            Parameter(name=f'{self.goal_checker_plugin}.{name}', value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))
            for name, value in zip(('xy_goal_tolerance', 'yaw_goal_tolerance'), tolerance)]
        self._nav_deadline_s = self._wall_deadline(5.0)   # parameter service: communication
        self._nav_pending_tolerance = on_done
        self._last_goal_tolerance = tuple(float(v) for v in tolerance)

        def done(future):
            with self._lock:
                if generation != self._nav_generation or self.state != state:
                    return
                self._nav_pending_tolerance = None
                try:
                    ok = all(result.successful for result in future.result().results)
                except Exception:
                    ok = False
                on_done(ok)

        self._goal_checker_set_client.call_async(request).add_done_callback(done)

    def _send_navigation_goal(self, pose, timeout_s, *, protected=False):
        """NavigateToPose to ``pose``. ``protected``: the route is planned first and any narrow
        passage on it is crossed with the explorer's protocol (passage_host.py) before the goal
        itself goes out; without one the goal goes out unchanged."""
        if self._nav_goal_generation is not None:
            # Never compete with a goal Nav2 may still be executing.
            self.get_logger().error(f'{self.state.name}: previous NavigateToPose goal not released')
            self._navigation_finished(False, 'previous navigation goal not released')
            return
        if protected and self.passages.enabled:
            self._protected_nav = {'pose': tuple(pose), 'state': self.state,
                                   'deadline': self._phase_deadline(timeout_s)}
            self._nav_deadline_s = self._protected_nav['deadline']
            self.passage_host.tolerance = self._last_goal_tolerance
            if self.passages.navigate(pose[:2], None):
                return
            self._protected_nav = None
            self._navigation_finished(False, 'compute_path_to_pose server unavailable')
            return
        if not self.navigation_client.server_is_ready():
            self._navigation_finished(False, 'navigate_to_pose server unavailable')
            return
        goal = NavigateToPose.Goal()
        goal.pose = self._pose_stamped(*pose)
        self._send_goal(self.navigation_client, goal, self._phase_deadline(timeout_s),
                        f'NavigateToPose x={pose[0]:.3f}, y={pose[1]:.3f}, yaw={pose[2]:.3f}')

    def _send_goal(self, client, goal, deadline_s, label, *, passage_leg=False):
        """Send one goal through the single owned slot (NavigateToPose, or a crossing's
        FollowPath or BackUp leg); its terminal result releases it. ``deadline_s`` is a
        mission-phase Deadline (phase_clock.py)."""
        self._nav_generation += 1
        generation = self._nav_generation
        self._nav_goal_generation, self._nav_handle = generation, None
        self._nav_canceling, self._nav_cancel_deadline_s = False, None
        self._nav_passage_leg, self._nav_cancel_by_passage = passage_leg, False
        self._nav_deadline_s = deadline_s
        self.get_logger().info(f'{self.state.name}: {label}')
        self._diag('navigation_goal', lambda: {
            'generation': generation, 'label': label, 'passage_leg': passage_leg,
            'purpose': self._diag_goal_purpose(passage_leg),
            'action': type(goal).__module__ + '.' + type(goal).__name__,
            'goal_map': (_diag_route([goal.pose])[0] if hasattr(goal, 'pose') else None),
            'path_map': (_diag_route(goal.path) if hasattr(goal, 'path') else None),
            'candidate_id': self._diag_candidate(
                None if self.parking_plan is None else self.parking_plan.selected),
            'departure_route_map': (None if self._departure_route is None
                                    else _diag_route(self._departure_route))})
        try:
            future = client.send_goal_async(goal)
        except Exception as exc:
            # The request may have reached Nav2: the goal stays owned until the cancel deadline.
            self._abandon_navigation(f'goal transport failed: {exc}')
            return
        future.add_done_callback(lambda f: self._navigation_accepted(f, generation))

    # The shared narrow-passage crossing on the mission's own goals (passage_host.py).

    def _send_passage_leg(self, pose, behavior_tree):
        if self._nav_goal_generation is not None or not self.navigation_client.server_is_ready():
            return False
        goal = NavigateToPose.Goal()
        goal.pose = self._pose_stamped(*pose)
        goal.behavior_tree = behavior_tree
        self._send_goal(self.navigation_client, goal, self._protected_nav['deadline'],
                        f'narrow-passage leg NavigateToPose x={pose[0]:.3f}, y={pose[1]:.3f}, yaw={pose[2]:.3f}',
                        passage_leg=True)
        return True

    def _send_passage_action(self, client, goal):
        if self._nav_goal_generation is not None:
            return False
        self._send_goal(client, goal, self._protected_nav['deadline'],
                        f'narrow-passage leg {type(goal).__name__.split("_")[0]}', passage_leg=True)
        return True

    def _passage_final(self):
        """The way is clear of narrow passages (or none was found): the goal itself, unchanged."""
        nav, self._protected_nav = self._protected_nav, None
        if nav is None or self.state != nav['state']:
            return
        if not self.navigation_client.server_is_ready():
            self._navigation_finished(False, 'navigate_to_pose server unavailable')
            return
        goal = NavigateToPose.Goal()
        goal.pose = self._pose_stamped(*nav['pose'])
        pose = nav['pose']
        self._send_goal(self.navigation_client, goal, nav['deadline'],
                        f'NavigateToPose x={pose[0]:.3f}, y={pose[1]:.3f}, yaw={pose[2]:.3f} (after passage checks)')

    def _passage_failed(self, why):
        """The crossing refused or failed: the mission's goal fails with that reason, once Nav2
        has released any leg it was cancelling."""
        nav, self._protected_nav = self._protected_nav, None
        if nav is None or self.state != nav['state']:
            return
        if self._nav_goal_generation is not None:
            self._passage_failure = why
            return
        self._nav_deadline_s = None
        self._navigation_finished(False, f'narrow passage: {why}')

    def _navigation_accepted(self, future, generation):
        with self._lock:
            if generation != self._nav_goal_generation:
                return
            try:
                handle = future.result()
            except Exception as exc:
                self._abandon_navigation(f'goal acceptance unknown: {exc}')
                return
            if handle is None or not handle.accepted:
                self._release_navigation_goal('goal rejected', ok=False)
                return
            self._nav_handle = handle
            handle.get_result_async().add_done_callback(
                lambda f: self._navigation_result(f, generation))
            if self._nav_canceling:
                self._request_navigation_cancel()   # cancelled while acceptance was pending

    def _navigation_result(self, future, generation):
        with self._lock:
            if generation != self._nav_goal_generation:
                return
            try:
                wrapped = future.result()
                status, code = wrapped.status, wrapped.result.error_code
                detail = f'status={status}, error_code={code}, {wrapped.result.error_msg}'
            except Exception as exc:
                status, code, detail = None, None, f'result unavailable: {exc}'
            if status not in _TERMINAL_GOAL_STATUSES:
                # Without a terminal status Nav2 may still be executing the goal.
                self._abandon_navigation(f'navigation result not terminal: {detail}')
                return
            self._release_navigation_goal(
                detail, ok=status == GoalStatus.STATUS_SUCCEEDED and code == 0)

    def _release_navigation_goal(self, detail, *, ok):
        """Nav2 no longer owns the goal; a cancelled goal's outcome is never reported as the leg's."""
        canceling = self._nav_canceling
        passage_leg, by_passage = self._nav_passage_leg, self._nav_cancel_by_passage
        self._diag_released_generation = self._nav_goal_generation   # diagnostic copy (arrival records)
        self._diag('navigation_terminal', lambda: {
            'generation': self._nav_goal_generation, 'detail': detail, 'ok': ok,
            'cancelled': canceling, 'passage_leg': passage_leg})
        self._nav_goal_generation = self._nav_handle = self._nav_cancel_deadline_s = None
        self._nav_canceling = False
        self._nav_passage_leg = self._nav_cancel_by_passage = False
        if passage_leg and (not canceling or by_passage):
            # A crossing leg: its outcome goes back to the crossing, not to the mission's state.
            if self.passages.active:
                self.passages.on_leg_result(GoalStatus.STATUS_SUCCEEDED if ok and not canceling
                                            else GoalStatus.STATUS_CANCELED if canceling
                                            else GoalStatus.STATUS_ABORTED)
            elif self._passage_failure is not None:
                why, self._passage_failure = self._passage_failure, None
                self._nav_deadline_s = None
                self._navigation_finished(False, f'narrow passage: {why}')
            return
        if not canceling:
            self._nav_deadline_s = None
            self._navigation_finished(ok, detail)
            return
        self.get_logger().info(f'Cancelled NavigateToPose released by Nav2: {detail}')
        self._publish_state(f'cancelled navigation goal released: {detail}',
                            event='navigation_released')
        if self.state == MissionState.RETURNING_TO_START and (
                self._return_after_stop or self._departure_stopping):
            self._settle_before_return()
        if self.state == MissionState.RETURNING_TO_OBSERVATION and (
                self._retry_after_stop or self._step_back_stopping or self._departure_stopping):
            self._settle_before_return()
        elif (self.state == MissionState.RETURNING_TO_OBSERVATION
              and self._observation_after_release):
            self._observation_after_release = False
            self._set_goal_tolerance(self.observation_tolerance, self._send_observation_goal)

    def _abandon_navigation(self, detail):
        """Fail the current goal while Nav2 may still own it; nothing new drives before release."""
        if self._nav_canceling:
            return   # the pending cancellation's deadline decides
        if self.state in _PARKING_LEGS:
            self._parking_navigation_failed(detail, stop_first=True)
        else:
            self._cancel_navigation_goal()
            self._navigation_finished(False, detail)

    def _navigation_finished(self, ok, detail):
        sel = self.parking_plan.selected if self.parking_plan is not None else None
        if self.state in _PARKING_LEGS:
            self.get_logger().info(f'LiDAR clearance in {self.state.name}: '
                                   f'{self._clearance_legs.get(self.state.value)}')
        if self.state == MissionState.RETURNING_TO_OBSERVATION:
            if self._departure_route is not None:
                self._end_departure(ok, detail)
                return
            if self._step_back_route is not None:
                self._finish_step_back(ok, detail)
                return
            if self.target_position is None:
                # The turn before the first localization: localize from wherever it stopped.
                if not ok:
                    self.get_logger().warning(f'Turn toward the confirmed G1 detection failed: {detail}; '
                                              'localizing from here')
                self.motion.reset()
                self._motion_deadline_s = self._phase_deadline(self.motion_settlement_timeout_s)
                self._transition(MissionState.SETTLING_MOTION,
                                 'turn toward G1 finished; waiting for physical motion settlement')
                self._restore_shared_tolerance('the turn toward G1')
                return
            if not ok and self._observation_fallback:
                self._fall_back_to_observation_pose(f'turn toward G1 failed: {detail}')
                return
            if not ok and self._give_up_parking('observation_return_failed', detail):
                self._restore_shared_tolerance('the observation return')
                return
            if not ok:
                self.last_issue = MissionIssue(FailureClass.TERMINAL,
                                               'observation_return_failed', detail)
                self._transition(MissionState.MISSION_FAILED,
                                 f'could not return to the G1 observation pose: {detail}')
            else:
                self.motion.reset()
                self._motion_deadline_s = self._phase_deadline(self.motion_settlement_timeout_s)
                self._observation_check_pending = True
                self._transition(MissionState.SETTLING_MOTION,
                                 'observation pose reached; waiting for physical motion settlement')
            # Nav2 released the goal: the tighter checker was for this goal only.
            self._restore_shared_tolerance('the observation return')
            return
        if self.state == MissionState.NAVIGATING_TO_PREPARKING:
            if not ok:
                self._parking_navigation_failed(f'preparking_navigation_failed: {detail}')
                return
            self._record_arrival('preparking', preparking_pose(
                sel.base_x, sel.base_y, sel.yaw, self.execution.limits.preparking_offset_m))
            reason = self._final_pose_reason()
            self._diag('route_revalidation', lambda: {
                'context': 'before_final_leg', 'candidate_id': self._diag_candidate(sel),
                'result': reason or 'valid'})
            if reason:
                self._parking_navigation_failed(f'final_pose_invalid: {reason}')
                return
            self._transition(MissionState.NAVIGATING_TO_PARKING, 'pre-parking pose reached')
            self._set_goal_tolerance(
                (self.final_xy_tolerance_m, self.execution.limits.yaw_tolerance_rad),
                self._send_final_goal)
        elif self.state == MissionState.NAVIGATING_TO_PARKING:
            if not ok:
                self._parking_navigation_failed(f'parking_navigation_failed: {detail}')
                return
            self._record_arrival('parking', (sel.base_x, sel.base_y, sel.yaw))
            # Require fresh evidence that the robot has stopped before the wait.
            self.motion.reset()
            self._parked_settled_ns = None
            self._nav_deadline_s = self._phase_deadline(self.motion_settlement_timeout_s)
            self._transition(MissionState.PARKED, 'final parking pose reached; waiting for stop')
        elif self.state == MissionState.RETURNING_TO_START and self._departure_route is not None:
            self._end_departure(ok, detail)
        elif self.state == MissionState.RETURNING_TO_START:
            if ok:
                start = self.start_pose.pose
                self._record_arrival('start', (start.position.x, start.position.y,
                                               _yaw(start.orientation)))
                if self._parking_failure is None:
                    self._transition(MissionState.MISSION_COMPLETE, 'returned to start pose')
                    return
                if self.search_recovery is not None:
                    self.search_recovery['outcome'] = 'returned home'
                self.last_issue = MissionIssue(FailureClass.TERMINAL, self._parking_failure_code,
                                               self._parking_failure)
                self._transition(MissionState.MISSION_FAILED,
                                 f'returned to start after: {self._parking_failure}')
            else:
                if self.search_recovery is not None:
                    self.search_recovery['outcome'] = f'return failed: {detail}'
                    detail = f'{detail} (after {self._parking_failure})'
                self.last_issue = MissionIssue(FailureClass.TERMINAL,
                                               'return_navigation_failed', detail)
                self._transition(MissionState.MISSION_FAILED, f'return to start failed: {detail}')

    def _poll_parking_navigation(self, now_s):
        if self.state in _PARKING_LEGS and self._check_parking_clearance():
            return
        if getattr(self, '_departure_settling', False):
            self._poll_departure_clearance(now_s)
            return
        if self.state == MissionState.RETURNING_TO_START and self._departure_stopping:
            self._poll_departure_stop(now_s)
            return
        if (self.state == MissionState.RETURNING_TO_START and self._departure_route is not None
                and self._nav_cancel_deadline_s is None and self._check_departure_clearance()):
            return
        if self.state == MissionState.RETURNING_TO_START and self._return_after_stop:
            if self._nav_goal_generation is not None:
                return   # the cancelled leg has not been released by Nav2 yet
            if self.motion.ready(self.get_clock().now().nanoseconds, now_s):
                self._return_after_stop = False
                self._nav_deadline_s = None
                if self._depart_after_stop:
                    self._depart_after_stop = False
                    self._start_departure(self._stop_then_check_return if self._timeout_return_pending
                                          else self._send_shared_return)
                elif self._timeout_return_pending:
                    self._check_timeout_return()
                else:
                    self._send_shared_return()
            elif self._deadline_expired(self._nav_deadline_s, 'stop confirmation after the parking veto'):
                self._return_after_stop = False
                self._nav_deadline_s = None
                if self._timeout_return_pending:
                    self._timeout_return_refused(f'stop not confirmed: {self.motion.explain()}')
                    return
                self.last_issue = MissionIssue(FailureClass.TERMINAL, 'stop_not_confirmed',
                                               self.motion.explain() + self._phase_note())
                self._transition(MissionState.MISSION_FAILED,
                                 f'no confirmed stop after the parking veto: {self.motion.explain()}'
                                 + self._phase_note())
            return
        if self.state == MissionState.RETURNING_TO_START and self._timeout_return_pending:
            if self._home_route_deadline_s is not None and now_s >= self._home_route_deadline_s:
                self._timeout_return_refused('home_route_unavailable: ComputePathToPose deadline expired')
            return
        if self.state == MissionState.PARKED and self._parked_settled_ns is not None:
            now_ns = self.get_clock().now().nanoseconds
            if (now_ns - self._parked_settled_ns) * 1e-9 >= self.parking_wait_s:
                # Leave only on current stop evidence; a restarted interval gets the settlement
                # timeout to complete, as after planning.
                if self.motion.ready(now_ns, now_s):
                    self._departure_wait_deadline_s = None
                    self._diag('wait_end', lambda: {
                        'stop_evidence_at_end': True, 'parked_settled_ns': self._parked_settled_ns,
                        'waited_sim_s': (now_ns - self._parked_settled_ns) * 1e-9})
                    self._start_departure()
                elif self._departure_wait_deadline_s is None:
                    self._departure_wait_deadline_s = self._phase_deadline(self.motion_settlement_timeout_s)
                elif self._deadline_expired(self._departure_wait_deadline_s, 'stop evidence after the parking wait'):
                    self._departure_wait_deadline_s = None
                    self._diag('wait_end', lambda: {
                        'stop_evidence_at_end': False, 'parked_settled_ns': self._parked_settled_ns,
                        'waited_sim_s': (now_ns - self._parked_settled_ns) * 1e-9})
                    self._start_departure()      # fails it: the stop is not confirmed
            return
        if self.state == MissionState.PARKED and self.motion.ready(
                self.get_clock().now().nanoseconds, now_s):
            if self._verify_settled_arrival():
                return
            self._parked_settled_ns = self.get_clock().now().nanoseconds
            self._nav_deadline_s = None
            self.get_logger().info(f'Parked and stopped; waiting {self.parking_wait_s:.1f} s')
            self._publish_state('parked and stopped', event='parking_wait')
            self._diag('stop_confirmed', lambda: {
                'context': 'parked', 'robot_map': list(self._current_robot_pose()[:3]),
                'motion': self.motion.diagnostics()})
            self._diag('wait_start', lambda: {'configured_wait_s': self.parking_wait_s,
                                              'parked_settled_ns': self._parked_settled_ns})
            return
        if not self._deadline_expired(self._nav_deadline_s, f'{self.state.name} navigation'):
            return
        if self._nav_pending_tolerance is not None:
            on_done, self._nav_pending_tolerance = self._nav_pending_tolerance, None
            self._nav_generation += 1   # ignore a late parameter response
            on_done(False)
            return
        detail = f'{self.state.name} deadline expired' + self._phase_note()
        if self.state in _PARKING_LEGS:
            self._abandon_navigation(detail)
            return
        self._cancel_navigation_goal()
        if self.state == MissionState.RETURNING_TO_START:
            self._navigation_finished(False, detail)
        else:
            self._parking_navigation_failed(detail)

    def _parking_navigation_failed(self, reason, *, stop_first=False):
        self._diag('attempt_failed', lambda: {
            'reason': reason, 'leg': self.state.name, 'stop_first': stop_first,
            'max_attempts': self.parking_max_attempts,
            'candidate_id': self._diag_candidate(
                None if self.parking_plan is None else self.parking_plan.selected)})
        # A failed final leg leaves the robot near G1: once it has stopped, the departure
        # takes it straight back out to the pre-parking pose before the retry or return.
        self._depart_after_stop = self.state in (MissionState.NAVIGATING_TO_PARKING, MissionState.PARKED)
        stop_first = stop_first or self._depart_after_stop
        if self._retry_parking(reason, stop_first=stop_first):
            return
        if self._parking_attempts > 1:
            reason = f'parking attempt {self._parking_attempts}/{self.parking_max_attempts}: {reason}'
        self._parking_failure = reason
        self._begin_safe_return('parking_failed', reason, 'Parking failed', cancel_owned=True)

    def _retry_parking(self, reason, *, stop_first):
        """Stop, then relocalize G1 for another attempt that avoids this direction. False for a
        failure that is not specific to the attempt, or when no attempt is left."""
        plan = self.parking_plan
        if (not reason.startswith(_RETRYABLE_PARKING_FAILURES)
                or self._parking_attempts >= self.parking_max_attempts
                or self.state not in _PARKING_LEGS + (MissionState.PARKED,)
                or self._observation_pose is None
                or plan is None or plan.selected is None):
            return False
        sel = plan.selected
        self._failed_bearings.append(math.atan2(sel.task_y - plan.target.y, sel.task_x - plan.target.x))
        # A whole side is shown blocked only by G1's own body there, or by a second failure on
        # it; any other failure only rules out the nearby directions.
        label = sel.preference_label or ''
        on_body = (self._last_veto_xy is not None and math.hypot(
            self._last_veto_xy[0] - plan.target.x, self._last_veto_xy[1] - plan.target.y) <= G1_BODY_RADIUS_M)
        if label.startswith('g1_') and (on_body or label in self._failed_labels):
            self._failed_sides.add(label)
        self._failed_labels.append(label)
        self._last_veto_xy = None
        self.get_logger().warning(
            f'Parking attempt {self._parking_attempts}/{self.parking_max_attempts} failed: {reason}; '
            'stopping, then relocalizing G1 for another direction')
        if not self._transition(
                MissionState.RETURNING_TO_OBSERVATION,
                f'parking attempt {self._parking_attempts} failed: {reason}; stopping before a retry'):
            return False
        self._retry_after_stop = True
        if stop_first:
            self._cancel_navigation_goal()
        if self._nav_goal_generation is None:
            self._settle_before_return()
        return True

    def _poll_retry_stop(self, now_s):
        """After a failed attempt: once Nav2 released the goal and the robot stopped, relocalize."""
        if self._nav_goal_generation is not None:
            return   # the cancelled leg has not been released by Nav2 yet
        if self.motion.ready(self.get_clock().now().nanoseconds, now_s):
            self._diag('stop_confirmed', lambda: {
                'context': 'after_failed_attempt', 'robot_map': list(self._current_robot_pose()[:3]),
                'motion': self.motion.diagnostics(), 'depart_first': self._depart_after_stop})
            self._retry_after_stop = False
            self._nav_deadline_s = None
            then, self._after_stop = self._after_stop or self._send_retry_observation, None
            if self._depart_after_stop:
                self._depart_after_stop = False
                self._start_departure(then)
            else:
                then()
        elif self._deadline_expired(self._nav_deadline_s, 'stop confirmation after the failed attempt'):
            self._retry_after_stop = False
            self._nav_deadline_s = None
            after = ('mapping around G1' if self._after_stop == self._send_relocalization_view
                     else 'the failed parking attempt')
            self._after_stop = None
            self.last_issue = MissionIssue(FailureClass.TERMINAL, 'stop_not_confirmed', self.motion.explain())
            self._transition(MissionState.MISSION_FAILED,
                             f'no confirmed stop after {after}: {self.motion.explain()}')

    def _send_retry_observation(self, note='stopped after the failed attempt', event='parking_retry'):
        goal, how = self._reacquisition_goal()
        self._view_choice = how
        if goal is self._observation_pose and not self._observation_reliable:
            # No usable view from here, and the kept pose never gave a reliable one either.
            detail = (f'{how}; that pose gave no reliable view of G1 '
                      f'({self._observation_view_text()}): not returning there')
            closer = self._closer_view(detail)
            if closer is True or closer == 'deferred':
                return
            self._no_closer_view(detail, closer)
            return
        self._observation_goal = goal
        self._observation_fallback = goal is not self._observation_pose
        self.get_logger().info(f'{note}: {how}')
        self._publish_state(f'{note}; {how}', event=event)
        self._set_goal_tolerance(self.observation_tolerance, self._send_observation_goal)

    def _no_closer_view(self, detail, closer):
        detail = f'{detail}; no closer view: {closer}'
        self.get_logger().error(f'G1 cannot be relocalized: {detail}')
        if self._give_up_parking('g1_relocalization_failed', detail):
            return
        self._fail_terminal('g1_relocalization_failed', detail)

    def _closer_view(self, why):
        """Move to a closer view of G1 (g1_viewpoint.py) along a straight route that is free for
        the swept footprint in the planning grid and clear in both live scans, watched by them
        like the step back. True when started, 'deferred' while the live check waits for
        scans the search itself held up (P7), else why not."""
        context = self._closer_view_candidates()
        if isinstance(context, str):
            return context
        result = self._closer_view_select(context, why)
        if result != 'deferred':
            return result
        now_s = self._monotonic()
        self._closer_view_pending = {'why': why, 'context': context, 'state': self.state,
                                     'since_s': now_s, 'polls': 0, 'searches': 1}
        self.get_logger().warning(
            f'Closer view: live check {context["problem"]} right after the viewpoint search; '
            'judging the same candidates again on fresh scans')
        self._diag('closer_view_deferred', lambda: {'problem': context['problem'],
                                                     'candidates': len(context['candidates'])})
        return 'deferred'

    def _closer_view_candidates(self):
        """The planning-grid part of the closer-view search (blocking): its candidates and the
        inputs they were computed from, or why there are none."""
        if self._viewpoint_moves >= self.g1_viewpoint_max_moves:
            return f'{self._viewpoint_moves} closer-view moves already made'
        robot, view, target = self._current_robot_pose(), self._camera_view(), self.target_position
        if robot is None or view is None or target is None or self.latest_map is None:
            return 'robot pose, camera view, G1 estimate or map unavailable'
        try:
            grid = self._planning_grid(self.latest_map)
        except ValueError as exc:
            return f'map invalid: {exc}'
        reference = TargetReference(
            x=target.map_x_m, y=target.map_y_m, frame_id=self.map_frame, stamp_ns=target.last_stamp_ns,
            reference=target.reference, is_foot_midpoint=target.is_foot_midpoint, source=target.source)
        keepout = keepout_radius_m(reference, self.planner_config)
        polygon = rotated_footprint_vertices(self.planner_config.footprint, *robot[:3])
        gap = float(points_to_polygon_distance([target.map_x_m], [target.map_y_m], polygon)[0])
        route_gap = min(keepout + self.planner_config.min_obstacle_clearance_m, gap - _STEP_BACK_GAP_TOLERANCE_M)
        live_gap = min(keepout - self.final_xy_tolerance_m, gap - _STEP_BACK_GAP_TOLERANCE_M)
        mount = normalize_angle(view[2] - robot[2])
        ahead = math.hypot(view[0] - robot[0], view[1] - robot[1])
        g1 = (target.map_x_m, target.map_y_m)
        candidates = closer_viewpoints(grid, self.planner_config.footprint, self.planner_config.occupied_threshold,
                                       robot, ahead, mount, g1, route_gap, straight_only=not self.passages.enabled)
        if not candidates:
            return 'no viewpoint 1.5-3.0 m from G1 with a known free sight line and a free footprint' + (
                '' if self.passages.enabled else ' and straight route')
        return {'candidates': candidates, 'robot': tuple(robot[:3]), 'view': view, 'g1': g1,
                'target': target, 'map': self.latest_map, 'live_gap': live_gap, 'problem': None}

    def _closer_view_select(self, context, why, *, may_defer=True):
        """The live part: the first candidate whose straight route is clear in current scans,
        else Nav2's route; True when started. 'deferred' when the scans or odometry are only
        stale (``may_defer``); every other refusal is returned as before."""
        candidates, g1, live_gap = context['candidates'], context['g1'], context['live_gap']
        problem, viewpoint, check = None, None, None
        for candidate in [c for c in candidates if c.route is not None][:5]:
            check = self._lidar_clearance(lambda _robot, r=candidate.route: r, g1, live_gap)
            problem = check.reason if isinstance(check, ClearanceResult) else check
            if problem is None:
                viewpoint = candidate
                break
            if not isinstance(check, ClearanceResult):
                break                          # stale or missing scans: no route can pass
        if viewpoint is None and problem is not None and not isinstance(check, ClearanceResult):
            if may_defer and problem.startswith(_CLOSER_VIEW_STALE_REASONS):
                context['problem'] = problem
                return 'deferred'
            return f'lidar_clearance: {problem}'
        if viewpoint is None:
            # No straight route: Nav2 plans the way, any narrow passage crossed by the shared
            # protocol (its live checks included); its own costmaps hold the overhead obstacles.
            viewpoint = next((c for c in candidates if c.route is None), None)
            if viewpoint is None:
                return f'lidar_clearance: {problem}'
        view = context['view']
        self._viewpoint_moves += 1
        before = math.hypot(g1[0] - view[0], g1[1] - view[1])
        by = 'straight' if viewpoint.route is not None else 'Nav2, narrow passages protected'
        how = (f'moving to a closer view of G1 {viewpoint.step_m:.2f} m away ({by}; camera '
               f'{viewpoint.camera_range_m:.1f} m from it, {before:.2f} m now; move '
               f'{self._viewpoint_moves}/{self.g1_viewpoint_max_moves})')
        self.g1_reobservation = {
            'trigger': why, 'started': True, 'outcome': None, 'purpose': 'closer view', 'route': by,
            'camera_range_before_m': round(before, 2), 'camera_range_planned_m': viewpoint.camera_range_m,
            'position_before': [round(g1[0], 3), round(g1[1], 3)]}
        if viewpoint.route is not None:
            self._step_back_route, self._step_back_g1_gap_m = viewpoint.route, live_gap
        self._observation_goal, self._observation_fallback = viewpoint.pose, False
        self._view_choice = how
        self.get_logger().info(f'No reliable view of G1: {how}')
        self._publish_state(how, event='g1_viewpoint')
        self._set_goal_tolerance(self.observation_tolerance, self._send_observation_goal)
        return True

    def _closer_view_inputs_changed(self, context):
        """Why the candidates no longer fit the current inputs, or None."""
        robot, target = self._current_robot_pose(), self.target_position
        if robot is None or target is None:
            return 'robot pose or G1 estimate unavailable'
        r0 = context['robot']
        if (math.hypot(robot[0] - r0[0], robot[1] - r0[1]) > _CLOSER_VIEW_POSE_TOLERANCE[0]
                or abs(normalize_angle(robot[2] - r0[2])) > _CLOSER_VIEW_POSE_TOLERANCE[1]):
            return 'robot moved'
        if target is not context['target'] or (target.map_x_m, target.map_y_m) != context['g1']:
            return 'G1 estimate changed'
        if self.latest_map is not context['map']:
            return 'map updated'
        return None

    def _poll_closer_view(self, now_s):
        """P7: re-judge a deferred closer view on scans delivered since the search, against
        current inputs. Fresh and clear: start it. Inputs changed: search once more. Still
        stale after the bound: the terminal refusal it would have been without the wait."""
        pending = self._closer_view_pending
        if self.state != pending['state'] or self._nav_goal_generation is not None:
            self._closer_view_pending = None
            return
        pending['polls'] += 1
        why, context = pending['why'], pending['context']
        bound_reached = ((pending['polls'] >= _CLOSER_VIEW_FRESH_MIN_POLLS
                          and now_s - pending['since_s'] > 2.0 * self.clearance_limits.scan_max_age_s)
                         or pending['polls'] >= _CLOSER_VIEW_FRESH_MAX_POLLS)
        changed = self._closer_view_inputs_changed(context)
        if changed is not None:
            if pending['searches'] >= 2:
                self._closer_view_pending = None
                self._no_closer_view(why, f'{changed} while waiting for fresh scans')
                return
            fresh = self._closer_view_candidates()      # blocking again: judged on a later tick
            pending['searches'] += 1
            if isinstance(fresh, str):
                self._closer_view_pending = None
                self._no_closer_view(why, fresh)
                return
            fresh['problem'] = f'search repeated ({changed})'
            pending['context'], pending['since_s'], pending['polls'] = fresh, now_s, 0
            return
        result = self._closer_view_select(context, why, may_defer=not bound_reached)
        if result == 'deferred':
            return
        self._closer_view_pending = None
        self._diag('closer_view_rejudged', lambda: {
            'polls': pending['polls'], 'searches': pending['searches'],
            'waited_s': round(now_s - pending['since_s'], 3),
            'result': 'started' if result is True else result})
        if result is not True:
            self._no_closer_view(why, f'{result} (after {pending["polls"]} checks over '
                                      f'{now_s - pending["since_s"]:.2f} s for fresh scans)')

    def _send_relocalization_view(self):
        self._send_retry_observation('stopped after mapping around G1', 'relocalization')

    def _stop_then_check_return(self):
        """After the departure from G1 on a failed mission: a fresh confirmed stop, then the
        guarded return's checks (``_check_timeout_return``)."""
        self._return_after_stop = True
        self._settle_before_return()

    def _send_shared_return(self):
        self._set_goal_tolerance(self._shared_goal_tolerance, self._send_return_goal)

    def _give_up_parking(self, code, reason):
        """A retry cannot proceed: go home and report it, as after the last attempt. False before
        any attempt, with driving off, or while Nav2 may still own a goal."""
        if (self._parking_attempts == 0 or not self.parking_navigation_enabled
                or self.start_pose is None or self._nav_goal_generation is not None
                or self.search_recovery is not None):
            return False
        self._parking_failure = (f'parking attempt {self._parking_attempts}/{self.parking_max_attempts} '
                                 f'not retried: {code}: {reason}')
        self._begin_safe_return('parking_failed', self._parking_failure, 'Parking retry not possible')
        return True

    def _exclude_failed_directions(self, plan):
        """Reject valid candidates near a direction whose parking attempt failed."""
        if not self._failed_bearings and not self._failed_sides:
            return
        for c in plan.candidates:
            bearing = math.atan2(c.task_y - plan.target.y, c.task_x - plan.target.x)
            if c.status in ('valid', 'selected') and any(
                    abs(normalize_angle(bearing - failed)) <= self.parking_retry_exclusion_rad
                    for failed in self._failed_bearings):
                c.status, c.reason = 'rejected', 'failed_attempt_direction'
        # A side shown blocked as a whole goes behind every other side with a valid pose.
        if self._failed_sides and plan.target.facing_yaw_rad is not None:
            label = lambda c: preference(c.task_x, c.task_y, plan.target, None)[1]
            valid = [c for c in plan.candidates if c.status in ('valid', 'selected')]
            if any(label(c) not in self._failed_sides for c in valid):
                for c in valid:
                    if label(c) in self._failed_sides:
                        c.status, c.reason = 'rejected', 'failed_attempt_side'
        # The planner's provisional pick may be among them; it must not be revived below.
        if plan.selected is not None and plan.selected.status == 'rejected':
            plan.selected = None
        if not any(c.status in ('valid', 'selected') for c in plan.candidates):
            plan.ok, plan.selected = False, None
            plan.failure_reason = plan.failure_reason or 'no_valid_candidate'

    def _start_return(self, reason, *, stop_first=False):
        if stop_first:
            # A cancelled leg is not resumed: the return starts only after Nav2 releases
            # the goal and fresh odometry then confirms the stop.
            self._transition(MissionState.RETURNING_TO_START, f'{reason}; stopping before the return')
            self._return_after_stop = True
            self._cancel_navigation_goal()
            if self._nav_goal_generation is None:
                self._settle_before_return()
            return
        self._transition(MissionState.RETURNING_TO_START, reason)
        self._set_goal_tolerance(self._shared_goal_tolerance, self._send_return_goal)

    def _start_departure(self, then=None):
        """Drive straight out to the plan's pre-parking pose, away from G1, then ``then()``:
        after the parked wait (``then`` None: the return), or once stopped after a failed final
        leg (the retry or the return). Checked like the step back (swept planning footprint,
        basket included, on the current map; never nearer G1; fresh scans and odometry,
        nothing on the route) and watched by the parking legs' LiDAR check and a corridor
        around that route. If any of that cannot be shown now, nothing moves: the mission
        fails with the robot stopped where it is."""
        plan, target = self.parking_plan, self.target_position
        sel = None if plan is None else plan.selected
        robot = self._current_robot_pose()
        problem, route = None, None
        if not self.motion.ready(self.get_clock().now().nanoseconds, self._monotonic()):
            problem = f'stop not confirmed: {self.motion.explain()}'
        elif robot is None or sel is None or target is None:
            problem = 'robot pose, parking plan or G1 position unavailable'
        else:
            offset = self._departure_offset(sel, target)
            goal = preparking_pose(sel.base_x, sel.base_y, sel.yaw, offset)
            route = self._straight_step(robot, goal)
            polygon = rotated_footprint_vertices(self.planner_config.footprint, *robot[:3])
            gap = float(points_to_polygon_distance([target.map_x_m], [target.map_y_m], polygon)[0])
            # Never nearer G1 than now; otherwise the parking legs' G1 limits.
            route_gap = min(plan.keepout_radius_m, gap - _STEP_BACK_GAP_TOLERANCE_M)
            live_gap = min(plan.keepout_radius_m - self.final_xy_tolerance_m,
                           gap - _STEP_BACK_GAP_TOLERANCE_M)
            problem = self._step_back_route_problem(route, target, route_gap)
            if problem is None:
                check = self._lidar_clearance(lambda _robot: route,
                                              (target.map_x_m, target.map_y_m), live_gap)
                reason = check.reason if isinstance(check, ClearanceResult) else check
                problem = None if reason is None else f'lidar_clearance: {reason}'
        if problem is not None:
            self.departure = {'outcome': f'not started: {problem}'}
            self.last_issue = MissionIssue(FailureClass.TERMINAL, 'departure_not_safe', problem)
            self.get_logger().error(f'Departure from G1 not started: {problem}; '
                                    'the robot stays stopped where it is')
            self._transition(MissionState.MISSION_FAILED,
                             f'departure from G1 not safe: {problem}; remaining stopped')
            return
        distance = math.hypot(goal[0] - robot[0], goal[1] - robot[1])
        self._diag('departure_connector', lambda: {
            'after': 'parking_wait' if then is None else 'failed_or_vetoed_attempt',
            'start_map': list(robot[:3]), 'goal_map': list(goal[:3]), 'distance_m': distance,
            'route_map': _diag_route(route), 'live_g1_gap_limit_m': live_gap,
            'candidate_id': self._diag_candidate(sel),
            'interaction_radius_m': self.departure_interaction_radius_m,
            'radius_allowance_m': self.departure_radius_allowance_m,
            'goal_g1_gap_m': self._outline_gap(goal, target)})
        self._departure_route, self._departure_goal, self._departure_g1_gap_m = route, goal, live_gap
        self.departure = {'outcome': None, 'distance_m': round(distance, 2)}
        if then is None:
            self._departure_then = self._send_shared_return
            moving = self._transition(MissionState.RETURNING_TO_START,
                                      f'parking wait completed; departing {distance:.2f} m straight '
                                      'away from G1 to the pre-parking pose before the return')
        else:
            self._departure_then, moving = then, True
            self._publish_state(f'stopped near G1; departing {distance:.2f} m straight away from G1 '
                                'to the pre-parking pose first', event='departure')
        if moving:
            limits = self.execution.limits
            self._set_goal_tolerance((limits.xy_tolerance_m, limits.yaw_tolerance_rad),
                                     self._send_departure_goal)

    def _outline_gap(self, pose, target):
        polygon = rotated_footprint_vertices(self.planner_config.footprint, *pose[:3])
        return float(points_to_polygon_distance([target.map_x_m], [target.map_y_m], polygon)[0])

    def _departure_offset(self, sel, target):
        """The straight back-off from the parking pose (along its +x, away from G1): the
        pre-parking offset, extended until the outline is departure_interaction_radius_m +
        departure_radius_allowance_m from G1 (estimate) at the goal; at most 3 m."""
        offset = self.execution.limits.preparking_offset_m
        if self.departure_interaction_radius_m <= 0.0:
            return offset
        # The goal is planned beyond the requirement by the leg's accepted xy error plus a
        # margin: pilot PC01 a03 (2026-12-10) stopped 0.108 m short of a goal 0.067 m beyond
        # it and failed the (unchanged) sustained-clearance check at 0.709 < 0.723 m.
        need = (self.departure_interaction_radius_m + self.departure_radius_allowance_m
                + self.execution.limits.xy_tolerance_m + DEPARTURE_GOAL_MARGIN_M)
        while offset < 3.0 and self._outline_gap(
                preparking_pose(sel.base_x, sel.base_y, sel.yaw, offset), target) < need:
            offset += 0.01
        return round(offset, 3)

    def _send_departure_goal(self, ok):
        if not ok:
            self._end_departure(False, 'departure goal tolerance not applied')
            return
        if self.parking_execute_validated_path and self._departure_route is not None:
            # The departure's straight route was checked when it started (_start_departure):
            # drive exactly it.
            if not self.follow_path_client.server_is_ready():
                self._end_departure(False, 'follow_path server unavailable')
                return
            goal = FollowPath.Goal()
            goal.path = self._path_msg(self._departure_route)
            goal.controller_id = 'FollowPath'
            self._send_goal(self.follow_path_client, goal, self._phase_deadline(self.parking_navigation_timeout_s),
                            f'FollowPath validated departure route ({len(self._departure_route)} poses)')
            return
        self._send_navigation_goal(self._departure_goal, self.parking_navigation_timeout_s)

    def _check_departure_clearance(self):
        """The parking legs' LiDAR check on the departure; on a veto the move is cancelled and
        the mission ends once the robot has stopped. True then."""
        target = self.target_position
        result = self._lidar_clearance(lambda _robot: self._departure_route,
                                       (target.map_x_m, target.map_y_m), self._departure_g1_gap_m)
        reason = result
        if isinstance(result, ClearanceResult):
            reason = result.reason
            self._clearance = result
            leg = self._clearance_legs.setdefault('departure', {
                'checks': 0, 'min_nearest_m': None, 'min_g1_gap_m': None})
            leg['checks'] += 1
            for key, value in (('min_nearest_m', result.nearest_m), ('min_g1_gap_m', result.g1_gap_m)):
                if value is not None and (leg[key] is None or value < leg[key]):
                    leg[key] = round(value, 3)
        problem = None if reason is None else f'lidar_clearance: {reason}'
        robot = self._current_robot_pose()
        if problem is None and robot is not None:
            # Nav2's default tree replans and recovers (spin, back up): leaving the checked
            # route by more than the goal's own tolerance ends the move.
            limits = self.execution.limits
            problem = route_deviation(self._departure_route, robot,
                                      limits.xy_tolerance_m, limits.yaw_tolerance_rad)
        if problem is None:
            return False
        self.get_logger().error(f'Departure veto: {problem}')
        self._diag_veto('departure', problem, result if isinstance(result, ClearanceResult) else None)
        self._cancel_navigation_goal()
        self._end_departure(False, problem)
        return True

    def _end_departure(self, ok, detail):
        """Reached: the existing return follows. Otherwise stop, and fail once the stop is
        confirmed: the robot is not driven again near G1."""
        self._departure_route = None
        self.get_logger().info(f'LiDAR clearance during the departure: {self._clearance_legs.get("departure")}')
        if ok:
            self.departure['outcome'] = 'reached'
            self._record_arrival('departure', self._departure_goal)
            if self.departure_interaction_radius_m > 0.0:
                # Normal navigation resumes only once the robot has stopped outside the
                # interaction region (sustained, not a momentary crossing).
                self._departure_settling = True
                self.motion.reset()
                self._nav_deadline_s = self._phase_deadline(self.motion_settlement_timeout_s)
                return
            then, self._departure_then = self._departure_then, None
            then()
            return
        self._departure_then = None
        self.departure['outcome'] = f'ended early: {detail}'
        self.get_logger().error(f'Departure from G1 ended early: {detail}; stopping')
        self._departure_stopping = True
        if self._nav_goal_generation is None:
            self._settle_before_return()

    def _poll_departure_clearance(self, now_s):
        """After the departure leg: stopped, and the outline outside the interaction region
        (+ allowance) from G1's estimate; then the planned continuation. Otherwise fail stopped."""
        if self._nav_goal_generation is not None:
            return
        if not self.motion.ready(self.get_clock().now().nanoseconds, now_s):
            if self._deadline_expired(self._nav_deadline_s, 'stop confirmation after the departure'):
                self._departure_settling = False
                self.last_issue = MissionIssue(FailureClass.TERMINAL, 'stop_not_confirmed', self.motion.explain())
                self._transition(MissionState.MISSION_FAILED,
                                 f'no confirmed stop after the departure: {self.motion.explain()}')
            return
        self._departure_settling = False
        self._nav_deadline_s = None
        robot, target = self._current_robot_pose(), self.target_position
        need = self.departure_interaction_radius_m + self.departure_radius_allowance_m
        gap = None if robot is None or target is None else self._outline_gap(robot, target)
        self.departure['settled_g1_gap_m'] = None if gap is None else round(gap, 4)
        self._diag('departure_clearance', lambda: {'settled_g1_gap_m': gap, 'required_m': need,
                                                   'ok': gap is not None and gap >= need})
        if gap is None or gap < need:
            self.departure['outcome'] = f'interaction region not left: gap {gap} < {need:.3f} m'
            self.last_issue = MissionIssue(FailureClass.TERMINAL, 'departure_clearance_not_sustained',
                                           self.departure['outcome'])
            self._transition(MissionState.MISSION_FAILED,
                             f'departure from G1: {self.departure["outcome"]}; remaining stopped')
            return
        then, self._departure_then = self._departure_then, None
        then()

    def _poll_departure_stop(self, now_s):
        if self._nav_goal_generation is not None:
            return   # the cancelled departure has not been released by Nav2 yet
        if self.motion.ready(self.get_clock().now().nanoseconds, now_s):
            self._departure_stopping = False
            self._nav_deadline_s = None
            self.last_issue = MissionIssue(FailureClass.TERMINAL, 'departure_failed',
                                           self.departure['outcome'])
            self._transition(MissionState.MISSION_FAILED,
                             f'departure from G1 {self.departure["outcome"]}; stopped there')
        elif self._deadline_expired(self._nav_deadline_s, 'stop confirmation after the departure'):
            self._departure_stopping = False
            self._nav_deadline_s = None
            self.last_issue = MissionIssue(FailureClass.TERMINAL, 'stop_not_confirmed', self.motion.explain())
            self._transition(MissionState.MISSION_FAILED,
                             f'no confirmed stop after the departure ended early: {self.motion.explain()}')

    def _settle_before_return(self):
        self.motion.reset()
        self._nav_deadline_s = self._phase_deadline(self.motion_settlement_timeout_s)

    # Live LiDAR clearance during the two parking legs.

    def _on_scan(self, topic, msg):
        with self._lock:
            self._scans[topic] = (msg, self._monotonic())
            if self.state in _PARKING_LEGS:
                self._check_parking_clearance()
            elif (self.state == MissionState.RETURNING_TO_OBSERVATION
                  and self._step_back_route is not None and self._nav_cancel_deadline_s is None):
                self._check_step_back_clearance()
            elif (self.state in (MissionState.RETURNING_TO_START, MissionState.RETURNING_TO_OBSERVATION)
                  and self._departure_route is not None and self._nav_cancel_deadline_s is None):
                self._check_departure_clearance()

    def _laser_pose(self, frame):
        if frame not in self._laser_in_base:
            try:
                t = self.tf_buffer.lookup_transform(self.base_frame, frame, Time()).transform
            except TransformException:
                return None
            self._laser_in_base[frame] = (t.translation.x, t.translation.y, _yaw(t.rotation))
        return self._laser_in_base[frame]

    def _check_parking_clearance(self):
        """Cancel the leg when the next movement is unsafe; True when it was cancelled."""
        reason, result = self._parking_clearance(), None
        if isinstance(reason, ClearanceResult):
            result, reason = reason, reason.reason
            self._clearance = result
            # Per-leg evidence that the check ran: count and closest distances seen.
            leg = self._clearance_legs.setdefault(self.state.value, {
                'checks': 0, 'min_nearest_m': None, 'min_g1_gap_m': None})
            leg['checks'] += 1
            for key, value in (('min_nearest_m', result.nearest_m), ('min_g1_gap_m', result.g1_gap_m)):
                if value is not None and (leg[key] is None or value < leg[key]):
                    leg[key] = round(value, 3)
        if reason is None:
            return False
        detail = '' if result is None else (
            f' (nearest return {result.nearest_m if result.nearest_m is None else round(result.nearest_m, 3)} m,'
            f' G1 gap {result.g1_gap_m if result.g1_gap_m is None else round(result.g1_gap_m, 3)} m)')
        self.get_logger().error(f'Parking LiDAR veto in {self.state.name}: {reason}{detail}')
        self._diag_veto('parking_leg', reason, result)
        robot = self._current_robot_pose()
        self._last_veto_xy = None
        if result is not None and result.vetoed_by is not None and robot is not None:
            x, y, pose = result.vetoed_by
            c, s = math.cos(robot[2]), math.sin(robot[2])
            self._last_veto_xy = (robot[0] + c * x - s * y, robot[1] + s * x + c * y)
            self.get_logger().error(
                f'Vetoing return at map ({self._last_veto_xy[0]:.3f}, {self._last_veto_xy[1]:.3f}), '
                f'robot {tuple(round(v, 3) for v in robot[:3])}, '
                f'inside the route pose {None if pose is None else tuple(round(v, 3) for v in pose)}')
        self._parking_navigation_failed(f'lidar_clearance: {reason}', stop_first=True)
        return True

    def _parking_clearance(self):
        plan, sel = self.parking_plan, self.parking_plan.selected
        # Without the robot pose driven_poses prepends, so remaining_route locates the
        # robot on the checked route instead of sweeping back to its start. With C6 the
        # route is the validated Nav2 path the controller is following now.
        route = self._driven_route if self._driven_route is not None else plan.selected_path
        return self._lidar_clearance(
            lambda robot: driven_poses(route, sel, robot)[1:],
            (plan.target.x, plan.target.y), plan.keepout_radius_m - self.final_xy_tolerance_m)

    def _lidar_clearance(self, route_from, g1_xy, g1_min_gap_m):
        """A ClearanceResult for the next movement on ``route_from(robot)``, or why it cannot be
        judged: a missing, stale or unplaced scan, no robot pose, or stale odometry."""
        now_ns, now_s = self.get_clock().now().nanoseconds, self._monotonic()
        limit = self.clearance_limits.scan_max_age_s
        xs, ys, age = [], [], 0.0
        for topic in self.parking_lidar_topics:
            entry = self._scans.get(topic)
            if entry is None:
                return f'lidar_unavailable: {topic}'
            scan, received_s = entry
            stamp_age = (now_ns - Time.from_msg(scan.header.stamp).nanoseconds) * 1e-9
            if not -limit <= stamp_age <= limit or now_s - received_s > 2.0 * limit:
                return f'lidar_stale: {topic}'
            laser = self._laser_pose(scan.header.frame_id)
            if laser is None:
                return f'lidar_frame_unavailable: {scan.header.frame_id}'
            px, py = scan_points(scan, laser)
            xs.append(px)
            ys.append(py)
            age = max(age, stamp_age)
        robot = self._current_robot_pose()
        odometry = self._execution_odometry
        if robot is None:
            return 'robot_pose_unavailable'
        if odometry is None or now_s - self._execution_odom_received_s > 2.0 * limit:
            return 'odometry_stale'
        t = odometry.twist.twist
        # Diagnostic copies of this check's inputs, read only by _diag_veto.
        self._diag_scan_age_s = age
        self._diag_twist = (t.linear.x, t.linear.y, t.angular.z)
        return clearance_reason(
            (np.concatenate(xs), np.concatenate(ys)), self.planner_config.footprint,
            (t.linear.x, t.linear.y, t.angular.z), age, robot, route_from(robot),
            g1_xy, g1_min_gap_m, self.safety_monitor.limits, self.clearance_limits)

    def _send_return_goal(self, ok):
        if not ok:
            # Returning with the tighter parking tolerance is slower, not unsafe.
            self.get_logger().warning('Shared goal tolerance not restored before return')
        start = self.start_pose.pose
        self._send_navigation_goal(
            (start.position.x, start.position.y, _yaw(start.orientation)),
            self.return_navigation_timeout_s, protected=True)

    def _cancel_navigation_goal(self, *, by_passage=False):
        """Request cancellation; only the goal's terminal result releases it, within a bounded wait.
        ``by_passage``: the crossing stopping its own leg (it continues); otherwise the mission
        takes Nav2 back and any crossing on the way to its goal is dropped."""
        deadline = self._nav_deadline_s
        if not by_passage and (self.passages.active or self._protected_nav is not None):
            self._protected_nav = self._passage_failure = None
            self.passages.abandon(f'{self.state.name}: the mission cancelled its goal')
        self._nav_generation += 1   # ignore a late goal-checker response
        self._nav_deadline_s = self._nav_pending_tolerance = None
        if by_passage:
            self._nav_deadline_s = deadline     # the goal's own deadline still runs
        if self._nav_goal_generation is None or self._nav_canceling:
            return
        self._nav_cancel_by_passage = by_passage
        self._nav_canceling = True
        self._nav_cancel_deadline_s = self._monotonic() + self.execution.limits.cancellation_timeout_s
        self._request_navigation_cancel()   # deferred to acceptance when no handle exists yet

    def _request_navigation_cancel(self):
        handle, generation = self._nav_handle, self._nav_goal_generation
        self._diag('navigation_cancel_request', lambda: {
            'generation': generation, 'handle_known': handle is not None})
        if handle is None:
            return
        try:
            handle.cancel_goal_async().add_done_callback(
                lambda f: self._navigation_cancel_response(f, generation))
        except Exception as exc:
            self.get_logger().error(f'NavigateToPose cancel request failed: {exc}; '
                                    'awaiting the terminal result')

    def _navigation_cancel_response(self, future, generation):
        with self._lock:
            if generation != self._nav_goal_generation:
                return
            try:
                accepted = bool(future.result().goals_canceling)
            except Exception as exc:
                accepted, note = False, f'cancel response unavailable: {exc}'
            else:
                # A rejection usually means the goal is already finishing.
                note = 'cancel accepted' if accepted else 'cancel rejected'
            # Neither answer releases ownership: only the goal's terminal result does.
            log = self.get_logger().info if accepted else self.get_logger().warning
            log(f'NavigateToPose {note}; awaiting the terminal result')
            self._diag('navigation_cancel_response', lambda: {
                'generation': generation, 'accepted': accepted, 'note': note})

    def _navigation_ownership_unresolved(self, detail):
        """Fail explicitly while keeping the handle, so a late result is still recognised."""
        self._nav_cancel_deadline_s = self._nav_deadline_s = None
        self._return_after_stop = False
        self._request_navigation_cancel()   # one final request; the first may have been lost
        self.get_logger().error(f'Navigation goal ownership unresolved: {detail}')
        self.last_issue = MissionIssue(FailureClass.TERMINAL, 'navigation_cancel_unresolved', detail)
        if self.state in (MissionState.RETURNING_TO_START, MissionState.RETURNING_TO_OBSERVATION):
            self._retry_after_stop = self._step_back_stopping = self._departure_stopping = False
            self._step_back_route = self._departure_route = None
            self._departure_then = None
            self._transition(MissionState.MISSION_FAILED, detail)
        else:
            self._publish_state(detail, event='navigation_ownership')

    def _stop_parking_navigation(self):
        """Cancel the owned goal and restore the shared goal checker (cancel/reset/shutdown)."""
        self._cancel_navigation_goal()
        if self._goal_checker_set_client.service_is_ready():
            self._set_goal_tolerance(self._shared_goal_tolerance, lambda ok: None)

    def _final_pose_reason(self):
        """Recheck the final footprint and G1 keep-out against the latest map before driving.

        G1 is not re-observed while driving, so the localized target keeps its
        planning timestamp; map and robot pose must still be fresh.
        """
        plan = self.parking_plan
        sel = plan.selected
        try:
            grid = None if self.latest_map is None else self._planning_grid(self.latest_map)
        except ValueError as exc:
            return f'map_invalid: {exc}'
        reasons = validate_inputs(plan.target, grid, self._current_robot_pose(with_stamp=True),
                                  now_ns=self.get_clock().now().nanoseconds,
                                  map_frame=self.map_frame, max_target_age_s=math.inf,
                                  max_map_age_s=self.parking_max_map_age_s,
                                  max_pose_age_s=self.parking_max_pose_age_s,
                                  clock_skew_s=self.parking_max_pose_age_s)
        if reasons:
            return ', '.join(reasons)
        polygon = rotated_footprint_vertices(self.planner_config.footprint,
                                             sel.base_x, sel.base_y, sel.yaw)
        reason = footprint_rejection_reason(polygon, grid, self.planner_config.occupied_threshold)
        if reason:
            return f'footprint_{reason}'
        if points_to_polygon_distance([plan.target.x], [plan.target.y], polygon)[0] \
                < plan.keepout_radius_m:
            return 'g1_keepout'
        return None

    def _verify_settled_arrival(self):
        """C7: True when the settled pose took the mission elsewhere (a validated corrective
        move started, or the attempt failed); False when the wait may begin."""
        if not self.parking_verify_settled_arrival:
            return False
        plan, sel, robot = self.parking_plan, self.parking_plan.selected, self._current_robot_pose()
        target = self.target_position
        if robot is None or sel is None or target is None:
            self._parking_navigation_failed('settled_outside_budget: robot pose or plan unavailable')
            return True
        xy = math.hypot(robot[0] - sel.base_x, robot[1] - sel.base_y)
        yaw = abs(normalize_angle(robot[2] - sel.yaw))
        xy_budget, yaw_budget = self.final_xy_tolerance_m, self.execution.limits.yaw_tolerance_rad
        c, s_ = math.cos(robot[2]), math.sin(robot[2])
        task = (robot[0] + c * self.planner_config.task_point_x_base_m - s_ * self.planner_config.task_point_y_base_m,
                robot[1] + s_ * self.planner_config.task_point_x_base_m + c * self.planner_config.task_point_y_base_m)
        reach = math.hypot(task[0] - plan.target.x, task[1] - plan.target.y)
        polygon = rotated_footprint_vertices(self.planner_config.footprint, *robot[:3])
        gap = float(points_to_polygon_distance([plan.target.x], [plan.target.y], polygon)[0])
        within = xy <= xy_budget and yaw <= yaw_budget
        record = {'xy_m': round(xy, 4), 'yaw_rad': round(yaw, 4), 'xy_budget_m': xy_budget,
                  'yaw_budget_rad': yaw_budget, 'within_budget': within,
                  'settled_reach_m': round(reach, 4), 'planned_reach_m': round(sel.reach_m, 4),
                  'settled_g1_gap_m': round(gap, 4), 'keepout_m': round(plan.keepout_radius_m, 4),
                  'corrections_used': self._arrival_corrections}
        self._arrival_errors['parking_settled'] = record
        self._diag('settled_arrival', lambda: dict(record))
        if within:
            return False
        why = (f'settled {xy:.3f} m / {yaw:.3f} rad from the parking pose; the plan reserved '
               f'{xy_budget:.3f} m / {yaw_budget:.3f} rad')
        problem = 'correction budget spent'
        if self._arrival_corrections < self.parking_max_arrival_corrections:
            route = self._straight_step(robot, (sel.base_x, sel.base_y, sel.yaw))
            problem = self._step_back_route_problem(route, target, plan.keepout_radius_m)
            if problem is None:
                check = self._lidar_clearance(lambda _robot: route, (plan.target.x, plan.target.y),
                                              plan.keepout_radius_m - self.final_xy_tolerance_m)
                reason = check.reason if isinstance(check, ClearanceResult) else check
                problem = None if reason is None else f'lidar_clearance: {reason}'
            if problem is None:
                self._arrival_corrections += 1
                self.get_logger().warning(f'{why}: corrective move {self._arrival_corrections}/'
                                          f'{self.parking_max_arrival_corrections} (route and clearance validated)')
                self._diag('arrival_correction', lambda: {'why': why, 'route_poses': len(route)})
                if self._transition(MissionState.NAVIGATING_TO_PARKING,
                                    f'{why}; validated corrective move'):
                    limits = self.execution.limits
                    self._set_goal_tolerance((self.final_xy_tolerance_m, limits.yaw_tolerance_rad),
                                             self._send_final_goal)
                return True
        self.get_logger().error(f'{why}; no corrective move ({problem})')
        self._parking_navigation_failed(f'settled_outside_budget: {why}; {problem}')
        return True

    def _record_arrival(self, label, goal):
        robot = self._current_robot_pose()
        if robot is None:
            return
        xy = math.hypot(robot[0] - goal[0], robot[1] - goal[1])
        yaw = abs(math.atan2(math.sin(robot[2] - goal[2]), math.cos(robot[2] - goal[2])))
        self._arrival_errors[label] = {'xy_m': round(xy, 3), 'yaw_rad': round(yaw, 3)}
        self.get_logger().info(f'Arrived at {label}: error xy={xy:.3f} m, yaw={yaw:.3f} rad')
        self._diag('arrival', lambda: {
            'leg': label, 'generation': getattr(self, '_diag_released_generation', None),
            'goal_map': list(goal[:3]), 'robot_map': list(robot[:3]),
            'reported_error_xy_m': xy, 'reported_error_yaw_rad': yaw,
            'candidate_id': self._diag_candidate(
                None if self.parking_plan is None else self.parking_plan.selected),
            'note': 'mission map-frame estimate after Nav2 success; not independent'})

    # G1-centred mapping: the shared explorer, focused on G1 through explore/focus.

    def _g1_coverage(self):
        """Parking positions left undecided by unknown space, the donut's unknown cells and
        the unknown share of the footprint area, on the SLAM map.

        The donut uses the planner's own cell rule (cell centre within the reach
        band), so it matches the plan's ``donut_unknown``. Computed once per map and G1
        estimate.
        """
        position = self.target_position
        if position is None or self.latest_map is None:
            return None
        key = (position.map_x_m, position.map_y_m, self._facing_yaw_rad())
        cached_map, cached_key, cached = self._g1_coverage_cache
        if cached_map is self.latest_map and cached_key == key:
            return cached
        try:
            grid = self._planning_grid(self.latest_map)
        except ValueError:
            return None
        rows, cols = np.mgrid[0:grid.height, 0:grid.width]
        x, y = grid.cell_centers(cols, rows)
        d = np.hypot(x - position.map_x_m, y - position.map_y_m)
        donut = (d >= self.planner_config.reach_min_m) & (d <= self.planner_config.reach_max_m)
        area = (d > self.planner_config.reach_max_m) & (d <= self.g1_coverage_radius_m)
        if not donut.any():
            return None
        unknown = grid.data < 0
        target = TargetReference(position.map_x_m, position.map_y_m, self.map_frame, 0,
                                 position.reference, position.is_foot_midpoint, '',
                                 self._facing_yaw_rad(), self.facing_sectors_rad,
                                 self.heading_margin_rad, self.direction_ranking)
        coverage = {
            'undecided_positions': undecided_parking_positions(grid, target, self.planner_config),
            'donut_cells': int(np.count_nonzero(donut)),
            'donut_unknown_cells': int(np.count_nonzero(unknown & donut)),
            'footprint_area_unknown_fraction': round(
                float(np.count_nonzero(unknown & area)) / max(1, int(np.count_nonzero(area))), 4),
        }
        self._g1_coverage_cache = (self.latest_map, key, coverage)
        return coverage

    def _maybe_explore_around_g1(self, why='no parking plan yet'):
        """Resume the explorer around G1 for another bounded round, when unknown space
        leaves parking positions undecided and the earlier rounds allow one."""
        if (not self.g1_exploration_enabled or self._g1_exploration_closed
                or self._g1_rounds >= self.g1_exploration_max_rounds
                or self.state not in (MissionState.G1_LOCALIZED,
                                      MissionState.EVALUATING_PARKING_PATHS)):
            return False
        now_s = self._monotonic()
        if (self._g1_exploration_deadline_s is not None
                and self._g1_exploration_deadline_s.expired() is not None):
            return False
        coverage = self._g1_coverage()
        if coverage is None:
            return False
        if coverage['undecided_positions'] == 0:
            if self._g1_rounds == 0:
                self.g1_exploration_result = {
                    'outcome': 'not_needed', 'reason': 'positions_already_decided',
                    'duration_s': 0.0, 'before': coverage, 'after': coverage}
            self.get_logger().info(f'No parking position undecided; no G1 exploration: {coverage}')
            return False
        if not self.resume_client.service_is_ready():
            self.get_logger().warning(
                f'{coverage["undecided_positions"]} parking positions undecided, but no explorer '
                'resume service')
            return False
        self._invalidate_path_requests()
        self._g1_rounds += 1
        self._g1_explorer_resumed = self._g1_frontiers_exhausted = False
        self._g1_exploration_started_s = self._phase_clock.now()
        self._g1_preview_map, self._g1_preview_next_s, self._g1_preview_new = None, now_s, 0
        if not self._g1_explored:
            # The view G1 was first localized from: the fallback for relocalization.
            self._g1_explored = True
            self._observation_pose = self._current_robot_pose()
            self._g1_exploration_deadline_s = self._phase_deadline(self.g1_exploration_timeout_s)
            self.g1_exploration_result = {'before': coverage}
        self.g1_exploration_result.update(outcome='running', reason=None, rounds=self._g1_rounds)
        focus = PointStamped()
        focus.header.frame_id = self.map_frame
        focus.header.stamp = self.get_clock().now().to_msg()
        focus.point.x, focus.point.y = self.target_position.map_x_m, self.target_position.map_y_m
        self.focus_publisher.publish(focus)
        self._transition(MissionState.EXPLORING_AROUND_G1,
                         f'{why}; {coverage["undecided_positions"]} parking positions undecided, '
                         f'{coverage["donut_unknown_cells"]}/{coverage["donut_cells"]} donut cells '
                         f'unknown; exploring around G1 (round {self._g1_rounds})')
        self.resume_client.call_async(Trigger.Request()).add_done_callback(self._on_resume_response)
        return True

    def _on_resume_response(self, future):
        with self._lock:
            if self.state != MissionState.EXPLORING_AROUND_G1:
                return
            try:
                response = future.result()
                ok, message = response.success, response.message
            except Exception as exc:
                ok, message = False, str(exc)
            if not ok:
                self._finish_g1_exploration('partial', 'explorer_not_resumed', message)
                return
            self._g1_explorer_resumed = True

    def _on_exploration_status(self, msg: String) -> None:
        """The explorer has no reachable frontier left: around G1 when focused, else anywhere
        (repeated each explorer tick while it stays so)."""
        with self._lock:
            if msg.data == 'exploration_complete' and self.state == MissionState.SEARCH_G1:
                now_s = self._monotonic()
                if (self._search_complete_last_s is None
                        or now_s - self._search_complete_last_s > _SEARCH_COMPLETE_GAP_S):
                    self._search_complete_since_s = now_s
                    self._search_complete_since_phase = self._phase_clock.now()
                self._search_complete_last_s = now_s
            if (msg.data == 'focus_exploration_complete' and self._g1_explorer_resumed
                    and self.state == MissionState.EXPLORING_AROUND_G1):
                self._g1_frontiers_exhausted = True

    def _poll_search_exhaustion(self, now_s):
        """End the search without G1 once the explorer has stayed without a frontier for
        ``search_exhausted_confirm_s`` and no detection vote is pending. The explorer reports
        that only between goals with no observation turn left, and repeats it every tick, so
        a gap means it found more to do."""
        since, last = self._search_complete_since_s, self._search_complete_last_s
        if since is None:
            return
        if now_s - last > _SEARCH_COMPLETE_GAP_S:
            self._search_complete_since_s = self._search_complete_last_s = None
            return
        confirmed_s = self._phase_clock.now() - self._search_complete_since_phase
        if confirmed_s < self.search_exhausted_confirm_s:
            return
        if any(self.detection_adapter.vote_window):
            return   # a G1 confirmation may still complete
        self._search_exhausted = (f'explorer reported no frontier left for {confirmed_s:.0f} s, '
                                  'observation turns done, and G1 was never confirmed')
        if self._transition(MissionState.STOPPING_EXPLORATION,
                            f'g1_not_found: {self._search_exhausted}; pausing explorer'):
            self._begin_exploration_handoff()

    def _end_search_without_g1(self):
        """The explorer is paused and owns no goal: fail with ``g1_not_found``, returning home
        only through the guarded return; with driving off, stay stopped."""
        reason = self._search_exhausted
        self._parking_failure = f'g1_not_found: {reason}'
        self._parking_failure_code = 'g1_not_found'
        self.get_logger().error(f'G1 not found: {reason}')
        if not self.parking_navigation_enabled:
            self.last_issue = MissionIssue(FailureClass.TERMINAL, 'g1_not_found',
                                           f'{reason}; driving disabled, remaining stopped')
            self._transition(MissionState.MISSION_FAILED,
                             f'g1_not_found: {reason}; driving disabled, remaining stopped')
            return
        self._begin_safe_return('g1_not_found', reason, 'G1 search ended without G1')

    def _poll_g1_exploration(self, now_s):
        coverage = self._g1_coverage()
        robot = self._current_robot_pose()
        if robot is not None and self.target_position is not None:
            polygon = rotated_footprint_vertices(self.planner_config.footprint, *robot)
            target = TargetReference(self.target_position.map_x_m, self.target_position.map_y_m,
                                     self.map_frame, 0, self.target_position.reference,
                                     self.target_position.is_foot_midpoint, '')
            protected = keepout_radius_m(target, self.planner_config) + self.g1_protected_margin_m
            gap = points_to_polygon_distance([target.x], [target.y], polygon)[0]
            if gap < protected:
                self._finish_g1_exploration(
                    'partial', 'protected_region',
                    f'footprint {gap:.2f} m from G1 inside the protected {protected:.2f} m')
                return
        if coverage is not None and coverage['undecided_positions'] == 0:
            self._finish_g1_exploration('complete', 'positions_decided',
                                        'no parking position is left undecided by unknown space')
        elif self._g1_frontiers_exhausted:
            # The remaining unknown cells are not reachable by the explorer (occluded or
            # outside its goal annulus): plan with them; candidates there stay rejected.
            self._finish_g1_exploration('partial', 'no_reachable_frontiers',
                                        'explorer found no frontier left around G1')
        elif self._deadline_expired(self._g1_exploration_deadline_s, 'G1 exploration'):
            self._finish_g1_exploration('partial', 'timeout',
                                        f'{self.g1_exploration_timeout_s:.0f} s elapsed'
                                        + self._phase_note())
        else:
            new = self._refresh_g1_preview(now_s)
            if (new and self._phase_clock.now() - self._g1_exploration_started_s
                    >= self.g1_exploration_min_round_s):
                self._finish_g1_exploration(
                    'checkpoint', 'parking_candidates_available',
                    f'{new} newly valid parking poses; relocalizing G1 to check their paths')

    def _refresh_g1_preview(self, now_s):
        """Redraw the donut from a new map (at most every refresh interval); return how many
        geometrically valid poses on the latest preview no planning attempt has considered.

        The preview uses the last G1 estimate for display and as a trigger only: a parking
        pose is selected solely by try_plan_parking after a fresh localization.
        """
        if (not self.parking_planning_enabled or self.latest_map is self._g1_preview_map
                or now_s < self._g1_preview_next_s or self.target_position is None):
            return self._g1_preview_new
        self._g1_preview_map, self._g1_preview_next_s = (
            self.latest_map, now_s + self.g1_exploration_refresh_s)
        try:
            grid = self._planning_grid(self.latest_map)
        except ValueError:
            return self._g1_preview_new
        position = self.target_position
        target = TargetReference(position.map_x_m, position.map_y_m, self.map_frame,
                                 position.last_stamp_ns, position.reference,
                                 position.is_foot_midpoint, position.source,
                                 self._facing_yaw_rad(), self.facing_sectors_rad,
                                 self.heading_margin_rad, self.direction_ranking)
        preview = plan_parking(grid, target, self.planner_config,
                               self.approach_pose or self._current_robot_pose())
        if preview.selected is not None:
            # Not path-checked: never drawn as the selected pose.
            preview.selected.status, preview.selected, preview.ok = 'valid', None, False
        self.parking_marker_publisher.publish(plan_markers(
            preview, self.planner_config, self.get_clock().now().to_msg()))
        # With a known heading, only a better class than any planned so far is worth
        # stopping for: the poses already considered stay available when the round ends.
        self._g1_preview_new = sum(
            1 for c in preview.candidates if c.status == 'valid'
            and not self._near_planned_cell(c, grid.resolution)
            and (target.facing_yaw_rad is None
                 or preference(c.task_x, c.task_y, target, None)[0] < self._g1_best_planned_rank))
        return self._g1_preview_new

    def _near_planned_cell(self, candidate, resolution):
        """Whether an earlier planning attempt considered this pose, or one a cell away."""
        col, row = round(candidate.task_x / resolution), round(candidate.task_y / resolution)
        return any((col + dc, row + dr) in self._g1_planned_cells
                   for dc in (-1, 0, 1) for dr in (-1, 0, 1))

    def _finish_g1_exploration(self, outcome, reason, detail):
        self.focus_publisher.publish(PointStamped())   # empty frame clears the focus
        if outcome != 'checkpoint':
            self._g1_exploration_closed = True   # no further round would find more
        coverage = self._g1_coverage()
        if self._g1_exploration_started_s is not None:
            self._g1_exploration_elapsed_s += self._phase_clock.now() - self._g1_exploration_started_s
        result = dict(self.g1_exploration_result or {})
        result.update(outcome=outcome, reason=reason, after=coverage,
                      duration_s=round(self._g1_exploration_elapsed_s, 2))
        self.g1_exploration_result = result
        summary = (f'{outcome} ({reason}): {detail}; undecided positions '
                   f'{"?" if coverage is None else coverage["undecided_positions"]}, donut unknown '
                   f'{"?" if coverage is None else coverage["donut_unknown_cells"]}'
                   f'/{"?" if coverage is None else coverage["donut_cells"]}')
        self.get_logger().info(f'G1 exploration finished: {summary}')
        if self._transition(MissionState.STOPPING_EXPLORATION, f'{summary}; pausing explorer'):
            self._begin_exploration_handoff()

    def _stop_g1_exploration(self):
        self.focus_publisher.publish(PointStamped())
        try:
            self.pause_client.call_async(Trigger.Request())
        except Exception as exc:
            self.get_logger().error(f'Explorer pause on cancel unresolved: {exc}')

    def _plan_summary(self):
        plan = self.parking_plan
        if plan is None:
            return None
        summary = {'ok': plan.ok, 'failure_reason': plan.failure_reason,
                   'keepout_radius_m': round(plan.keepout_radius_m, 3),
                   'target': [round(plan.target.x, 3), round(plan.target.y, 3)],
                   'target_reference': plan.target.reference, 'counts': plan.counts(),
                   'ranking': ('g1_relative' if plan.target.facing_yaw_rad is not None
                               else 'approach_relative'),
                   'route_search': route_search_summary(plan, self._path_approach)}
        if plan.selected is not None:
            sel = plan.selected
            summary['selected'] = {
                'base': [round(sel.base_x, 3), round(sel.base_y, 3), round(sel.yaw, 4)],
                'task': [round(sel.task_x, 3), round(sel.task_y, 3)],
                'reach_m': round(sel.reach_m, 3), 'clearance_m': round(sel.clearance_m, 3),
                'preference': sel.preference_label, 'path_length_m': sel.path_length_m}
        return summary

    def _on_overhead_mask(self, msg: OccupancyGrid) -> None:
        with self._lock:
            if msg.header.frame_id.lstrip('/') != self.map_frame.lstrip('/'):
                self.get_logger().error(f'Overhead-obstacle map in {msg.header.frame_id!r}, not '
                                        f'{self.map_frame!r}: not used')
                return
            self._overhead_mask = GridSnapshot.from_msg(msg)
            self.get_logger().info(f'Overhead-obstacle map received ({int((self._overhead_mask.data >= 100).sum())} '
                                   'cells; ground-truth-assisted, simulation only)')

    def _with_overhead_mask(self, grid, msg):
        """``grid`` with every cell whose centre falls in a marked overhead-obstacle cell
        occupied, whatever SLAM says there (unknown included); nothing becomes free. Cached per
        SLAM map and mask."""
        mask = self._overhead_mask
        if mask is None:
            return grid
        cached_msg, cached_mask, cached = self._planning_grid_cache
        if cached_msg is msg and cached_mask is mask:
            return cached
        rows, cols = np.mgrid[0:grid.height, 0:grid.width]
        x, y = grid.cell_centers(cols, rows)
        lx, ly = mask.map_to_local(x.ravel(), y.ravel())
        mc = np.floor(np.asarray(lx) / mask.resolution).astype(int)
        mr = np.floor(np.asarray(ly) / mask.resolution).astype(int)
        inside = (mc >= 0) & (mc < mask.width) & (mr >= 0) & (mr < mask.height)
        marked = np.zeros(mc.shape, bool)
        marked[inside] = mask.data[mr[inside], mc[inside]] >= 100
        data = grid.data.copy()
        data.ravel()[marked] = 100
        fused = replace(grid, data=data)
        self._planning_grid_cache = (msg, mask, fused)
        return fused

    def _planning_grid(self, msg):
        """The SLAM map plus obstacles the camera saw at robot height near G1, which the 2D
        LiDARs pass under (a tabletop over the floor between its legs), plus the simulation's
        ground-truth-assisted overhead obstacles when they are published. Planning only: the
        map, Nav2 and the LiDAR monitor are unchanged."""
        grid = self._with_overhead_mask(GridSnapshot.from_msg(msg), msg)
        if self._overhead_points is None or not len(self._overhead_points):
            return grid
        rows, cols = occupied_cells(self._overhead_points, grid)
        free = grid.data[rows, cols] < self.planner_config.occupied_threshold
        if not free.any():
            return grid
        data = grid.data.copy()
        data[rows[free], cols[free]] = 100
        return replace(grid, data=data)

    def _facing_yaw_rad(self):
        return None if self.target_heading is None else self.target_heading.yaw_rad

    def _observe_target_body(self):
        """G1's heading and body axis from this localization's stationary depth frames, and
        whether depth shows G1 at the position: None when it does, else why not.

        The detector's surface estimate is first checked against G1's head region in the
        detection box, and re-seeded on the head when another object (a worktable edge, a
        panel's end) is what the surface range measured. The axis then replaces the
        surface-based position, which the forearms pull toward a camera G1 faces; the
        keep-out reference stays generic. A position is used only with G1's torso above
        it and nothing taller than G1 there. When the head region shows something taller
        than G1 (a panel or wall behind a partly hidden or obliquely seen G1), the surface
        estimate is kept instead, and refused if G1's legs place its axis elsewhere. The heading only ranks poses at the next planning, and is None when the frames
        do not show it reliably."""
        frames = list(self._depth_frames)
        self._depth_frames.clear()
        surface = center = (self.target_position.map_x_m, self.target_position.map_y_m)
        rotation_translation = self._camera_to_map()
        if rotation_translation is None or self._camera_intrinsics is None:
            if self.target_body_check:
                return f'camera transform or intrinsics unavailable for {len(frames)} depth frames'
            self.target_heading = None
            return None
        camera_xy = rotation_translation[1][:2]
        depths = [d for d in (depth_metres(msg) for msg in frames) if d is not None]
        clouds = [depth_to_map_points(d, self._camera_intrinsics, *rotation_translation)
                  for d in depths]
        head = None
        box = None
        if self._localization_box is not None and depths:
            box_xyxy, image_size = self._localization_box
            box = box_pixels(box_xyxy, image_size, depths[0].shape)
            head = combined_head([head_observation(d, box, self._camera_intrinsics,
                                                   *rotation_translation) for d in depths])
        if head is None and self.target_body_check:
            return (f'no consistent depth in the head region of the detection box '
                    f'({len(depths)} depth frames)')
        head_not_g1 = False
        head_fallback = False
        if head is not None:
            offset = surface_offset_from_head(surface, head, camera_xy)
            if not surface_is_g1(offset):
                reseed = head_axis(head, camera_xy)
                above_head = [points_above_g1(points, reseed) for points in clouds]
                wide = None
                if taller_than_g1(above_head) and box is not None:
                    # Fallback: the head may lie off the box's middle (side view, arms forward).
                    wide = combined_head([head_observation(d, box, self._camera_intrinsics,
                                                           *rotation_translation,
                                                           columns_fraction=HEAD_WIDE_COLUMNS_FRACTION)
                                          for d in depths])
                    if wide is not None and surface_is_g1(surface_offset_from_head(surface, wide, camera_xy)) \
                            and not taller_than_g1([points_above_g1(points, head_axis(wide, camera_xy))
                                                    for points in clouds]):
                        self.get_logger().info(
                            f'G1 head found off the detection box\'s middle (full-width head rows) at '
                            f'{wide.range_m:.2f} m; the middle columns showed the background at '
                            f'{head.range_m:.2f} m')
                        head = wide
                        head_fallback = True
                    else:
                        wide = None
                if wide is not None:
                    pass
                elif taller_than_g1(above_head):
                    # The head region missed G1's head (hidden, or off the box's middle) and
                    # measured what stands behind G1: keep the surface estimate.
                    head_not_g1 = True
                    self.get_logger().warning(
                        f'G1 head region at {head.range_m:.2f} m shows an object taller than G1 at '
                        f'({reseed[0]:.3f}, {reseed[1]:.3f}) ({above_head} points): not G1\'s head; '
                        f'keeping the surface estimate ({surface[0]:.3f}, {surface[1]:.3f})')
                else:
                    center = reseed
                    self.get_logger().warning(
                        f'G1 surface estimate ({surface[0]:.3f}, {surface[1]:.3f}) lies {offset:+.2f} m '
                        f'{"in front of" if offset > 0 else "behind"} G1\'s head at {head.range_m:.2f} m: '
                        f'another object in the detection box; position re-seeded on the head '
                        f'({center[0]:.3f}, {center[1]:.3f})')
        axes = [estimate_body_axis(points, center, camera_xy) for points in clouds]
        # The heading only from a view that shows G1's lower legs (quality gate).
        lowest = (lowest_visible_height(*rotation_translation, self._camera_intrinsics,
                                        depths[0].shape[0], center) if depths else None)
        assessments = [assess_heading(points, center, lowest) for points in clouds]
        axis = combined_axis(axes)
        shift = None if axis is None else math.hypot(axis[0] - center[0], axis[1] - center[1])
        # A head found only by the full-width fallback may be the same wrong surface as the estimate (the
        # 2026-11-17 ward view: G1's hands): it gets the same leg-axis check as a head region that missed.
        if (head_not_g1 or head_fallback) and self.target_body_check and shift is not None \
                and shift > self.target_axis_max_shift_m:
            return (f'G1\'s legs place its axis at ({axis[0]:.3f}, {axis[1]:.3f}), {shift:.2f} m from the '
                    f'surface estimate ({center[0]:.3f}, {center[1]:.3f}), and the head region shows '
                    f'another object: the view does not show where G1 stands')
        if axis is not None and shift <= self.target_axis_max_shift_m:
            position = axis
            self.get_logger().info(f'G1 position from its body axis: ({axis[0]:.3f}, {axis[1]:.3f}), '
                                   f'surface estimate ({surface[0]:.3f}, {surface[1]:.3f})')
        else:
            position = center
            self.get_logger().info(f'G1 position kept at ({center[0]:.3f}, {center[1]:.3f}): '
                                   f'body axis {axis} not usable')
        torso = [torso_points(points, position, band=self.target_torso_band_m) for points in clouds]
        if self.target_body_check and not torso_confirmed(torso):
            return (f'depth shows no G1 torso above ({position[0]:.3f}, {position[1]:.3f}): '
                    f'{torso} points in {len(clouds)} frames')
        above = [points_above_g1(points, position) for points in clouds]
        if self.target_body_check and taller_than_g1(above):
            return (f'depth shows an object taller than G1 at ({position[0]:.3f}, {position[1]:.3f}): '
                    f'{above} points {ABOVE_G1_HEIGHT_M[0]:.2f}-{ABOVE_G1_HEIGHT_M[1]:.2f} m high in '
                    f'{len(clouds)} frames, where G1 stands at most 1.33 m')
        self.target_position = replace(self.target_position, map_x_m=position[0], map_y_m=position[1])
        self._target_surface_xy = surface
        if clouds:
            # The view also shows what the 2D LiDARs pass under.
            self._overhead_points = overhead_obstacle_points(clouds[-1], position)
        quality = combined_heading(assessments)
        self.target_heading_quality = quality
        self.target_heading = quality.estimate
        # C3: only a position from G1's body axis is verified; a seed (surface or head) is
        # provisional, whatever else the view showed.
        from_axis = axis is not None and position[0] == axis[0] and position[1] == axis[1]
        self._target_evidence = {
            'position_source': 'body_axis' if from_axis else 'surface_or_head_seed',
            'heading_known': quality.estimate is not None,
            'heading_status': quality.status}
        camera_range = math.hypot(position[0] - camera_xy[0], position[1] - camera_xy[1])
        reobservation = self.g1_reobservation
        if reobservation is not None and reobservation['started'] and 'heading_status_after' not in reobservation:
            # The first localization after the step back: what the better view gave.
            reobservation.update(
                heading_status_after=quality.status, camera_range_after_m=round(camera_range, 2),
                position_after=[round(position[0], 3), round(position[1], 3)])
        low, high = self.g1_reacquire_range_m
        reliable = head is not None and not head_not_g1 and low <= camera_range <= high
        if self._target_evidence is not None:
            self._target_evidence.update(reliable_view=reliable, camera_range_m=round(camera_range, 3),
                                         head_verified=head is not None and not head_not_g1)
        self._last_view = (reliable, camera_range)
        if head is not None and head_not_g1:
            # The head region measured what stands behind G1: that is never G1's geometry.
            self.get_logger().info(
                f'G1 verified in depth by its torso and body axis only: torso points {torso}, '
                f'points above G1 {above}; the head region showed the background at '
                f'{head.range_m:.2f} m (not used); camera {camera_range:.2f} m from G1')
        elif head is not None:
            self.get_logger().info(f'G1 verified in depth: head {head.range_m:.2f} m from the camera, '
                                   f'torso points {torso}, points above G1 {above}')
        if self.target_heading is None:
            self.get_logger().info(
                f'G1 heading unknown: {quality.status} ({quality.detail}) in {len(frames)} depth '
                f'frames, camera {camera_range:.2f} m from G1; parking ranking stays undirected: '
                'no pose is labelled as G1\'s right or left')
        else:
            self.get_logger().info(
                f'G1 heading {math.degrees(self.target_heading.yaw_rad):.1f} deg from depth: '
                f'{self.target_heading.support_points} points, inliers '
                f'{self.target_heading.inlier_fraction}')
        self._diag('target_observed', lambda: {
            'position_map': [position[0], position[1]], 'surface_map': [surface[0], surface[1]],
            'position_source': ('body_axis' if axis is not None and position[0] == axis[0]
                                and position[1] == axis[1] else 'surface_or_head_seed'),
            'body_axis_map': None if axis is None else [axis[0], axis[1]],
            'axis_shift_m': shift, 'camera_map': [camera_xy[0], camera_xy[1]],
            'camera_range_m': camera_range, 'depth_frames': len(frames),
            'head_range_m': None if head is None else head.range_m, 'head_not_g1': head_not_g1,
            'target_reference': self.target_position.reference,
            'target_estimation_source': self.target_position.source,
            'heading_status': quality.status, 'heading_detail': quality.detail,
            'heading_yaw_rad': None if self.target_heading is None else self.target_heading.yaw_rad,
            'heading_support_points': (None if self.target_heading is None
                                       else self.target_heading.support_points),
            'heading_inlier_fraction': (None if self.target_heading is None
                                        else self.target_heading.inlier_fraction),
            'estimate_class': self._estimate_class()[0],
            'estimate_class_reason': self._estimate_class()[1],
            'torso_band_m': list(self.target_torso_band_m)})
        return None

    def _estimate_problems(self):
        """Why the current G1 estimate is not verified, keyed by rule (C3; heading rule)."""
        evidence, problems = self._target_evidence, {}
        if evidence is None:
            problems['evidence'] = 'no depth evidence for this estimate'
            if self.parking_require_g1_heading and self.target_heading is None:
                problems['heading'] = 'G1 heading unknown'
            return problems
        if evidence['position_source'] != 'body_axis':
            problems['evidence'] = ('position from a surface or head seed: no body axis within '
                                    f'{self.target_axis_max_shift_m:.2f} m')
        if self.parking_require_g1_heading and not evidence['heading_known']:
            problems['heading'] = (f'G1 heading unknown ({evidence["heading_status"]}): no parking '
                                   'direction relative to G1 can be shown kinematically feasible')
        if self.target_verified_requires_reliable_view and evidence.get('reliable_view') is False:
            low, high = self.g1_reacquire_range_m
            problems['evidence_view'] = (
                f'view not reliable: head verified {evidence.get("head_verified")}, camera '
                f'{evidence.get("camera_range_m")} m (reliable {low:.1f}-{high:.1f} m)')
        return problems

    def _estimate_class(self):
        """('verified' | 'provisional', why) for the current G1 estimate (C3)."""
        problems = self._estimate_problems()
        if not problems:
            return 'verified', 'body axis' + (' and heading' if self.target_heading is not None else '')
        return 'provisional', '; '.join(problems.values())

    def _gate_unverified_estimate(self):
        """C4: True when the estimate is provisional and an active re-observation was started
        or the mission refused safely; False when planning may proceed."""
        problems = self._estimate_problems()
        if not self.target_require_verified_estimate:
            problems.pop('evidence', None)        # the heading rule still applies
            problems.pop('evidence_view', None)
        if not problems:
            return False
        estimate_class, why = 'provisional', '; '.join(problems.values())
        used, budget = self._verification_reobservations, self.target_max_reobservations
        self._diag('estimate_gate', lambda: {'class': estimate_class, 'reason': why,
                                             'reobservations_used': used, 'budget': budget})
        if used < budget:
            # The existing moves: a step back when G1 is too close or its legs were out of
            # view, else a closer view (both route- and LiDAR-checked before moving). The budget
            # counts moves actually started (pilot PC01, 2026-12-10: it was spent although no
            # move was possible, so a later closer view would have been refused).
            if self._step_back_before_planning():
                self._verification_reobservations += 1
                return True
            started = self._closer_view(f'provisional G1 estimate: {why}')
            if started is True or started == 'deferred':
                self._verification_reobservations += 1
                return True
            # No viewpoint is KNOWN free: a G1 first seen from far away (PC01: 8.1 m) stands in
            # space the map has not covered yet. The existing bounded exploration around G1 maps
            # it (its own rounds and deadline); the mission then relocalizes G1 and this gate
            # judges the new view, with the re-observation budget still unspent.
            if self._maybe_explore_around_g1(f'provisional G1 estimate ({why}); no closer view '
                                             f'known free ({started})'):
                return True
            self.get_logger().warning(f'Provisional G1 estimate ({why}); no re-observation move '
                                      f'possible ({started})')
        detail = (f'G1 estimate provisional after {self._verification_reobservations}/{budget} '
                  f're-observations and {self._g1_rounds} G1 exploration round(s): {why}')
        self.get_logger().error(f'Parking refused: {detail}')
        if not self._return_without_parking('g1_estimate_unverified', detail):
            self._fail_planning('g1_estimate_unverified', detail)
        return True

    def _camera_to_map(self):
        """(rotation, translation) from the colour optical frame depth is aligned to; the
        robot is stationary here, so the latest transform is the frames' transform."""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.observation_camera_frame, Time())
        except TransformException:
            return None
        t, q = transform.transform.translation, transform.transform.rotation
        return (np.array([
            [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.w * q.z), 2 * (q.x * q.z + q.w * q.y)],
            [2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.w * q.x)],
            [2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)],
        ]), np.array([t.x, t.y, t.z]))

    def _on_depth(self, msg: Image) -> None:
        with self._lock:
            if self.state == MissionState.LOCALIZE_G1:
                self._depth_frames.append(msg)

    def _on_camera_info(self, msg: CameraInfo) -> None:
        with self._lock:
            self._camera_intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _on_map(self, msg: OccupancyGrid) -> None:
        with self._lock:
            self.latest_map = msg

    def _on_nav2_plan(self, msg: Path) -> None:
        with self._lock:
            self.revalidate_replanned_path(msg)

    def revalidate_replanned_path(self, msg):
        """C6: check one Nav2 path of a parking leg; True when it cancelled the leg."""
        if (not self.parking_revalidate_replanned_paths or self.state not in _PARKING_LEGS
                or self.parking_plan is None or self.parking_plan.selected is None
                or not msg.poses):
            return False
        sel, plan = self.parking_plan.selected, self.parking_plan
        leg = self._replans.setdefault(self.state.value, {'seen': 0, 'validated': 0, 'rejected': 0,
                                                          'max_deviation_m': 0.0})
        leg['seen'] += 1
        route = deepcopy(msg)
        route.poses.append(self._pose_stamped(sel.base_x, sel.base_y, sel.yaw))
        robot = self._current_robot_pose()
        reason = None
        if robot is None:
            reason = 'robot pose unavailable'
        elif self.latest_map is None:
            reason = 'map unavailable'
        else:
            try:
                grid = self._planning_grid(self.latest_map)
                reason = path_rejection(route, sel, robot, grid, plan.target, self.planner_config,
                                        plan.keepout_radius_m, occupied=self._start_footprint_poses(),
                                        heading_envelope_rad=self.parking_route_heading_envelope_rad)
            except ValueError as exc:
                reason = f'map invalid: {exc}'
        deviation = route_deviation_m(route, plan.selected_path)
        leg['max_deviation_m'] = round(max(leg['max_deviation_m'], deviation), 3)
        self._diag('replan_check', lambda: {'leg': self.state.value, 'result': reason or 'valid',
                                            'deviation_from_checked_m': round(deviation, 3),
                                            'poses': len(msg.poses)})
        if reason is None:
            leg['validated'] += 1
            self._driven_route = route
            return False
        leg['rejected'] += 1
        self.get_logger().error(f'Nav2 replacement path in {self.state.name} fails the parking route '
                                f'check: {reason}; cancelling the leg')
        self._parking_navigation_failed(f'replanned_route_invalid: {reason}', stop_first=True)
        return True

    def _on_detections(self, msg: TargetDetections) -> None:
        self.process_detection(msg)

    def _on_measurements(self, msg: TargetMeasurements) -> None:
        self.process_measurement(msg)

    def _on_guard_status(self, msg: String) -> None:
        self.process_guard_status(msg)


def route_deviation_m(route, reference):
    """Largest distance of ``route``'s poses from the polyline of ``reference`` (nav Paths)."""
    if reference is None or not reference.poses or not route.poses:
        return 0.0
    ref = [(p.pose.position.x, p.pose.position.y) for p in reference.poses]
    worst = 0.0
    for p in route.poses:
        x, y = p.pose.position.x, p.pose.position.y
        best = math.inf
        for (x1, y1), (x2, y2) in zip(ref, ref[1:] or ref):
            dx, dy = x2 - x1, y2 - y1
            n = dx * dx + dy * dy
            t = 0.0 if n == 0.0 else max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / n))
            best = min(best, math.hypot(x - x1 - t * dx, y - y1 - t * dy))
        worst = max(worst, best)
    return worst


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main(args=None) -> None:
    # Python's SIGINT exception reaches finally before ROS context destruction,
    # allowing the independent TF executor to stop without racing shutdown.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MissionManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
