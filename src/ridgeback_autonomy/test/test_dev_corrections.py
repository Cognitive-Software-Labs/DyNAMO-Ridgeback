"""Integrated development corrections C2-C7 and the heading rule (2026-12-10).

C2 configurable torso band; C3 provisional estimates; C4 bounded re-observation then a safe
refusal; heading rule (no parking direction whose kinematic feasibility is unknown); C5
exact-stamp transform hold; C6 revalidation of Nav2 replacement paths; C7 settled-arrival
verification with a validated, bounded correction.
"""

import math
from types import SimpleNamespace

import numpy as np
import pytest
from nav_msgs.msg import Path
from rclpy.parameter import Parameter

from ridgeback_autonomy.mission.mission_manager_node import MissionState, route_deviation_m
from ridgeback_autonomy.mission.target_localization import TargetLocalizationAdapter
from ridgeback_autonomy.mission.target_orientation import TORSO_HEIGHT_M, torso_points
from test_mission_manager import (  # noqa: F401 (fixture)
    FakePauseClient, FakeTfBuffer, PLAN_NOW_NS, enter_localization,
    localize, manager_factory, occupancy_map, trigger_response,
)
from test_target_localization_adapter import association, euclidean_values, measurement_message
from ridgeback_autonomy.mission import mission_manager_node as mmn
from ridgeback_autonomy.mission.parking_feasibility import path_rejection as real_path_rejection
from test_parking_mission_navigation import answer, feasible, hold_still, navigation_result

GATE_ON = [Parameter('target_require_verified_estimate', value=True),
           Parameter('parking_require_g1_heading', value=True)]


# ------------------------------------------------------------------------------- C2

def test_torso_band_lower_edge_excludes_forearm_height_points():
    axis = (0.0, 0.0)
    # 25 points at 0.88 m (forearm height of the Isaac G1 pose) above the axis, none higher.
    pts = np.c_[np.full(25, 0.05), np.zeros(25), np.full(25, 0.88)]
    assert torso_points(pts, axis) == 25                                   # a08636e band
    assert torso_points(pts, axis, band=(0.93, TORSO_HEIGHT_M[1])) == 0    # C2 candidate


def test_torso_band_parameter_is_validated(manager_factory):
    m = manager_factory()
    assert m.target_torso_band_m == (0.93, TORSO_HEIGHT_M[1])
    with pytest.raises(ValueError):
        manager_factory(overrides=[Parameter('target_torso_min_height_m', value=1.5)])


# ------------------------------------------------------------------- C3, C4, heading

def gated(manager_factory, monkeypatch, evidence, *, budget=1, extra=()):
    m = manager_factory(tf_buffer=FakeTfBuffer(stamp_ns=PLAN_NOW_NS),
                        pause_client=FakePauseClient(trigger_response(True, 'safe')),
                        overrides=GATE_ON + [Parameter('target_max_reobservations', value=budget)]
                        + list(extra))
    m.state_publisher.publish = lambda msg: None
    m.parking_marker_publisher.publish = lambda msg: None
    m._on_map(occupancy_map())
    enter_localization(m)

    def observe():
        m._target_evidence = evidence
        m.target_heading = (SimpleNamespace(yaw_rad=math.pi, support_points=200, inlier_fraction=1.0)
                            if evidence and evidence.get('heading_known') else None)
    m._observe_target_body = observe
    return m


VERIFIED = {'position_source': 'body_axis', 'heading_known': True, 'heading_status': 'estimated'}
SEED = {'position_source': 'surface_or_head_seed', 'heading_known': True, 'heading_status': 'estimated'}
NO_HEADING = {'position_source': 'body_axis', 'heading_known': False,
              'heading_status': 'insufficient_heading_evidence'}


def test_a_verified_estimate_goes_to_planning(manager_factory, monkeypatch):
    m = gated(manager_factory, monkeypatch, VERIFIED)
    localize(m)
    assert m._estimate_class()[0] == 'verified'
    assert m.state not in (MissionState.PARKING_PLANNING_FAILED, MissionState.G1_LOCALIZED)
    assert m._verification_reobservations == 0


@pytest.mark.parametrize('evidence,why', [(SEED, 'seed'), (NO_HEADING, 'heading unknown')])
def test_a_provisional_estimate_triggers_one_reobservation(manager_factory, monkeypatch, evidence, why):
    m = gated(manager_factory, monkeypatch, evidence)
    started = []
    m._step_back_before_planning = lambda: False
    m._closer_view = lambda reason: started.append(reason) or True
    localize(m)
    assert m._estimate_class()[0] == 'provisional' and why in m._estimate_class()[1]
    assert len(started) == 1 and m._verification_reobservations == 1
    assert m.state == MissionState.G1_LOCALIZED         # the move owns the mission now (stubbed)


@pytest.mark.parametrize('evidence', [SEED, NO_HEADING])
def test_a_spent_budget_refuses_safely_and_never_plans(manager_factory, monkeypatch, evidence):
    m = gated(manager_factory, monkeypatch, evidence, budget=0)
    planned = []
    m.try_plan_parking = lambda *a, **k: planned.append(1)
    localize(m)
    assert planned == []
    assert m.state == MissionState.PARKING_PLANNING_FAILED
    assert m.last_issue.code == 'g1_estimate_unverified'


def test_no_move_possible_refuses_instead_of_planning(manager_factory, monkeypatch):
    m = gated(manager_factory, monkeypatch, SEED, budget=3)
    m._step_back_before_planning = lambda: False
    m._closer_view = lambda reason: 'no viewpoint'
    m._maybe_explore_around_g1 = lambda why: False          # exploration spent or unavailable
    localize(m)
    assert m.state == MissionState.PARKING_PLANNING_FAILED
    assert m.last_issue.code == 'g1_estimate_unverified'
    assert m._verification_reobservations == 0              # no move started: budget unspent


def test_no_known_free_viewpoint_explores_around_g1_first(manager_factory, monkeypatch):
    # Pilot PC01 (2026-12-10): G1 verified only from 8.1 m; nothing near G1 was mapped, so no
    # closer viewpoint was known free and the mission refused at once.
    m = gated(manager_factory, monkeypatch, SEED, budget=1)
    m._step_back_before_planning = lambda: False
    m._closer_view = lambda reason: 'no viewpoint 1.5-3.0 m from G1 with a known free sight line'
    explored = []
    m._maybe_explore_around_g1 = lambda why: explored.append(why) or True
    planned = []
    m.try_plan_parking = lambda *a, **k: planned.append(1)
    localize(m)
    assert len(explored) == 1 and 'no closer view known free' in explored[0]
    assert planned == [] and m._verification_reobservations == 0
    assert m.last_issue is None or m.last_issue.code != 'g1_estimate_unverified'


def test_the_heading_rule_holds_without_the_verification_gate(manager_factory, monkeypatch):
    m = gated(manager_factory, monkeypatch, {'position_source': 'surface_or_head_seed',
                                              'heading_known': False, 'heading_status': 'x'},
              budget=0, extra=[Parameter('target_require_verified_estimate', value=False)])
    localize(m)
    assert m.last_issue.code == 'g1_estimate_unverified'
    assert 'heading unknown' in m.last_issue.reason and 'seed' not in m.last_issue.reason


def test_legacy_parameters_plan_from_a_seed_without_heading(manager_factory, monkeypatch):
    m = gated(manager_factory, monkeypatch, SEED, budget=0,
              extra=[Parameter('target_require_verified_estimate', value=False),
                     Parameter('parking_require_g1_heading', value=False)])
    localize(m)
    assert m.state != MissionState.PARKING_PLANNING_FAILED or m.last_issue.code != 'g1_estimate_unverified'


# -------------------------------------------------------------------------------- C5

class Buffer(FakeTfBuffer):
    pass


def adapter(buffer, wait=True):
    return TargetLocalizationAdapter(buffer, map_frame='map', base_frame='base_link',
                                     transform_wait=wait)


def test_c5_a_held_measurement_resolves_with_its_own_stamp():
    buffer = Buffer(available=False)
    a = adapter(buffer)
    stamp = 4_000_000_000
    r = a.observe(measurement_message(stamp_ns=stamp, source_values=euclidean_values()), association=association(stamp), now_ns=stamp)
    assert r.reason == 'transform_pending' and a.pending_stamp_ns == stamp
    assert a.retry_pending(stamp + 1) is None                     # still unavailable
    buffer.available = True
    msg, assoc, r = a.retry_pending(stamp + 2)
    assert r.accepted and buffer.calls[-1][2] == stamp            # looked up at its own stamp
    assert a.pending_counts['resolved'] == 1


def test_c5_a_held_measurement_expires_when_stale():
    a = adapter(Buffer(available=False))
    stamp = 4_000_000_000
    a.observe(measurement_message(stamp_ns=stamp, source_values=euclidean_values()), association=association(stamp), now_ns=stamp)
    _, _, r = a.retry_pending(stamp + a.max_measurement_age_ns + 1)
    assert r.reason == 'transform_unavailable' and a.pending_stamp_ns is None


def test_c5_a_future_stamp_waits_for_the_clock():
    buffer = Buffer()
    a = adapter(buffer)
    stamp = 4_000_000_000
    r = a.observe(measurement_message(stamp_ns=stamp, source_values=euclidean_values()), association=association(stamp), now_ns=stamp - 1000)
    assert r.reason == 'transform_pending'
    assert a.retry_pending(stamp - 500) is None                   # clock not there yet
    assert a.retry_pending(stamp)[2].accepted


def test_c5_off_reproduces_the_single_lookup():
    a = adapter(Buffer(available=False), wait=False)
    stamp = 4_000_000_000
    assert a.observe(measurement_message(stamp_ns=stamp, source_values=euclidean_values()), association=association(stamp),
                     now_ns=stamp).reason == 'transform_unavailable'
    assert a.observe(measurement_message(stamp_ns=stamp + 10, source_values=euclidean_values()), association=association(stamp + 10),
                     now_ns=stamp).reason == 'future_timestamp'


# -------------------------------------------------------------------------------- C6

def path_of(m, poses):
    p = Path()
    p.header.frame_id = 'map'
    p.poses = [m._pose_stamped(*pose) for pose in poses]
    return p


def test_c6_a_valid_replacement_path_becomes_the_watched_route(manager_factory, monkeypatch):
    m, _ = feasible(manager_factory, monkeypatch)
    monkeypatch.setattr(mmn, 'path_rejection', real_path_rejection)   # feasible() stubs it
    m.parking_route_heading_envelope_rad = 0.0     # C6 mechanics; the envelope has its own test
    assert m.state == MissionState.NAVIGATING_TO_PREPARKING
    checked = m.parking_plan.selected_path
    assert m.revalidate_replanned_path(checked) is False
    assert m._driven_route is not None and m.state == MissionState.NAVIGATING_TO_PREPARKING
    assert m._replans['navigating_to_preparking']['validated'] == 1


def test_c6_a_replacement_path_through_the_keepout_cancels_the_leg(manager_factory, monkeypatch):
    m, _ = feasible(manager_factory, monkeypatch)
    monkeypatch.setattr(mmn, 'path_rejection', real_path_rejection)   # feasible() stubs it
    plan = m.parking_plan
    robot = m._current_robot_pose()
    bad = path_of(m, [robot[:3], (plan.target.x, plan.target.y, 0.0), robot[:3]])
    assert m.revalidate_replanned_path(bad) is True
    assert m.state != MissionState.NAVIGATING_TO_PREPARKING
    assert m._replans['navigating_to_preparking']['rejected'] == 1


def test_c6_off_ignores_replacement_paths(manager_factory, monkeypatch):
    m, _ = feasible(manager_factory, monkeypatch)
    m.parking_revalidate_replanned_paths = False
    plan, robot = m.parking_plan, m._current_robot_pose()
    assert m.revalidate_replanned_path(path_of(m, [robot[:3], (plan.target.x, plan.target.y, 0.0)])) is False
    assert m.state == MissionState.NAVIGATING_TO_PREPARKING


def test_route_deviation_is_the_largest_distance_from_the_checked_polyline(manager_factory):
    m = manager_factory()
    ref = path_of(m, [(0, 0, 0), (2, 0, 0)])
    assert route_deviation_m(path_of(m, [(0, 0.05, 0), (1, 0.112, 0), (2, 0, 0)]), ref) == pytest.approx(0.112)


# -------------------------------------------------------------------------------- C7

def parked_at(m, dx, dyaw=0.0):
    """Drive both legs, then let the robot settle (dx, dyaw) from the parking pose."""
    params, nav = m._goal_checker_set_client, m.navigation_client
    answer(params)
    navigation_result(nav)
    answer(params)
    sel = m.parking_plan.selected
    navigation_result(nav)
    assert m.state == MissionState.PARKED
    c, s = math.cos(sel.yaw), math.sin(sel.yaw)
    m.tf_buffer.x, m.tf_buffer.y, m.tf_buffer.yaw = sel.base_x + c * dx, sel.base_y + s * dx, sel.yaw + dyaw
    hold_still(m)


def test_c7_settled_inside_the_budget_starts_the_wait(manager_factory, monkeypatch):
    m, _ = feasible(manager_factory, monkeypatch)
    parked_at(m, 0.02)
    m.tick()
    assert m.state == MissionState.PARKED and m._parked_settled_ns is not None
    assert m._arrival_errors['parking_settled']['within_budget']


@pytest.mark.parametrize('dx,dyaw', [(0.06, 0.0), (0.0, 0.2)])
def test_c7_outside_the_budget_corrects_only_after_validation(manager_factory, monkeypatch, dx, dyaw):
    from test_parking_clearance import feed
    m, _ = feasible(manager_factory, monkeypatch)
    parked_at(m, dx, dyaw)
    m.test_ros_ns += 50_000_000
    feed(m)                                   # fresh scans: the corrective route is clear
    m.tick()
    assert m._arrival_errors['parking_settled']['within_budget'] is False
    assert m.state == MissionState.NAVIGATING_TO_PARKING and m._arrival_corrections == 1


def test_c7_without_fresh_scans_no_correction_and_the_attempt_fails(manager_factory, monkeypatch):
    m, _ = feasible(manager_factory, monkeypatch)
    parked_at(m, 0.06)
    m.tick()                                  # no scans: the LiDAR check cannot clear the move
    assert m.state != MissionState.NAVIGATING_TO_PARKING and m._arrival_corrections == 0
    assert 'settled_outside_budget' in (m._parking_failure or '')


def test_c7_spent_correction_budget_fails_the_attempt(manager_factory, monkeypatch):
    from test_parking_clearance import feed
    m, _ = feasible(manager_factory, monkeypatch)
    m.parking_max_arrival_corrections = 0
    parked_at(m, 0.06)
    m.test_ros_ns += 50_000_000
    feed(m)
    m.tick()
    assert m.state != MissionState.NAVIGATING_TO_PARKING
    assert 'correction budget spent' in (m._parking_failure or '')


# ------------------------------------------------------------------- C13 departure length

def test_departure_leaves_the_interaction_region_not_just_the_preparking_offset(manager_factory, monkeypatch):
    m, _ = feasible(manager_factory, monkeypatch)
    sel, target = m.parking_plan.selected, m.target_position
    m.departure_interaction_radius_m, m.departure_radius_allowance_m = 0.0, 0.0
    assert m._departure_offset(sel, target) == m.execution.limits.preparking_offset_m   # a08636e
    m.departure_interaction_radius_m, m.departure_radius_allowance_m = 0.810, 0.029
    offset = m._departure_offset(sel, target)
    from ridgeback_autonomy.mission.parking_geometry import preparking_pose
    assert offset > m.execution.limits.preparking_offset_m
    # Goal planned at the requirement + the leg's accepted xy error + 0.05 m (pilot PC01 a03).
    from ridgeback_autonomy.mission.mission_manager_node import DEPARTURE_GOAL_MARGIN_M
    goal_need = 0.839 + m.execution.limits.xy_tolerance_m + DEPARTURE_GOAL_MARGIN_M
    assert m._outline_gap(preparking_pose(sel.base_x, sel.base_y, sel.yaw, offset), target) >= goal_need - 1e-9
    assert m._outline_gap(preparking_pose(sel.base_x, sel.base_y, sel.yaw, offset - 0.01), target) < goal_need
    # An arrival short by the accepted xy error still clears the (unchanged) requirement.
    short = offset - m.execution.limits.xy_tolerance_m
    assert m._outline_gap(preparking_pose(sel.base_x, sel.base_y, sel.yaw, short), target) >= 0.839


# ------------------------------------------------------------------- C11 polar candidates

def test_polar_candidates_do_not_depend_on_the_grid_origin():
    from dataclasses import replace as _replace
    from ridgeback_autonomy.mission.parking_planner import plan_parking
    from test_parking_planner import CONFIG, grid, target, APPROACH_FROM_WEST
    cfg = _replace(CONFIG, candidate_generator='polar')
    a = plan_parking(grid(origin=(0.0, 0.0)), target(), cfg, APPROACH_FROM_WEST, rays=False)
    b = plan_parking(grid(origin=(0.025, -0.0175)), target(), cfg, APPROACH_FROM_WEST, rays=False)
    key = lambda p: sorted((round(c.task_x, 6), round(c.task_y, 6), c.status) for c in p.candidates)
    assert key(a) == key(b) and any(c.status in ('valid', 'selected') for c in a.candidates)
    reach = [c.reach_m for c in a.candidates if c.status in ('valid', 'selected')]
    assert max(reach) <= CONFIG.reach_max_m - CONFIG.reach_allowance_m + 1e-9


def test_unknown_generator_is_refused():
    from dataclasses import replace as _replace
    from ridgeback_autonomy.mission.parking_planner import plan_parking
    from test_parking_planner import CONFIG, grid, target, APPROACH_FROM_WEST
    with pytest.raises(ValueError):
        plan_parking(grid(), target(), _replace(CONFIG, candidate_generator='hex'), APPROACH_FROM_WEST)


def test_the_legacy_override_file_restores_the_a08636e_settings(manager_factory):
    from pathlib import Path
    import yaml
    from ridgeback_autonomy.mission.parking_planner import LEGACY_DIRECTION_RANKING, parse_direction_tiers
    values = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config' /
                             'legacy_a08636e_mission_overrides.yaml').read_text())['mission_manager_node']['ros__parameters']
    m = manager_factory(overrides=[Parameter(k, value=v) for k, v in values.items()])
    assert m.target_torso_band_m[0] == 0.85 and not m.localization_adapter.transform_wait
    assert not (m.target_require_verified_estimate or m.parking_require_g1_heading
                or m.parking_revalidate_replanned_paths or m.parking_verify_settled_arrival)
    assert m.departure_interaction_radius_m == 0.0
    assert m.direction_ranking == LEGACY_DIRECTION_RANKING
