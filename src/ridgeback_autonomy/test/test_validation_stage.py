"""Validation stage (2026-12-10): generated placement region, orientation-envelope route check,
validated-path execution (FollowPath), sustained departure clearance, verified-estimate view rule."""

import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from action_msgs.msg import GoalStatus
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path as PathMsg
from rclpy.parameter import Parameter

from ridgeback_autonomy.mission.mission_manager_node import MissionState
from ridgeback_autonomy.mission.parking_feasibility import path_rejection
from ridgeback_autonomy.mission.parking_geometry import BASKET_CORNERS_BASE
from ridgeback_autonomy.mission.parking_planner import (
    CandidateDecision, load_placement_region, plan_parking, relative_bearing_deg,
)
from test_mission_manager import manager_factory  # noqa: F401 (fixture)
from test_parking_feasibility import Client
from test_parking_mission_navigation import answer, feasible
from test_parking_planner import APPROACH_FROM_WEST, CONFIG, fill, grid, target

REGION_FILE = Path(__file__).resolve().parents[1] / 'config' / 'placement_region_D.yaml'
WEST = math.pi


@pytest.fixture(scope='module')
def region_cfg():
    region, tx, ty = load_placement_region(str(REGION_FILE))
    return replace(CONFIG, region=region, task_point_x_base_m=tx, task_point_y_base_m=ty,
                   reach_max_m=max(r for _, r in region.upper_edge), reach_allowance_m=0.0)


def facing(yaw):
    return replace(target(), facing_yaw_rad=yaw)


# ------------------------------------------------------------------ region and basket geometry

def test_the_basket_outline_is_variant_f_and_inside_the_unchanged_footprint():
    xs = [x for x, _ in BASKET_CORNERS_BASE]; ys = [y for _, y in BASKET_CORNERS_BASE]
    assert (min(xs), max(xs), max(ys)) == (-0.47, -0.07, 0.19)
    assert min(x for x, _ in CONFIG.footprint) == pytest.approx(-0.4851)   # unchanged outline


def test_the_region_upper_edge_is_stepwise_and_spans_only_admitted_bearings(region_cfg):
    r = region_cfg.region
    assert r.bearing_abs_deg == (78.1, 101.9)
    assert r.upper_m(90.0) == pytest.approx(0.458) and r.upper_m(80.0) == pytest.approx(0.453)
    assert r.upper_m(82.5) == pytest.approx(0.453)          # between 81.9 (0.453) and 83.1 (0.458)
    assert r.upper_m(78.0) is None and r.upper_m(102.0) is None and r.upper_m(0.0) is None


@pytest.mark.parametrize('generator', ['grid', 'polar'])
def test_every_valid_pose_lies_in_the_planned_region(region_cfg, generator):
    cfg = replace(region_cfg, candidate_generator=generator)
    plan = plan_parking(grid(), facing(WEST), cfg, APPROACH_FROM_WEST, rays=False)
    valid = [c for c in plan.candidates if c.status in ('valid', 'selected')]
    # The cell-centre generator cannot sample the ~8 mm band (no candidate here): the reason the
    # mission defaults to the polar generator with a region.
    assert valid if generator == 'polar' else True
    for c in valid:
        b = relative_bearing_deg(c.task_x, c.task_y, plan.target)
        assert 78.1 - 1e-6 <= b <= 101.9 + 1e-6
        assert 0.4501 - 1e-6 <= c.reach_m <= cfg.region.upper_m(b) + 1e-6


def test_polar_candidates_include_the_exact_lateral_bearings(region_cfg):
    plan = plan_parking(grid(), facing(WEST), replace(region_cfg, candidate_generator='polar'),
                        APPROACH_FROM_WEST, rays=False)
    bearings = sorted({round(relative_bearing_deg(c.task_x, c.task_y, plan.target), 6) for c in plan.candidates})
    assert bearings.count(90.0) == 1                 # exactly +-90 (|bearing| 90 on both sides)
    sides = {math.copysign(1, math.sin(math.atan2(c.task_y - 3.0, c.task_x - 3.0) - WEST)) for c in plan.candidates}
    assert sides == {1.0, -1.0}


def test_polar_candidates_cover_the_admitted_span_ends_at_most_one_cell_apart(region_cfg):
    # P-0 (2026-12-10): one-cell arc steps from 90 deg alone sampled 83.7/90/96.3 and never the
    # span ends, where a worktable leg beside G1 left room.
    plan = plan_parking(grid(), facing(WEST), replace(region_cfg, candidate_generator='polar'),
                        APPROACH_FROM_WEST, rays=False)
    bearings = sorted({round(relative_bearing_deg(c.task_x, c.task_y, plan.target), 4) for c in plan.candidates})
    assert bearings[0] == pytest.approx(78.1, abs=1e-3) and bearings[-1] == pytest.approx(101.9, abs=1e-3)
    assert 90.0 in bearings
    step_deg = math.degrees(0.05 / ((0.4501 + 0.458) / 2))
    assert max(b - a for a, b in zip(bearings, bearings[1:])) <= step_deg + 1e-6


def test_without_a_heading_no_pose_is_admitted(region_cfg):
    for gen in ('grid', 'polar'):
        plan = plan_parking(grid(), target(), replace(region_cfg, candidate_generator=gen), APPROACH_FROM_WEST, rays=False)
        assert not any(c.status in ('valid', 'selected') for c in plan.candidates)


# ------------------------------------------------------------------ orientation envelope

def test_the_heading_envelope_catches_a_footprint_the_held_yaw_misses():
    g = grid(size_m=8.0)
    # A route east along y=2 with the robot's yaw held at 0 is 0.8 m wide in y; turned toward the
    # travel direction +-0.6 rad its corners sweep wider. An obstacle at y = 2 + 0.48 (outside the
    # 0.41 half-width, inside the turned footprint's reach) separates the two models.
    fill(g, 3.4, 2.47, 3.6, 2.52, 100)
    path = PathMsg(); path.header.frame_id = 'map'
    from geometry_msgs.msg import PoseStamped
    for x in np.linspace(1.0, 6.0, 21):
        p = PoseStamped(); p.header.frame_id = 'map'; p.pose.position.x, p.pose.position.y = float(x), 2.0
        p.pose.orientation.w = 1.0; path.poses.append(p)
    cand = CandidateDecision(7.0, 2.0, 6.0, 2.0, 0.0, 'valid', 'footprint_free', 0.5)
    far = replace(target(), x=7.5, y=6.0)
    assert path_rejection(path, cand, (1.0, 2.0, 0.0), g, far, CONFIG, 0.29) is None
    assert path_rejection(path, cand, (1.0, 2.0, 0.0), g, far, CONFIG, 0.29,
                          heading_envelope_rad=0.6).startswith('path_heading_envelope_footprint')


# ------------------------------------------------------------------ validated-path execution

ON = [Parameter('parking_execute_validated_path', value=True)]


def validated(manager_factory, monkeypatch):
    # feasible() selects with a stubbed route check (its fake paths are not real routes); the
    # re-validation then calls the same stub, so these tests cover the mechanics: what is sent,
    # the LiDAR check, the order. The real check's heading envelope has its own test above.
    m, published = feasible(manager_factory, monkeypatch)
    m.parking_execute_validated_path = True
    m.follow_path_client = Client()
    return m


def follow_done(client, status=GoalStatus.STATUS_SUCCEEDED):
    req, f, h = client.calls[-1]
    if not f.done():
        f.set_result(h)
    h.future.set_result(SimpleNamespace(status=status, result=FollowPath.Result()))
    return req


def test_the_preparking_leg_drives_exactly_the_revalidated_route(manager_factory, monkeypatch):
    from test_parking_clearance import feed
    m = validated(manager_factory, monkeypatch)
    feed(m)
    answer(m._goal_checker_set_client)
    assert m.navigation_client.calls == []                         # no NavigateToPose at all
    req = m.follow_path_client.calls[-1][0]
    sel, plan = m.parking_plan.selected, m.parking_plan
    from ridgeback_autonomy.mission.parking_geometry import preparking_pose
    pre = preparking_pose(sel.base_x, sel.base_y, sel.yaw, 0.5)
    last = req.path.poses[-1].pose.position
    assert (last.x, last.y) == pytest.approx(pre[:2])
    assert m._validated_legs[-1]['result'] == 'sent' and m._validated_legs[-1]['heading_envelope_rad'] == 0.6


def test_without_fresh_scans_nothing_is_sent_and_the_attempt_fails(manager_factory, monkeypatch):
    m = validated(manager_factory, monkeypatch)
    answer(m._goal_checker_set_client)                             # no scans fed
    assert m.follow_path_client.calls == [] and m.navigation_client.calls == []
    assert m._validated_legs[-1]['result'].startswith('lidar_clearance')
    assert m.state != MissionState.NAVIGATING_TO_PREPARKING


def test_a_map_change_before_sending_blocks_the_leg(manager_factory, monkeypatch):
    from test_parking_clearance import feed
    m = validated(manager_factory, monkeypatch)
    feed(m)
    plan = m.parking_plan
    msg = m.latest_map
    data = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
    route = plan.selected_path.poses
    mid = route[len(route) // 2].pose.position
    col = int((mid.x - msg.info.origin.position.x) / msg.info.resolution)
    row = int((mid.y - msg.info.origin.position.y) / msg.info.resolution)
    data[max(0, row - 3):row + 4, max(0, col - 3):col + 4] = 100
    msg.data = data.ravel().tolist()
    m._on_map(msg)
    # The re-validation reads the NEW map: a check that rejects on it must stop the leg.
    monkeypatch.setattr('ridgeback_autonomy.mission.mission_manager_node.path_rejection',
                        lambda path, cand, robot, grid, *a, **k:
                        'path_footprint_occupied' if grid.data.max() >= 100 else None)
    answer(m._goal_checker_set_client)
    assert m.follow_path_client.calls == []
    assert m._validated_legs[-1]['result'].startswith('path_')


def test_the_final_leg_follows_the_checked_straight_connector(manager_factory, monkeypatch):
    from test_parking_clearance import feed
    m = validated(manager_factory, monkeypatch)
    feed(m)
    answer(m._goal_checker_set_client)
    sel = m.parking_plan.selected
    from ridgeback_autonomy.mission.parking_geometry import preparking_pose
    pre = preparking_pose(sel.base_x, sel.base_y, sel.yaw, 0.5)
    m.tf_buffer.x, m.tf_buffer.y, m.tf_buffer.yaw = pre
    follow_done(m.follow_path_client)
    assert m.state == MissionState.NAVIGATING_TO_PARKING
    feed(m)
    answer(m._goal_checker_set_client)
    req = m.follow_path_client.calls[-1][0]
    ends = req.path.poses[0].pose.position, req.path.poses[-1].pose.position
    assert (ends[1].x, ends[1].y) == pytest.approx((sel.base_x, sel.base_y))
    yaws = {round(2 * math.atan2(p.pose.orientation.z, p.pose.orientation.w), 6) for p in req.path.poses}
    assert len(yaws) == 1                                          # held yaw on the connector
    assert [r['leg'] for r in m._validated_legs] == ['preparking', 'final']


# ------------------------------------------------------------------ verified-estimate view rule

def test_an_unreliable_view_is_provisional(manager_factory):
    m = manager_factory(overrides=[Parameter('target_require_verified_estimate', value=True),
                                   Parameter('parking_require_g1_heading', value=True)])
    m.target_heading = SimpleNamespace(yaw_rad=0.0)
    m._target_evidence = {'position_source': 'body_axis', 'heading_known': True, 'heading_status': 'estimated',
                          'reliable_view': False, 'head_verified': False, 'camera_range_m': 5.2}
    assert 'evidence_view' in m._estimate_problems()
    m._target_evidence.update(reliable_view=True, head_verified=True, camera_range_m=2.4)
    assert m._estimate_problems() == {}


# ------------------------------------------------------------------ sustained departure clearance

def _depart_with_radius(manager_factory, monkeypatch, radius, allowance):
    from test_parking_departure import end_wait, parked
    m, _ = parked(manager_factory, monkeypatch)
    m.departure_interaction_radius_m, m.departure_radius_allowance_m = radius, allowance
    end_wait(m)
    assert m.state == MissionState.RETURNING_TO_START and m._departure_route is not None
    answer(m._goal_checker_set_client)
    req, accepted, handle = m.navigation_client.calls[-1]
    accepted.set_result(handle)
    goal = req.pose.pose
    goal = (goal.position.x, goal.position.y, 2 * math.atan2(goal.orientation.z, goal.orientation.w))
    handle.future.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED, result=__import__('nav2_msgs.action', fromlist=['x']).NavigateToPose.Result()))
    return m, goal


def test_navigation_resumes_only_after_a_stop_outside_the_interaction_region(manager_factory, monkeypatch):
    from test_parking_mission_navigation import hold_still
    m, goal = _depart_with_radius(manager_factory, monkeypatch, 0.694, 0.029)
    calls = len(m.navigation_client.calls)
    assert getattr(m, '_departure_settling', False)            # waiting for the stop first
    m.tf_buffer.x, m.tf_buffer.y, m.tf_buffer.yaw = goal       # stopped at the departure goal
    hold_still(m)
    m.tick()
    assert m.departure['settled_g1_gap_m'] >= 0.723 - 1e-6
    assert m.state == MissionState.RETURNING_TO_START and m.last_issue is None
    assert len(m._goal_checker_set_client.calls) >= 1 and len(m.navigation_client.calls) == calls  # return tolerance first


def test_a_stop_inside_the_interaction_region_fails_and_stays_stopped(manager_factory, monkeypatch):
    from test_parking_mission_navigation import hold_still
    m, goal = _depart_with_radius(manager_factory, monkeypatch, 0.694, 0.029)
    hold_still(m)                                                # still at the parked pose
    m.tick()
    assert m.state == MissionState.MISSION_FAILED
    assert m.last_issue.code == 'departure_clearance_not_sustained'


# ------------------------------------------------------------------ elevated-obstacle overlay (P-D)

def test_the_depth_overlay_is_off_by_default_and_complete_when_asked():
    import importlib.util
    from launch import LaunchContext
    spec = importlib.util.spec_from_file_location(
        'nav2_launch_elevated', Path(__file__).resolve().parents[1] / 'launch' / 'includes' / 'nav2.launch.py')
    nav2 = importlib.util.module_from_spec(spec); spec.loader.exec_module(nav2)

    def ctx(value):
        c = LaunchContext(); c.launch_configurations['elevated_obstacle_protection'] = value
        return c
    assert nav2._elevated_obstacles(ctx('false'), 'r100_0001', 'true', '/x.yaml') == ([], [])
    overlay, nodes = nav2._elevated_obstacles(ctx('true'), 'r100_0001', 'true', '/x.yaml')
    assert len(overlay) == 1 and len(nodes) == 1
    import yaml
    doc = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config' / 'elevated_obstacle_protection.yaml').read_text())
    assert doc['collision_monitor']['ros__parameters']['observation_sources'] == ['scan', 'scan_rear', 'depth_obstacles']
    assert 'depth_obstacles' in doc['local_costmap']['local_costmap']['ros__parameters']['voxel_layer']['observation_sources']


# ------------------------------------------------------------------ route check (pilot PC01 findings)

def _mission_route(cand, start, prepark):
    """As the mission builds it: Nav2's path (identity orientations, goal yaw at the end) to the
    pre-parking pose, then the parking pose appended."""
    from geometry_msgs.msg import PoseStamped
    path = PathMsg(); path.header.frame_id = 'map'
    pts = [start[:2]] + [tuple(start[k] + (prepark[k] - start[k]) * i / 20 for k in (0, 1)) for i in range(1, 21)]
    for i, (x, y) in enumerate(pts):
        p = PoseStamped(); p.header.frame_id = 'map'; p.pose.position.x, p.pose.position.y = float(x), float(y)
        yaw = prepark[2] if i == len(pts) - 1 else None
        p.pose.orientation.w = 1.0 if yaw is None else math.cos(yaw / 2)
        p.pose.orientation.z = 0.0 if yaw is None else math.sin(yaw / 2)
        path.poses.append(p)
    q = PoseStamped(); q.header.frame_id = 'map'
    q.pose.position.x, q.pose.position.y = cand.base_x, cand.base_y
    q.pose.orientation.z, q.pose.orientation.w = math.sin(cand.yaw / 2), math.cos(cand.yaw / 2)
    path.poses.append(q)
    return path


def test_the_final_connector_keeps_the_held_yaw_when_the_parking_pose_is_appended(region_cfg, monkeypatch):
    # PC01__a02: route + appended parking pose + driven_poses' own append gave a zero-length last
    # segment; the envelope then swept the rear-first connector beside G1 (g1_keepout, every route).
    from ridgeback_autonomy.mission import parking_feasibility as pf
    g = grid(size_m=8.0)
    plan = plan_parking(g, replace(target(4.0, 4.0), facing_yaw_rad=WEST),
                        replace(region_cfg, candidate_generator='polar'), (1.0, 4.0, 0.0), rays=False)
    cand = next(c for c in plan.candidates if c.status in ('valid', 'selected'))
    out = (math.cos(cand.yaw), math.sin(cand.yaw))          # the parking pose faces away from G1
    prepark = (cand.base_x + 0.5 * out[0], cand.base_y + 0.5 * out[1], cand.yaw)
    start = (prepark[0] + 1.5 * out[0], prepark[1] + 1.5 * out[1], cand.yaw)
    route = _mission_route(cand, start, prepark)
    args = (route, cand, start, g, plan.target, region_cfg, plan.keepout_radius_m)
    assert path_rejection(*args, heading_envelope_rad=0.6) is None
    monkeypatch.setattr(pf, '_connector_index', lambda poses: len(poses) - 2)    # the old rule
    assert path_rejection(*args, heading_envelope_rad=0.6) == 'path_heading_envelope_g1_keepout'


def test_the_vectorized_sweep_matches_the_per_footprint_reference(region_cfg):
    import random
    from ridgeback_autonomy.mission import parking_feasibility as pf
    rng = random.Random(7)
    g = grid(size_m=8.0)
    fill(g, 2.0, 2.0, 2.3, 4.0, 100); fill(g, 5.0, 1.0, 5.2, 1.4, -1); fill(g, 6.5, 6.0, 7.0, 6.4, 100)
    tgt = target(4.0, 4.0)
    for _ in range(80):
        poses = [(rng.uniform(0.3, 7.7), rng.uniform(0.3, 7.7), rng.uniform(-3.1, 3.1)) for _ in range(rng.randint(2, 5))]
        for env in (0.0, 0.6):
            s, ex = pf._route_samples(poses, g, env)
            new = pf._first_failure(s, g, region_cfg, tgt, 0.29)
            new = new if new is not None else ('path_sampling_budget_exceeded' if ex else None)
            assert new == pf._swept_reference(poses, g, region_cfg, tgt, 0.29, env)
