"""Non-driving motion evidence, swept paths, action lifecycle and drift tests."""

import math
from types import SimpleNamespace

import numpy as np
import pytest
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path, Odometry
from nav2_msgs.action import ComputePathToPose
from rclpy.task import Future

from ridgeback_autonomy.mission.motion_settlement import MotionSettlement
from ridgeback_autonomy.mission.parking_feasibility import (
    PlanningSnapshot, path_rejection, path_length, candidate_groups, select_path_candidate,
)
from ridgeback_autonomy.mission.parking_planner import CandidateDecision, GridSnapshot, PlannerConfig
from ridgeback_autonomy.mission.mission_manager_node import MissionState
from test_parking_planner import target, grid, fill, CONFIG, SYNTHETIC_CONFIG, APPROACH_FROM_WEST
from test_mission_manager import (
    manager_factory, planning_manager, PLAN_NOW_NS, occupancy_map, FakePauseClient,
    trigger_response, start_search, confirm_target, WallClock,
)


def stopped(m, first=1.0, wall=0.0):
    for i in range(21):
        ns = int((first + i * 0.1) * 1e9)
        m.observe((0.,) * 6, ns, ns, wall + i * .1)
    return ns, wall + 2.


def test_stationary_requires_two_clocks_and_fresh_continuous_samples():
    m = MotionSettlement()
    ns, wall = stopped(m)
    assert m.ready(ns, wall)
    assert not m.ready(ns, wall + .6)
    assert m.reason == 'odometry_stale'


@pytest.mark.parametrize('problem,reason', [
    ('moving', 'robot_moving'), ('rotating', 'robot_moving'),
    ('nan', 'odometry_nonfinite'), ('inf', 'odometry_nonfinite'),
    ('old', 'odometry_stale'), ('future', 'odometry_timestamp'),
    ('frame', 'odometry_frame'), ('repeat', 'odometry_not_advancing'),
])
def test_bad_odometry_resets_evidence(problem, reason):
    m = MotionSettlement()
    ns, wall = stopped(m)
    v = [0.] * 6
    if problem == 'moving': v[0] = .006
    if problem == 'rotating': v[5] = .006
    if problem == 'nan': v[2] = float('nan')
    if problem == 'inf': v[3] = float('inf')
    stamp = ns + 100_000_000
    now = stamp
    if problem == 'old': now += 600_000_000
    if problem == 'future': now -= 100_000_001   # beyond the sim-clock skew allowance
    if problem == 'repeat': stamp = ns
    m.observe(v, stamp, now, wall + .1, frame_valid=problem != 'frame')
    assert not m.ready(now, wall + .1)
    assert m.reason == reason


def test_spike_or_message_gap_restarts_full_stability_interval():
    m = MotionSettlement()
    ns, wall = stopped(m)
    m.observe((.1, 0, 0, 0, 0, 0), ns + 1, ns + 1, wall)
    ns, wall = stopped(m, first=4., wall=3.)
    assert m.ready(ns, wall)
    m.observe((0.,) * 6, ns + 600_000_000, ns + 600_000_000, wall + .6)
    assert not m.ready(ns + 600_000_000, wall + .6)


def pose(x, y, yaw=0., stamp_ns=PLAN_NOW_NS):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp.sec, p.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def path(poses):
    p = Path()
    p.header = pose(0, 0).header
    p.poses = [pose(*v) for v in poses]
    return p


def path_fixture():
    g = grid(size_m=8.)
    c = CandidateDecision(3., 4., 3., 4.2, 0., 'valid', 'footprint_free', .6)
    start = (1., 4.2, 0.)
    return g, c, start, path([start, (3., 4.2, 0.)])


def test_valid_path_and_original_path_length():
    g, c, start, p = path_fixture()
    assert path_rejection(p, c, start, g, target(), CONFIG, .29) is None
    assert path_length(p) == pytest.approx(2.)


@pytest.mark.parametrize('problem,reason', [
    ('empty', 'empty_path'), ('frame', 'path_frame'), ('pose_frame', 'path_pose_frame'),
    ('nan', 'path_nonfinite_or_invalid_rotation'), ('quat', 'path_nonfinite_or_invalid_rotation'),
    ('start', 'path_start_mismatch'), ('end', 'path_goal_mismatch'),
    ('yaw', 'path_goal_yaw_mismatch'), ('unknown', 'path_footprint_unknown'),
    ('occupied', 'path_footprint_occupied'), ('bounds', 'path_footprint_out_of_bounds'),
    ('g1', 'path_g1_keepout'),
])
def test_unsafe_path_cannot_override_parking_safety(problem, reason):
    g, c, start, p = path_fixture()
    if problem == 'empty': p.poses = []
    if problem == 'frame': p.header.frame_id = 'odom'
    if problem == 'pose_frame': p.poses[0].header.frame_id = 'odom'
    if problem == 'nan': p.poses[0].pose.position.x = float('nan')
    if problem == 'quat': p.poses[0].pose.orientation.w = 0.
    if problem == 'start': p.poses[0].pose.position.x += .3
    if problem == 'end': p.poses[-1].pose.position.x += .3
    if problem == 'yaw': p.poses[-1] = pose(3, 4.2, .3)
    if problem in ('unknown', 'occupied'):
        # Obstacle between two sparse path vertices, not at either endpoint.
        g.data[84, 40] = -1 if problem == 'unknown' else 100
    if problem == 'bounds':
        start = (.1, 4.2, 0.); p.poses[0] = pose(*start)
    t = target(2., 4.2) if problem == 'g1' else target()
    assert path_rejection(p, c, start, g, t, CONFIG, .29) == reason


def test_drift_guard_detects_translation_and_rotation_not_just_age():
    s = PlanningSnapshot((1., 2., 0., 10), (.1, 0., 0., 10))
    assert s.changed((1., 2., 0., 11), (.1, 0., 0., 11)) is None
    assert s.changed((1.06, 2., 0., 11), (.1, 0., 0., 11)) == 'robot_changed'
    assert s.changed((1., 2., 0., 11), (.16, 0., 0., 11)) == 'map_odom_changed'
    assert s.changed((1., 2., 0., 11), (.1, 0., .04, 11)) == 'map_odom_changed'
    assert s.changed(None, (.1, 0., 0., 11)) == 'planning_tf_unavailable'


@pytest.mark.parametrize('case,robot,map_odom,expected', [
    ('stationary', (1.,2.,0.,11), (.1,0.,0.,11), None),
    ('slam_correction', (1.06,2.,0.,11), (.16,0.,0.,11), 'robot_changed'),
    ('physical_translation', (1.06,2.,0.,11), (.1,0.,0.,11), 'robot_changed'),
    ('physical_rotation', (1.,2.,.04,11), (.1,0.,0.,11), 'robot_changed'),
])
def test_snapshot_guard_keeps_map_correction_and_physical_motion_unsafe(case,robot,map_odom,expected):
    snapshot=PlanningSnapshot((1.,2.,0.,10),(.1,0.,0.,10))
    assert snapshot.changed(robot,map_odom)==expected
    if case=='slam_correction':
        # Same odom-frame robot position; map-frame parking coordinates changed.
        assert robot[0]-map_odom[0]==pytest.approx(snapshot.robot[0]-snapshot.map_odom[0])
        assert snapshot.changed(snapshot.robot,map_odom)=='map_odom_changed'


def test_stable_robot_cannot_make_an_expired_target_snapshot_valid(manager_factory):
    manager,_=planning_manager(manager_factory,map_msg=occupancy_map())
    manager.test_ros_ns=PLAN_NOW_NS+6_000_000_000
    manager.tf_buffer.stamp_ns=manager.test_ros_ns
    manager.latest_map=occupancy_map(stamp_ns=manager.test_ros_ns)
    for i in range(21):
        stamp=manager.test_ros_ns-2_000_000_000+i*100_000_000
        manager.motion.observe((0.,)*6,stamp,stamp,i*.1)
    assert manager.motion.ready(manager.test_ros_ns,manager._monotonic())
    assert manager._plan_invalid_reason()=='target_stale'


def test_bounded_groups_preserve_priority_and_path_length_is_final_tier():
    from ridgeback_autonomy.mission.parking_planner import plan_parking
    plan = plan_parking(grid(), target(), CONFIG, APPROACH_FROM_WEST)
    groups = candidate_groups(plan, APPROACH_FROM_WEST, 3)
    assert all(len(g) <= 3 for g in groups)
    labels = [g[0].preference_label for g in groups]
    assert list(dict.fromkeys(labels)) == ['approach_side', 'approach_front', 'approach_back']
    assert labels == sorted(labels, key=['approach_side', 'approach_front', 'approach_back'].index)
    a, b = groups[0][:2]
    a.reach_error_m = b.reach_error_m = .05
    a.clearance_m = b.clearance_m = .5
    a.path_length_m, b.path_length_m = 5., 2.
    assert select_path_candidate([a, b], .05) is b


class Handle:
    accepted = True

    def __init__(self):
        self.future = Future()
        self.cancels = 0
        self.cancel_futures = []

    def get_result_async(self): return self.future

    def cancel_goal_async(self):
        self.cancels += 1
        self.cancel_futures.append(Future())
        return self.cancel_futures[-1]


class Client:
    def __init__(self): self.calls = []
    def server_is_ready(self): return True

    def send_goal_async(self, request):
        f, h = Future(), Handle()
        self.calls.append((request, f, h))
        return f


def running(manager_factory, monkeypatch):
    client = Client()
    manager, published = planning_manager(manager_factory, map_msg=occupancy_map())
    manager.compute_path_client = client
    # Pure swept-path checks are tested above; isolate asynchronous orchestration here.
    monkeypatch.setattr('ridgeback_autonomy.mission.mission_manager_node.path_rejection', lambda *a, **k: None)
    manager._next_path(now_ns=PLAN_NOW_NS)
    return manager, client, published


def finish(client, *, error=0, empty=False, status=GoalStatus.STATUS_SUCCEEDED):
    req, f, h = client.calls[-1]
    if not f.done(): f.set_result(h)
    result = ComputePathToPose.Result()
    result.error_code = error
    result.path.header = req.goal.header
    if not empty: result.path.poses = [req.start, req.goal]
    h.future.set_result(SimpleNamespace(status=status, result=result))


def test_pause_acknowledgment_does_not_bypass_physical_stop(manager_factory):
    m = manager_factory(pause_client=FakePauseClient(trigger_response(True)))
    start_search(m); confirm_target(m)
    assert m.state == MissionState.SETTLING_MOTION
    assert m.target_position is None and m.parking_plan is None
    m._monotonic.value = 11.
    m.tick()
    assert m.state == MissionState.MOTION_SETTLEMENT_FAILED
    assert m.last_issue.code == 'motion_settlement_timeout'


def test_path_requests_are_serial_and_first_failure_tries_next(manager_factory, monkeypatch):
    m, c, _ = running(manager_factory, monkeypatch)
    m._next_path(now_ns=PLAN_NOW_NS)
    assert len(c.calls) == 1
    req = c.calls[0][0]
    assert req.use_start and req.planner_id == 'GridBased'
    assert req.start.header.frame_id == req.goal.header.frame_id == 'map'
    finish(c, error=208, status=GoalStatus.STATUS_ABORTED)
    m._next_path(now_ns=PLAN_NOW_NS)
    assert len(c.calls) == 2
    finish(c)
    while m.state == MissionState.EVALUATING_PARKING_PATHS:
        m._next_path(now_ns=PLAN_NOW_NS)
        if m._path_busy: finish(c)
    assert m.state == MissionState.PARKING_PATH_FEASIBLE
    assert m.parking_plan.selected.path_status == 'valid'
    assert m.parking_plan.selected_path is not None
    assert not hasattr(m, 'navigate_to_pose_client')


def test_empty_path_rejected_by_actual_validator(manager_factory):
    m, _ = planning_manager(manager_factory, map_msg=occupancy_map())
    c = Client(); m.compute_path_client = c
    m._next_path(now_ns=PLAN_NOW_NS); finish(c, empty=True)
    assert any(a.path_reason == 'empty_path' for a in m.parking_plan.candidates)


def test_planner_timeout_cancels_without_releasing_unresolved_goal(manager_factory, monkeypatch):
    m, c, _ = running(manager_factory, monkeypatch)
    _, f, h = c.calls[0]; f.set_result(h)
    # Keep the physical-stationarity evidence current; test the action deadline itself.
    monkeypatch.setattr(m, '_plan_invalid_reason', lambda *a: None)
    m._monotonic.value += 3.1
    m.tick()
    assert m.state == MissionState.PARKING_PLANNING_FAILED
    assert m.last_issue.code == 'planner_timeout'
    assert h.cancels == 1 and m._path_busy
    finish(c, status=GoalStatus.STATUS_CANCELED)
    assert not m._path_busy
    assert m.state == MissionState.PARKING_PLANNING_FAILED


def test_cancel_pending_acceptance_cancels_late_handle_and_ignores_result(manager_factory, monkeypatch):
    m, c, published = running(manager_factory, monkeypatch)
    m.cancel_mission()
    _, f, h = c.calls[0]; f.set_result(h)
    assert h.cancels == 1 and m._path_busy
    finish(c, status=GoalStatus.STATUS_CANCELED)
    assert m.state == MissionState.MISSION_CANCELED
    assert published['markers'][-1].markers[0].action == 3


def test_changed_map_during_request_cannot_produce_valid_selection(manager_factory, monkeypatch):
    m, c, _ = running(manager_factory, monkeypatch)
    m.latest_map = occupancy_map(frame='odom')
    finish(c)
    assert m.state == MissionState.PARKING_PLANNING_FAILED
    assert 'map_frame_odom' in m.last_issue.reason


def test_source_time_map_odom_is_required(manager_factory):
    m, _ = planning_manager(manager_factory)
    m._target_map_odom = None
    m._on_map(occupancy_map())
    m.try_plan_parking(m._monotonic(), now_ns=PLAN_NOW_NS)
    assert m.state == MissionState.PARKING_PLANNING_FAILED
    assert m.last_issue.code == 'parking_tf_unavailable'


def test_bounded_search_exhaustion_is_not_claimed_as_fully_blocked(manager_factory, monkeypatch):
    m, c, _ = running(manager_factory, monkeypatch)
    while m.state == MissionState.EVALUATING_PARKING_PATHS:
        finish(c, error=208, status=GoalStatus.STATUS_ABORTED)
        m._next_path(now_ns=PLAN_NOW_NS)
    assert m.last_issue.code == 'route_budget_exhausted'      # untested poses remain
    assert len(c.calls) <= 18
    assert m.parking_plan.selected is None


@pytest.mark.parametrize('change,expected', [('robot', 'robot_changed'), ('frame', 'map_odom_changed'),
                                           ('target_age', 'target_stale'), ('map_age', 'map_stale')])
def test_selected_snapshot_is_invalidated_and_visualization_cleared(manager_factory, monkeypatch, change, expected):
    m, c, published = running(manager_factory, monkeypatch)
    while m.state == MissionState.EVALUATING_PARKING_PATHS:
        finish(c)
        m._next_path(now_ns=PLAN_NOW_NS)
    assert m.state == MissionState.PARKING_PATH_FEASIBLE
    if change == 'robot': m.tf_buffer.x += .06
    if change == 'frame':
        old = m._target_map_odom
        monkeypatch.setattr(m, '_map_odom', lambda *a: (old[0] + .06, old[1], old[2], old[3]))
    if change == 'map_age': m.latest_map.header.stamp.sec -= 6
    if change == 'target_age':
        m.test_ros_ns += 6_000_000_000
        monkeypatch.setattr(m.motion, 'ready', lambda *a: True)
    m.tick()
    assert m.state == MissionState.PARKING_PLANNING_FAILED
    assert expected in m.last_issue.reason
    assert m.parking_plan.selected_path is None
    assert published['markers'][-1].markers[0].action == 3


def test_reset_does_not_overlap_unsettled_path_goal(manager_factory, monkeypatch):
    m, c, _ = running(manager_factory, monkeypatch)
    _, f, h = c.calls[0]; f.set_result(h)
    m.reset_mission()
    assert m._path_busy and h.cancels == 1
    finish(c, status=GoalStatus.STATUS_CANCELED)
    assert not m._path_busy
    assert m.state == MissionState.WAITING_FOR_START_POSE


def test_rejected_goal_acceptance_can_try_next_without_cancel(manager_factory, monkeypatch):
    m, c, _ = running(manager_factory, monkeypatch)
    _, f, h = c.calls[0]; h.accepted = False; f.set_result(h)
    m._next_path(now_ns=PLAN_NOW_NS)
    assert len(c.calls) == 2 and h.cancels == 0


def test_odometry_callback_validates_frames_and_twist(manager_factory):
    m = manager_factory(pause_client=FakePauseClient(trigger_response(True)))
    start_search(m); confirm_target(m)
    msg = Odometry()
    msg.header.stamp = pose(0, 0).header.stamp
    msg.header.frame_id, msg.child_frame_id = 'odom', 'wrong_base'
    m._on_odometry(msg)
    assert m.motion.reason == 'odometry_frame'
    msg.child_frame_id = 'base_link'
    msg.twist.twist.linear.x = float('nan')
    m._on_odometry(msg)
    assert m.motion.reason == 'odometry_nonfinite'


def slow_planning_manager(manager_factory, monkeypatch):
    from ridgeback_autonomy.mission import mission_manager_node as module
    clock = WallClock()
    original = module.plan_parking
    def delayed(*args, **kwargs):
        plan = original(*args, **kwargs)
        clock.value += .6  # Single-threaded callback cannot dispatch odometry here.
        return plan
    monkeypatch.setattr(module, 'plan_parking', delayed)
    manager, _ = planning_manager(manager_factory, map_msg=occupancy_map(), clock=clock)
    return manager, clock


def test_slow_geometry_waits_for_fresh_real_odometry_before_path_checks(manager_factory, monkeypatch):
    m, clock = slow_planning_manager(manager_factory, monkeypatch)
    assert m.state == MissionState.PARKING_CANDIDATES_READY
    assert not m._path_busy and m.motion.max_age_s == .5
    first_ns, first_wall = m.test_ros_ns, clock.value
    for i in range(22):
        m.test_ros_ns = first_ns + (i+1)*100_000_000
        m.tf_buffer.stamp_ns = m.test_ros_ns
        clock.value = first_wall + (i+1)*.1
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(m.test_ros_ns, 1_000_000_000)
        m._on_odometry(msg)
        m.tick()
        if i < 20:
            assert m.state == MissionState.PARKING_CANDIDATES_READY
    assert m.state == MissionState.EVALUATING_PARKING_PATHS
    assert m.motion.ready(m.test_ros_ns, clock.value)
    assert m.last_issue is None


def test_post_planning_odometry_wait_is_bounded_and_never_invents_a_stop(manager_factory, monkeypatch):
    m, clock = slow_planning_manager(manager_factory, monkeypatch)
    assert m.state == MissionState.PARKING_CANDIDATES_READY
    clock.value += m.motion_settlement_timeout_s + .1
    m.tick()
    assert m.state == MissionState.PARKING_PLANNING_FAILED
    assert m.last_issue.code == 'motion_settlement_timeout'
    assert not m._path_busy and not m.motion.ready(m.test_ros_ns, clock.value)


def test_oversized_path_is_rejected_with_finite_work():
    g, c, start, p = path_fixture()
    p.poses = [pose(1, 4.2)] * 2001
    assert path_rejection(p, c, start, g, target(), CONFIG, .29) == 'path_sampling_budget_exceeded'


def test_safety_polling_uses_steady_clock_and_missing_server_times_out(manager_factory):
    from rclpy.clock import ClockType
    m, _ = planning_manager(manager_factory, map_msg=occupancy_map())
    assert m.control_timer.clock.clock_type == ClockType.STEADY_TIME
    # Keep ROS time fixed; a wall-time deadline must still fail instead of hanging.
    m._monotonic.value = m._path_batch_deadline + .1
    # Freshness may fail first: neither outcome may select a path or keep evaluating.
    m.tick()
    assert m.state == MissionState.PARKING_PLANNING_FAILED
    assert m.parking_plan.selected is None


def test_groups_take_each_sectors_best_reach_not_the_outer_edge():
    from ridgeback_autonomy.mission.parking_planner import plan_parking, preference
    plan = plan_parking(grid(), target(), CONFIG, APPROACH_FROM_WEST)
    t = plan.target
    sector = lambda c: math.floor(math.atan2(c.task_y - t.y, c.task_x - t.x) / (math.pi / 4))
    rank = lambda c: preference(c.task_x, c.task_y, t, APPROACH_FROM_WEST)[0]
    valid = [c for c in plan.candidates if c.status in ('valid', 'selected')]
    seen = set()
    for group in candidate_groups(plan, APPROACH_FROM_WEST):
        if rank(group[0]) in seen:
            continue            # a class's later batches hold what its first one left
        seen.add(rank(group[0]))
        for key in {sector(c) for c in group}:
            picked = min(c.reach_error_m for c in group if sector(c) == key)
            best = min(c.reach_error_m for c in valid
                       if sector(c) == key and rank(c) == rank(group[0]))
            assert picked <= best + plan.resolution_m


def test_sim_clock_lagging_odometry_by_a_few_ms_keeps_evidence():
    m = MotionSettlement()
    ns, wall = stopped(m)
    m.observe((0.,) * 6, ns + 100_000_000, ns + 95_000_000, wall + .1)
    assert m.ready(ns + 95_000_000, wall + .1)


def test_unknown_cells_under_the_robot_itself_do_not_block_its_route():
    g, c, start, p = path_fixture()
    g.data[80:89, 15:26] = -1           # unseen floor beneath the start footprint
    assert path_rejection(p, c, start, g, target(), CONFIG, .29) is None
    assert (g.data[80:89, 15:26] == -1).all()   # the caller's grid is not modified
    g.data[84, 20] = 100                # a real obstacle there still rejects
    assert path_rejection(p, c, start, g, target(), CONFIG, .29) == 'path_footprint_occupied'
    g.data[84, 20] = -1
    g.data[84, 40] = -1                 # unknown beyond the robot still rejects
    assert path_rejection(p, c, start, g, target(), CONFIG, .29) == 'path_footprint_unknown'


# NavFn returns intermediate poses with the identity orientation (yaw 0) and the
# Omni MPPI controller ignores path orientations (use_path_orientations: false).
def test_placeholder_headings_keep_the_robot_yaw_past_unknown_space_behind_it():
    g = grid(size_m=8.)
    g.data[:, :15] = -1                       # never observed behind the robot (x < 0.75)
    c = CandidateDecision(3.5, 4.2, 3., 4.2, .31, 'valid', 'footprint_free', .5)
    start = (1., 4.2, .31)                    # robot not aligned with the placeholder yaw 0
    p = path([start[:2], (2., 4.2), (3., 4.2, .31)])
    assert path_rejection(p, c, start, g, target(), CONFIG, .29) is None
    # A meaningful intermediate heading is still a rotation, swept into the unknown space.
    p.poses[1] = pose(2., 4.2, -.3)
    p.poses.insert(1, pose(1., 4.2, -.3))
    assert path_rejection(p, c, start, g, target(), CONFIG, .29) == 'path_footprint_unknown'


@pytest.mark.parametrize('yaw,expected', [(math.pi / 2, None), (0., 'path_footprint_occupied')])
def test_holonomic_translation_checks_the_actual_heading_not_the_travel_direction(yaw, expected):
    g = grid(size_m=8.)
    fill(g, 0., 0., 3.48, 8., 100)            # 1.0 m corridor along +y: narrower than the
    fill(g, 4.52, 0., 8., 8., 100)            # robot's length, wider than its width
    c = CandidateDecision(4., 5.5, 4., 5., yaw, 'valid', 'footprint_free', .5)
    start = (4., 2., yaw)
    p = path([start[:2], (4., 3.), (4., 4.), (4., 5., yaw)])
    assert path_rejection(p, c, start, g, target(7., 7.), SYNTHETIC_CONFIG, .29) == expected


def test_genuine_rotation_to_the_goal_yaw_is_swept():
    g = grid(size_m=8.)
    c = CandidateDecision(2.5, 5., 2.5, 4.7, math.pi / 2, 'valid', 'footprint_free', .3)
    start = (1., 4.2, 0.)
    # Placeholder, then the planner's goal pose (pre-parking) and the final approach.
    p = path([start, (1.75, 4.2), (2.5, 4.2, math.pi / 2), (2.5, 4.7, math.pi / 2)])
    assert path_rejection(p, c, start, g, target(7., 7.), SYNTHETIC_CONFIG, .29) is None
    g.data[72, 49] = 100                      # (2.475, 3.625): touched only mid-rotation
    assert path_rejection(p, c, start, g, target(7., 7.), SYNTHETIC_CONFIG, .29) == 'path_footprint_occupied'
    g.data[72, 49] = 0
    p.poses[-1] = pose(2.5, 4.7, math.pi / 2 - .3)   # final parking orientation still enforced
    assert path_rejection(p, c, start, g, target(7., 7.), SYNTHETIC_CONFIG, .29) == 'path_goal_yaw_mismatch'


def test_route_starts_at_the_robot_not_the_planners_grid_snapped_start_cell():
    g = grid(size_m=8.)
    g.data[:, :10] = -1                       # unseen right behind the robot (x < 0.5)
    c = CandidateDecision(3.5, 4.2, 3., 4.2, 0., 'valid', 'footprint_free', .5)
    start = (1.02, 4.2, 0.)                   # rear edge 4.8 cm from the unknown cells
    # NavFn's first pose is the start cell's point, 4.5 cm behind the robot.
    p = path([(.98, 4.18), (2., 4.2), (3., 4.2)])
    assert path_rejection(p, c, start, g, target(), CONFIG, .29) is None
    p.poses.insert(1, pose(.7, 4.2))          # a route that really backs into it
    assert path_rejection(p, c, start, g, target(), CONFIG, .29) == 'path_footprint_unknown'
    p = path([(1.15, 4.2), (2., 4.2), (3., 4.2)])
    assert path_rejection(p, c, start, g, target(), CONFIG, .29) == 'path_start_mismatch'


def test_every_snapped_start_pose_is_skipped_not_only_the_first():
    # 2026-11-05 workstation run: NavFn began with two poses at the start cell,
    # 6 cm behind the robot; sweeping that back-step put the rear edge on unseen
    # cells beside the robot and rejected all 21 routes.
    g = grid(size_m=8.)
    g.data[:, :10] = -1                       # unseen right behind the robot (x < 0.5)
    c = CandidateDecision(3.5, 4.2, 3., 4.2, 0., 'valid', 'footprint_free', .5)
    start = (1.02, 4.2, 0.)
    p = path([(.98, 4.18), (.96, 4.2), (2., 4.2), (3., 4.2)])
    assert path_rejection(p, c, start, g, target(), CONFIG, .29) is None
    p = path([(.98, 4.18), (.96, 4.2), (.85, 4.2), (2., 4.2), (3., 4.2)])
    assert path_rejection(p, c, start, g, target(), CONFIG, .29) == 'path_footprint_unknown'


def test_floor_under_the_mission_start_footprint_is_not_unknown_to_the_robot():
    g = grid(size_m=8.)
    g.data[:, :29] = -1                       # never observed: behind the sensor at spawn (x < 1.45)
    c = CandidateDecision(3.5, 4.2, 3., 4.2, 0., 'valid', 'footprint_free', .5)
    mission_start = (1., 4.2, 0.)             # the robot stood here; the floor under it is unseen
    start = (1.3, 4.05, 0.)                   # returned near it, not exactly onto it
    p = path([start[:2], (1.3, 4.2), (3., 4.2)])
    assert path_rejection(p, c, start, g, target(), SYNTHETIC_CONFIG, .29) == 'path_footprint_unknown'
    assert path_rejection(p, c, start, g, target(), SYNTHETIC_CONFIG, .29, occupied=(mission_start,)) is None
    g.data[90, 23] = 100                      # an obstacle there is still an obstacle
    assert path_rejection(p, c, start, g, target(), SYNTHETIC_CONFIG, .29,
                          occupied=(mission_start,)) == 'path_footprint_occupied'
    g.data[90, 23] = -1
    p = path([start[:2], (1.3, 4.4), (3., 4.4)])   # beyond that footprint it stays unknown
    c = CandidateDecision(3.5, 4.4, 3., 4.4, 0., 'valid', 'footprint_free', .5)
    assert path_rejection(p, c, start, g, target(), SYNTHETIC_CONFIG, .29,
                          occupied=(mission_start,)) == 'path_footprint_unknown'


def test_selected_candidate_is_driven_straight_in_from_its_preparking_pose():
    from builtin_interfaces.msg import Time as TimeMsg
    from ridgeback_autonomy.mission.mission_manager_node import MissionManagerNode
    from ridgeback_autonomy.mission.parking_feasibility import pose_xyyaw
    from ridgeback_autonomy.mission.parking_geometry import (
        normalize_angle, preparking_pose, rotated_footprint_vertices)
    from ridgeback_autonomy.mission.parking_planner import footprint_rejection_reason, plan_parking
    g = grid(size_m=8., origin=(-1., -1.))
    plan = plan_parking(g, target(), CONFIG, APPROACH_FROM_WEST)
    sel = plan.selected
    pre = preparking_pose(sel.base_x, sel.base_y, sel.yaw, .5)
    # Pre-parking lies 0.5 m further out on the same axis: the final leg backs toward G1.
    assert math.hypot(pre[0] - 3., pre[1] - 3.) == pytest.approx(
        math.hypot(sel.base_x - 3., sel.base_y - 3.) + .5)
    # The goals Nav2 receives carry exactly the candidate yaw, including near +-pi.
    node = SimpleNamespace(map_frame='map', get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(to_msg=TimeMsg)))
    for yaw in (sel.yaw, math.pi, -math.pi + 1e-6, 3.1, -3.1):
        msg = MissionManagerNode._pose_stamped(node, sel.base_x, sel.base_y, yaw)
        assert normalize_angle(pose_xyyaw(msg.pose)[2] - yaw) == pytest.approx(0., abs=1e-9)
    # As the node does: the Nav2 path to pre-parking plus the appended final pose.
    start = preparking_pose(*pre, 1.)
    route = path([start, pre, (sel.base_x, sel.base_y, sel.yaw)])
    assert path_rejection(route, sel, start, g, target(), CONFIG, plan.keepout_radius_m) is None
    # A table leg inside the pre-parking footprint only: the parking pose stays
    # geometrically valid, but its route is not feasible.
    lx, ly = g.map_to_local(*preparking_pose(*pre, .3)[:2])
    g.data[int(ly // g.resolution), int(lx // g.resolution)] = 100
    final = rotated_footprint_vertices(CONFIG.footprint, sel.base_x, sel.base_y, sel.yaw)
    assert footprint_rejection_reason(final, g, CONFIG.occupied_threshold) is None
    assert path_rejection(route, sel, start, g, target(), CONFIG,
                          plan.keepout_radius_m) == 'path_footprint_occupied'


# Gazebo spawn: an isolated occupied cell at (0.017, -0.001), under the robot's
# start footprint, rejected every route. Its source was the simulator's corrupted
# first LiDAR ray (fixed in the Gazebo adapter); the map check itself must still
# treat any occupied cell under the robot as an obstacle.
def _set(g, x, y, value):
    lx, ly = g.map_to_local([x], [y])
    g.data[int(ly[0] // g.resolution), int(lx[0] // g.resolution)] = value


@pytest.mark.parametrize('case,cells,expected', [
    ('free start footprint', [], None),
    ('reproduced phantom start cell', [(0.017, -0.001, 100)], 'path_footprint_occupied'),
    ('real obstacle inside the footprint', [(0.30, 0.20, 100)], 'path_footprint_occupied'),
    ('obstacle just outside the rear edge', [(-0.575, 0.0, 100)], None),
    ('obstacle touching the rear edge', [(-0.525, 0.0, 100)], 'path_footprint_occupied'),
    ('route crosses an obstacle', [(1.25, 0.0, 100)], 'path_footprint_occupied'),
    ('unseen floor under the robot', [(x, y, -1) for x in (-0.3, 0.0, 0.3) for y in (-0.2, 0.2)], None),
    ('unknown on the route', [(1.25, 0.0, -1)], 'path_footprint_unknown'),
])
def test_start_footprint_occupancy_is_never_waived(case, cells, expected):
    g = grid(size_m=8., origin=(-2., -2.))
    c = CandidateDecision(2.5, 0., 2.5, 0., 0., 'valid', 'footprint_free', .5)
    start = (0., 0., 0.)
    for x, y, value in cells:
        _set(g, x, y, value)
    p = path([start, (1.25, 0.), (2.5, 0., 0.)])
    assert path_rejection(p, c, start, g, target(5., 5.), SYNTHETIC_CONFIG, .29,
                          occupied=(start,)) == expected, case


def test_a_pose_closer_to_a_mapped_obstacle_than_the_lidar_margin_is_not_valid():
    """The 2026-11-08 gz_standard run chose poses 0.017 and 0.079 m from G1's mapped legs;
    the live LiDAR check (0.05 m margin) vetoed both approaches."""
    from dataclasses import replace as _replace
    from ridgeback_autonomy.mission.parking_planner import (
        GridSnapshot, PlannerConfig, TargetReference, plan_parking, points_to_polygon_distance)
    from ridgeback_autonomy.mission.parking_geometry import rotated_footprint_vertices
    footprint = ((0.497, 0.264), (0.347, 0.414), (-0.347, 0.414), (-0.497, 0.264),
                 (-0.497, -0.264), (-0.347, -0.414), (0.347, -0.414), (0.497, -0.264))
    res, size = 0.05, 120
    data = np.zeros((size, size), dtype=np.int16)
    grid = GridSnapshot('map', 0, res, size, size, -3.0, -3.0, 0.0, data)
    # G1's legs as a SLAM map can spread them: occupied cells up to 0.25 m from G1.
    rows, cols = np.mgrid[0:size, 0:size]
    x, y = grid.cell_centers(cols, rows)
    data[np.hypot(x, y) <= 0.25] = 100
    target = TargetReference(x=0.0, y=0.0, frame_id='map', stamp_ns=0,
                             reference='generic_target_position', is_foot_midpoint=False,
                             source='test')
    loose = PlannerConfig(footprint=footprint, reach_allowance_m=0.06)
    strict = _replace(loose, min_obstacle_clearance_m=0.08)
    before = plan_parking(grid, target, loose, None, rays=False)
    after = plan_parking(grid, target, strict, None, rays=False)
    occupied = (x[data >= 50], y[data >= 50])

    def clearance(c):
        polygon = rotated_footprint_vertices(footprint, c.base_x, c.base_y, c.yaw)
        return float(points_to_polygon_distance(occupied[0], occupied[1], polygon).min())
    assert any(clearance(c) < 0.08 for c in before.candidates if c.status in ('valid', 'selected'))
    valid = [c for c in after.candidates if c.status in ('valid', 'selected')]
    assert valid and all(clearance(c) >= 0.08 for c in valid)
    assert any(c.reason == 'obstacle_clearance' for c in after.candidates)


# Strict G1-relative order through the mission's route checks: right, left, front, rear,
# then diagonal positions. ``path_rejection`` stands in for the swept-route check (tested
# above) and records the class of every route checked.
from ridgeback_autonomy.mission.parking_planner import preference
from test_mission_manager import FakeTfBuffer, enter_localization, localize
from rclpy.parameter import Parameter

WEST = math.pi
ORDER = ['g1_right', 'g1_left', 'g1_front', 'g1_rear', 'g1_other']


# The strict a7b790e..a08636e order, which these tests pin (the default is lateral-equal).
LEGACY_OVERRIDES = (Parameter('parking_direction_tiers', value=['lateral', 'front', 'rear', 'other']),
                    Parameter('parking_side_preference_enabled', value=True),
                    Parameter('parking_preferred_side', value='right'))


def facing_manager(manager_factory, monkeypatch, blocked_classes=(), yaw=WEST,
                   overrides=LEGACY_OVERRIDES):
    m = manager_factory(tf_buffer=FakeTfBuffer(stamp_ns=PLAN_NOW_NS),
                        pause_client=FakePauseClient(trigger_response(True, 'safe')),
                        overrides=list(overrides))
    published = {'state': [], 'logs': []}
    m.state_publisher.publish = published['state'].append
    m.parking_marker_publisher.publish = lambda msg: None
    m._on_map(occupancy_map())
    enter_localization(m)
    m.target_heading = SimpleNamespace(yaw_rad=yaw, support_points=200, inlier_fraction=1.0)
    m._observe_target_body = lambda: None          # this heading, as if depth had shown it
    localize(m)
    assert m.parking_plan.target.facing_yaw_rad == pytest.approx(yaw)
    checked = []

    def route(path, candidate, *a, **k):
        label = preference(candidate.task_x, candidate.task_y, m.parking_plan.target, None)[1]
        checked.append(label)
        return 'path_footprint_occupied' if label in blocked_classes else None
    monkeypatch.setattr('ridgeback_autonomy.mission.mission_manager_node.path_rejection', route)
    client = Client()
    m.compute_path_client = client
    info = m.get_logger().info
    monkeypatch.setattr(m.get_logger(), 'info', lambda msg, *a, **k: (published['logs'].append(msg), info(msg)))
    return m, client, checked, published


def evaluate(m, client):
    m._next_path(now_ns=PLAN_NOW_NS)
    while m.state == MissionState.EVALUATING_PARKING_PATHS:
        if m._path_busy:
            finish(client)
        m._next_path(now_ns=PLAN_NOW_NS)


def search(m):
    return {e['class']: e for e in m._plan_summary()['route_search']}


def class_count(m, label):
    return sum(c.status in ('valid', 'selected') and preference(
        c.task_x, c.task_y, m.parking_plan.target, None)[1] == label for c in m.parking_plan.candidates)


@pytest.mark.parametrize('blocked,expected', [
    ((), 'g1_right'),                                         # both sides feasible: right
    (('g1_right',), 'g1_left'),                               # right blocked: left
    (('g1_right', 'g1_left'), 'g1_front'),                    # both sides blocked: front
    (('g1_right', 'g1_left', 'g1_front'), 'g1_rear'),         # then behind G1
    (('g1_right', 'g1_left', 'g1_front', 'g1_rear'), 'g1_other')])   # then a diagonal
def test_routes_are_checked_in_strict_g1_relative_order(manager_factory, monkeypatch, blocked, expected):
    m, client, checked, _ = facing_manager(manager_factory, monkeypatch, blocked)
    m.path_check_budget = 100          # the whole order fits: this test is about the order
    evaluate(m, client)
    assert m.state == MissionState.PARKING_PATH_FEASIBLE
    assert m.parking_plan.selected.preference_label == expected
    # Classes in order, never back; every blocked class checked in full before the next.
    assert checked == sorted(checked, key=ORDER.index)
    # (the selected route is checked once more when the plan is revalidated)
    for label in blocked:
        assert checked.count(label) == class_count(m, label) > 0
        assert search(m)[label]['outcome'] == 'none_feasible'
    assert search(m)[expected]['outcome'] == 'feasible'
    assert all(e['outcome'] == 'unchecked' for e in m._plan_summary()['route_search']
               if ORDER.index(e['class']) > ORDER.index(expected))


def test_a_lower_class_is_never_checked_while_a_right_route_exists(manager_factory, monkeypatch):
    # Rear routes would be shorter here or not: they are never compared with a right one.
    m, client, checked, published = facing_manager(manager_factory, monkeypatch)
    evaluate(m, client)
    assert set(checked) == {'g1_right'} and m.parking_plan.selected.preference_label == 'g1_right'
    assert any(log.startswith('Route search by class: g1_right feasible') for log in published['logs'])


def test_all_routes_blocked_is_refused_with_every_class_shown_checked(manager_factory, monkeypatch):
    m, client, checked, _ = facing_manager(manager_factory, monkeypatch, tuple(ORDER))
    m.path_check_budget = 100
    evaluate(m, client)
    assert m.state == MissionState.PARKING_PLANNING_FAILED
    assert m.last_issue.code == 'bounded_search_exhausted'
    assert m.last_issue.reason.startswith('no safe route to any valid pose')
    assert m.parking_plan.selected is None
    assert all(e['outcome'] == 'none_feasible' for e in m._plan_summary()['route_search'])


def test_a_spent_budget_never_claims_an_unchecked_class_blocked(manager_factory, monkeypatch):
    m, client, checked, _ = facing_manager(manager_factory, monkeypatch, tuple(ORDER))
    right = class_count(m, 'g1_right')
    assert right > m.path_candidates_per_class    # more right poses than one batch
    m.path_check_budget = right - 1               # the budget runs out inside the right class
    evaluate(m, client)
    assert m.state == MissionState.PARKING_PLANNING_FAILED
    assert m.last_issue.code == 'route_budget_exhausted'      # not 'no safe route'
    assert 'budget' in m.last_issue.reason and 'untested poses remain' in m.last_issue.reason
    assert 'g1_right incomplete' in m.last_issue.reason
    assert set(checked) == {'g1_right'} and len(checked) == right - 1
    s = search(m)
    assert s['g1_right']['outcome'] == 'incomplete'
    assert all(s[label]['outcome'] == 'unchecked' for label in ORDER[1:] if label in s)


def test_a_right_class_larger_than_one_batch_is_searched_before_the_left(manager_factory, monkeypatch):
    # The first six right poses are blocked: the remaining right poses come before any left.
    m, client, checked, _ = facing_manager(manager_factory, monkeypatch)
    calls = {'n': 0}

    def route(path, candidate, *a, **k):
        label = preference(candidate.task_x, candidate.task_y, m.parking_plan.target, None)[1]
        checked.append(label)
        calls['n'] += 1
        return 'path_footprint_occupied' if calls['n'] <= m.path_candidates_per_class else None
    monkeypatch.setattr('ridgeback_autonomy.mission.mission_manager_node.path_rejection', route)
    assert class_count(m, 'g1_right') > m.path_candidates_per_class
    evaluate(m, client)
    assert m.parking_plan.selected.preference_label == 'g1_right'
    assert set(checked) == {'g1_right'} and len(checked) > m.path_candidates_per_class


def test_a_spent_budget_with_a_route_found_selects_it(manager_factory, monkeypatch):
    m, client, checked, _ = facing_manager(manager_factory, monkeypatch)
    m.path_check_budget = 2
    evaluate(m, client)
    assert m.parking_plan.paths_checked == 2
    assert m.parking_plan.selected.preference_label == 'g1_right'


def test_an_unknown_heading_ranks_by_the_approach_and_says_so(manager_factory, monkeypatch):
    m, client, _ = running(manager_factory, monkeypatch)
    logs = []
    original = m.get_logger().info
    monkeypatch.setattr(m.get_logger(), 'info', lambda msg, *a, **k: (logs.append(msg), original(msg)))
    assert m.parking_plan.target.facing_yaw_rad is None
    assert m._plan_summary()['ranking'] == 'approach_relative'
    evaluate(m, client)
    assert m.parking_plan.selected.preference_label.startswith('approach_')
    assert any('G1-relative ranking unavailable' in log and "not labelled as G1's right or left" in log
               for log in logs)
    assert all(e['class'].startswith('approach_') for e in m._plan_summary()['route_search'])


def test_failed_direction_exclusions_still_apply_under_the_strict_order(manager_factory, monkeypatch):
    m, _, _, _ = facing_manager(manager_factory, monkeypatch)
    plan, approach = m.parking_plan, m._path_approach
    label = lambda c: preference(c.task_x, c.task_y, plan.target, None)[1]
    valid = lambda: [c for c in plan.candidates if c.status in ('valid', 'selected')]
    # A failed attempt rules out the directions near it, whatever their class.
    right = next(c for c in valid() if label(c) == 'g1_right')
    failed = math.atan2(right.task_y - plan.target.y, right.task_x - plan.target.x)
    m._failed_bearings = [failed]
    m._exclude_failed_directions(plan)
    near = [c for c in plan.candidates if c.reason == 'failed_attempt_direction']
    assert near and all(abs(math.remainder(math.atan2(c.task_y - plan.target.y, c.task_x - plan.target.x)
                                           - failed, math.tau)) <= m.parking_retry_exclusion_rad for c in near)
    # A right side shown blocked as a whole leaves G1's left first in the route checks.
    m._failed_sides = {'g1_right'}
    m._exclude_failed_directions(plan)
    assert not any(label(c) == 'g1_right' for c in valid())
    groups = candidate_groups(plan, approach, m.path_candidates_per_class)
    assert {label(c) for c in groups[0]} == {'g1_left'}


def test_a_safe_route_in_hand_is_selected_before_the_batch_deadline_can_discard_it(
        manager_factory, monkeypatch):
    m, client, checked, _ = facing_manager(manager_factory, monkeypatch)
    m._next_path(now_ns=PLAN_NOW_NS)
    finish(client)                                   # the first right route is safe
    assert m._path_valid and m._path_queue           # the rest of its batch is still queued
    # Too little time left for another request to finish: select what is in hand.
    m._monotonic.value = m._path_batch_deadline - m.parking_path_timeout_s + 0.1
    m._next_path(now_ns=PLAN_NOW_NS)
    assert m.state == MissionState.PARKING_PATH_FEASIBLE
    assert m.parking_plan.paths_checked == 1
    assert m.parking_plan.selected.preference_label == 'g1_right'


def test_without_a_safe_route_the_deadline_guard_starts_the_next_check(manager_factory, monkeypatch):
    m, client, checked, _ = facing_manager(manager_factory, monkeypatch, ('g1_right',))
    m._next_path(now_ns=PLAN_NOW_NS)
    finish(client)
    m._monotonic.value = m._path_batch_deadline - m.parking_path_timeout_s + 0.1
    m._next_path(now_ns=PLAN_NOW_NS)
    assert m.state == MissionState.EVALUATING_PARKING_PATHS and m.parking_plan.paths_checked == 2


def test_the_log_names_each_class_and_why_the_search_moved_on(manager_factory, monkeypatch):
    m, client, checked, published = facing_manager(manager_factory, monkeypatch, ('g1_right',))
    m.path_check_budget = 100
    evaluate(m, client)
    logs = published['logs']
    right = class_count(m, 'g1_right')
    assert any(log.startswith('Checking parking path 1 (g1_right)') for log in logs)
    assert sum(log.startswith('Parking path rejected (g1_right)') for log in logs) == right
    moved = [log for log in logs if log.startswith('No safe route in g1_right; checking g1_left next')]
    assert len(moved) == 1 and f'g1_right none_feasible ({right}/{right} checked, 0 feasible)' in moved[0]
    assert any(log.startswith('Route search by class: g1_right none_feasible') and 'g1_left feasible' in log
               for log in logs)
    assert m.parking_plan.selected.preference_label == 'g1_left'
