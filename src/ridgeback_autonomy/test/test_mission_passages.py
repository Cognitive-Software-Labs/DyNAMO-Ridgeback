"""The explorer's narrow-passage crossing, shared, on the mission's own goals (passage_host.py).

2026-11-21 RoboCup: every route between the start and G1 passes a 1.0 m opening; the mission's
own goals (the way home, the pre-parking pose, a closer view of G1) crossed such openings as
plain Nav2 goals, the diagonal entry that wedged the robot on a jamb. They now go through the
same protocol as the explorer's goals, every leg in the mission's single Nav2 goal slot."""
import math
from types import SimpleNamespace

import numpy as np
import pytest
from action_msgs.msg import GoalStatus
from rclpy.parameter import Parameter

from ridgeback_autonomy.frontier_explorer import passage_navigation as pn
from test_mission_manager import manager_factory, occupancy_map  # noqa: F401 (fixture)
from test_parking_feasibility import Client
from test_passage_navigation import Calls, Clock, corridor_data, doorway_msg, jambs, path_result, straight


@pytest.fixture
def protected(manager_factory, monkeypatch):
    clock = Clock()
    monkeypatch.setattr(pn.time, 'monotonic', clock)

    def create(map_msg=None):
        m = manager_factory(overrides=[Parameter('narrow_passage_enabled', value=True)])
        m.latest_map = map_msg or doorway_msg()
        m.passage_host.inline = True
        p = m.passages
        p.path_client, p.param_client, p.backup_client = Calls(), Calls(), Calls()
        p.follow_client = Client()
        m.navigation_client = Client()
        speeds = []
        p.speed_publisher = SimpleNamespace(publish=lambda msg: speeds.append(msg.speed_limit))
        state = {'pose': (2.5, 5.0, 0.0)}
        p.robot_pose = lambda **kw: state['pose']
        scans_now = {'points': jambs()}

        def base():
            x, y, yaw = state['pose']
            px, py = scans_now['points']
            c, s = math.cos(-yaw), math.sin(-yaw)
            return c * (px - x) - s * (py - y), s * (px - x) + c * (py - y), 0.0
        p.base_points = base
        p.live_points = lambda robot: scans_now['points']
        p.motion.ready = lambda *a: True
        finished = []
        m._navigation_finished = lambda ok, detail: finished.append((ok, detail))
        m.test = SimpleNamespace(state=state, finished=finished, clock=clock, speeds=speeds, scans=scans_now)
        return m
    return create


def result(client, status=GoalStatus.STATUS_SUCCEEDED):
    """Nav2's terminal result for the newest goal of ``client`` (any action)."""
    request, accepted, handle = client.calls[-1]
    if not accepted.done():
        accepted.set_result(handle)
    handle.future.set_result(SimpleNamespace(status=status, result=SimpleNamespace(error_code=0, error_msg='')))
    return request


def leg_pose(request):
    p = request.pose.pose
    return p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w)


def drive_home(m, goal=(7.5, 5.0, 0.0)):
    m._send_navigation_goal(goal, 120.0, protected=True)
    path_result(m.passages.path_client, straight(m.test.state['pose'][:2], goal[:2]))


def test_a_mission_goal_through_a_doorway_is_aligned_crossed_then_sent(protected):
    m = protected()
    drive_home(m)
    nav = m.navigation_client
    align = nav.calls[-1][0]
    assert align.behavior_tree == pn.NO_RECOVERY_BT                     # no spin or back-up inside
    assert leg_pose(align)[0] < 5.0 - 0.48 and m.test.finished == []
    m.test.state['pose'] = leg_pose(align)
    result(nav)                                                         # aligned
    cross = m.passages.follow_client.calls[-1][0]
    ys = [q.pose.position.y for q in cross.path.poses]
    assert cross.controller_id == 'FollowPath' and max(ys) - min(ys) < 0.011
    assert m._nav_goal_generation is not None and m._nav_passage_leg   # owned by the mission's slot
    release = cross.path.poses[-1].pose.position
    m.test.state['pose'] = (release.x, release.y, 0.0)
    result(m.passages.follow_client)
    path_result(m.passages.path_client, straight((release.x, release.y), (7.5, 5.0)))
    final = nav.calls[-1][0]
    assert leg_pose(final) == pytest.approx((7.5, 5.0, 0.0)) and final.behavior_tree == ''
    assert m.test.finished == []
    result(nav)
    (ok, _), = m.test.finished
    assert ok                                                           # the goal itself, reached


def test_an_open_route_goes_out_unchanged(protected):
    m = protected(doorway_msg(gap=4.0))
    drive_home(m, goal=(4.0, 5.0, 1.0))
    (request, _, _), = m.navigation_client.calls
    assert leg_pose(request) == pytest.approx((4.0, 5.0, 1.0)) and request.behavior_tree == ''
    assert m.passages.follow_client.calls == []


def test_too_little_room_fails_the_mission_goal_without_driving(protected):
    m = protected()
    m.test.scans['points'] = jambs(gap=0.88)                           # the real opening is narrower
    drive_home(m)
    m.test.state['pose'] = leg_pose(m.navigation_client.calls[-1][0])
    result(m.navigation_client)
    assert m.passages.follow_client.calls == []
    (ok, detail), = m.test.finished
    assert not ok and 'narrow passage' in detail and 'live LiDAR' in detail


def test_a_mission_cancel_drops_the_crossing_and_reports_nothing_for_it(protected):
    m = protected()
    drive_home(m)
    m.test.state['pose'] = leg_pose(m.navigation_client.calls[-1][0])
    result(m.navigation_client)
    assert m.passages.crossing['phase'] == 'cross'
    m._cancel_navigation_goal()                                         # e.g. the mission timed out
    assert not m.passages.active and m._protected_nav is None and m.test.speeds[-1] == 0.0
    _, accepted, handle = m.passages.follow_client.calls[-1]
    accepted.set_result(handle)
    handle.future.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED,
                                             result=SimpleNamespace(error_code=0, error_msg='')))
    assert m.test.finished == [] and m._nav_goal_generation is None


def test_drift_stops_the_mission_crossing_then_a_checked_retreat_and_one_retry(protected):
    m = protected()
    drive_home(m)
    align = leg_pose(m.navigation_client.calls[-1][0])
    m.test.state['pose'] = align
    result(m.navigation_client)
    _, accepted, handle = m.passages.follow_client.calls[-1]
    accepted.set_result(handle)
    m._nav_handle = handle
    m.test.state['pose'] = (4.9, 5.06, 0.0)                             # drifted toward a jamb
    m.passages.twist = (0.15, 0.0, 0.0, m.test.clock.t)
    m.test.clock.t += 0.2
    m.passages.watch()
    c = m.passages.crossing
    assert c['phase'] == 'stall_cancel' and handle.cancels == 1        # stopped through the slot
    handle.future.set_result(SimpleNamespace(status=GoalStatus.STATUS_CANCELED,
                                             result=SimpleNamespace(error_code=0, error_msg='')))
    assert c['phase'] == 'settle' and m.test.finished == []
    m.test.state['pose'] = (4.9, 5.0, 0.0)
    with m._lock:
        m.passages.poll()                                               # stopped, scans fresh
    backup = m.passages.backup_client.calls
    assert c['phase'] == 'retreat' and len(backup) == 1
    assert backup[0][0].speed == pytest.approx(0.05)


def test_the_way_home_pre_parking_and_views_of_g1_ask_for_protection_but_not_the_final_leg(protected):
    m = protected()
    asked = []
    m._send_navigation_goal = lambda pose, timeout, protected=False: asked.append(protected)
    m.start_pose = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0),
                                                        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
    m._send_return_goal(True)
    m._step_back_route = m._departure_route = None
    m._observation_goal = (1.0, 1.0, 0.0)
    m._send_observation_goal(True)
    m._step_back_route = [(0, 0, 0)]
    m._send_observation_goal(True)                                       # a straight, watched step
    sel = SimpleNamespace(base_x=1.0, base_y=1.0, yaw=0.0)
    m.parking_plan = SimpleNamespace(selected=sel)
    m._send_preparking_goal(True)
    m._send_final_goal(True)
    assert asked == [True, True, False, True, False]


def test_the_mission_checks_passages_off_its_executor_thread(protected):
    # The mission's executor is single-threaded; a 0.3 s passage check on it would hold back
    # odometry (2026-11-20: blocking route checks starved it). The check returns at once.
    import threading
    import time as wall
    m = protected()
    m.passage_host.inline = False
    done, seen = threading.Event(), {}

    def work():
        seen['thread'] = threading.current_thread().name
        wall.sleep(0.3)
        return 'checked'
    start = wall.perf_counter()
    m.passage_host.compute(work, lambda result: (seen.__setitem__('result', result), done.set()))
    assert wall.perf_counter() - start < 0.05                           # the executor is free again
    assert done.wait(2.0) and seen == {'thread': seen['thread'], 'result': 'checked'}
    assert seen['thread'].startswith('passage_check')
