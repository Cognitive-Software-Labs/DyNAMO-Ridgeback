"""P7: LiDAR freshness after the node's own blocking closer-view search (Phase 2).

P1_B_s00_smear0.03_r2 (2026-12-08): the synchronous viewpoint search held the single-threaded
executor for about 1 s; the last scan received before it was then older than 2 x
scan_max_age_s by receipt, the live check said lidar_stale, and the relocalization failed
terminally although both LiDARs streamed throughout. Here the search advances the node's
host clock by BLOCK_S, as the executor blockage did.
"""
import math

import pytest

import ridgeback_autonomy.mission.mission_manager_node as mmn
from ridgeback_autonomy.mission.mission_manager_node import MissionState
from test_g1_exploration import exploring_manager, occupancy_map, stand, stop_before_the_view
from test_mission_manager import manager_factory  # noqa: F401 (fixture)
from test_parking_clearance import feed
from test_parking_mission_navigation import answer
from test_relocalization import unreliable_first_view

BLOCK_S = 1.2     # > 2 x scan_max_age_s (0.5 s): the scans received before it are stale


def blocking_search(manager_factory, monkeypatch, *, block_s=BLOCK_S, scans=True):
    m = exploring_manager(manager_factory)
    t = m.target_position
    unreliable_first_view(m)
    stand(m, t.map_x_m + 3.9, t.map_y_m, math.pi)                 # camera 3.9 m away, facing G1
    m._on_map(occupancy_map(size=200))
    if scans:
        feed(m)                                                   # both LiDARs clear and fresh
    real = mmn.closer_viewpoints
    m.searches = 0

    def slow(*args, **kwargs):
        m.searches += 1
        m._monotonic.value += block_s                             # the executor is held
        return real(*args, **kwargs)

    monkeypatch.setattr(mmn, 'closer_viewpoints', slow)
    m.tick()
    stop_before_the_view(m)
    return m


def tick(m, dt=0.2, *, fresh=False, points=()):
    m._monotonic.value += dt
    m.test_ros_ns += int(dt * 1e9)
    if fresh:
        feed(m, points)                                           # delivered after the search
    m.tick()


def test_a_search_that_outlasts_the_scan_age_is_not_a_terminal_failure(manager_factory, monkeypatch):
    m = blocking_search(manager_factory, monkeypatch)
    assert m.state == MissionState.RETURNING_TO_OBSERVATION       # before P7: MISSION_FAILED
    assert m._closer_view_pending is not None and m.navigation_client.calls == []
    assert m._closer_view_pending['context']['problem'].startswith('lidar_stale')
    tick(m, fresh=True)                                           # queued scans now delivered
    assert m._closer_view_pending is None
    assert 'closer view of G1 1.40 m away (straight' in m._view_choice
    assert m._step_back_route is not None and m.searches == 1     # same candidates, one search
    answer(m._goal_checker_set_client)
    assert len(m.navigation_client.calls) == 1


def test_without_the_wait_the_same_search_would_have_failed(manager_factory, monkeypatch):
    """The race itself: right after the search, the live check refuses the scans."""
    m = blocking_search(manager_factory, monkeypatch)
    context = m._closer_view_pending['context']
    assert m._closer_view_select(context, 'probe', may_defer=False).startswith(
        'lidar_clearance: lidar_stale')


def test_genuinely_stale_scans_still_prevent_motion(manager_factory, monkeypatch):
    m = blocking_search(manager_factory, monkeypatch)
    polls = 0
    while m.state == MissionState.RETURNING_TO_OBSERVATION and polls < 20:
        tick(m)                                                   # no scan ever arrives
        polls += 1
    assert m.state == MissionState.MISSION_FAILED and m.last_issue.code == 'g1_relocalization_failed'
    assert 'lidar_stale' in m.last_issue.reason and 'checks over' in m.last_issue.reason
    assert polls <= mmn._CLOSER_VIEW_FRESH_MAX_POLLS
    assert m.navigation_client.calls == []


def test_the_wait_is_bounded_even_when_ticks_come_late(manager_factory, monkeypatch):
    m = blocking_search(manager_factory, monkeypatch)
    tick(m, dt=3.0)                                               # one late tick: 1 poll only
    assert m.state == MissionState.RETURNING_TO_OBSERVATION
    tick(m, dt=3.0)
    assert m.state == MissionState.MISSION_FAILED


def test_missing_scans_are_refused_at_once_as_before(manager_factory, monkeypatch):
    m = blocking_search(manager_factory, monkeypatch, scans=False)
    assert m.state == MissionState.MISSION_FAILED and m.last_issue.code == 'g1_relocalization_failed'
    assert 'lidar_unavailable' in m.last_issue.reason
    assert m._closer_view_pending is None and m.navigation_client.calls == []


def test_an_obstacle_in_the_fresh_scans_refuses_the_candidate_it_blocks(manager_factory, monkeypatch):
    m = blocking_search(manager_factory, monkeypatch)
    tick(m, fresh=True, points=[(0.9, 0.0)])                      # base frame: on the 1.40 m route
    assert m._closer_view_pending is None
    assert '1.40 m away' not in m._view_choice                    # first candidate refused
    assert 'closer view of G1 2.14 m away (straight' in m._view_choice   # a clear one instead


def test_obstacles_on_every_route_in_the_fresh_scans_stop_the_closer_view(manager_factory, monkeypatch):
    m = blocking_search(manager_factory, monkeypatch)
    arc = [(0.9 * math.cos(math.radians(a)), 0.9 * math.sin(math.radians(a)))
           for a in range(-90, 91, 2)]
    tick(m, fresh=True, points=arc)
    assert m._closer_view_pending is None and m.navigation_client.calls == []
    assert m.state == MissionState.MISSION_FAILED and m.last_issue.code == 'g1_relocalization_failed'
    assert 'lidar_clearance' in m.last_issue.reason and 'lidar_stale' not in m.last_issue.reason


def test_a_robot_that_moved_meanwhile_gets_a_new_search_once(manager_factory, monkeypatch):
    m = blocking_search(manager_factory, monkeypatch)
    m.tf_buffer.x += 0.10                                         # inputs no longer match
    tick(m)
    assert m.searches == 2 and m._closer_view_pending is not None
    assert m._closer_view_pending['context']['robot'][0] == pytest.approx(m.tf_buffer.x)
    tick(m, fresh=True)
    assert m._closer_view_pending is None
    assert m._step_back_route[0][0] == pytest.approx(m.tf_buffer.x)   # from where it stands now


def test_inputs_that_keep_changing_end_the_wait(manager_factory, monkeypatch):
    m = blocking_search(manager_factory, monkeypatch)
    m.tf_buffer.x += 0.10
    tick(m)
    m.tf_buffer.x += 0.10
    tick(m)
    assert m.state == MissionState.MISSION_FAILED and 'robot moved' in m.last_issue.reason
    assert m.navigation_client.calls == []


def test_a_cancel_while_waiting_drops_the_closer_view(manager_factory, monkeypatch):
    m = blocking_search(manager_factory, monkeypatch)
    m.cancel_mission('operator stop')
    assert m.state == MissionState.MISSION_CANCELED and m._closer_view_pending is None
    tick(m, fresh=True)
    assert m.navigation_client.calls == []
