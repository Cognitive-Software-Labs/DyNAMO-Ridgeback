import math

import pytest

from ridgeback_leader_follow.leader_marker import (
    COLOURS, LOCKED, LOST, SEARCHING, STALE_S, UNCERTAIN, LeaderView, marker_lines)


def test_the_marker_follows_the_robots_belief_and_its_state_colour():
    view = LeaderView()
    assert view.marker(0., (0., 0., 0.), (0., 0., 0.)) is None          # nothing received yet
    view.receive(LOCKED, True, (3., 1.), now=10.)
    assert view.marker(10.2, (0., 0., 0.), (0., 0., 0.)) == (3., 1., COLOURS[LOCKED])
    view.receive(UNCERTAIN, True, (3.5, 1.), now=10.5)
    assert view.marker(10.6, (0., 0., 0.), (0., 0., 0.))[2] == COLOURS[UNCERTAIN]
    view.receive(LOST, True, (3.5, 1.), now=11.)
    assert view.marker(11.1, (0., 0., 0.), (0., 0., 0.))[2] == COLOURS[LOST]


@pytest.mark.parametrize('state, has_leader', [(SEARCHING, True), (LOCKED, False)])
def test_no_marker_without_a_leader(state, has_leader):
    view = LeaderView()
    view.receive(state, has_leader, (3., 1.), now=0.)
    assert view.marker(.1, (0., 0., 0.), (0., 0., 0.)) is None


def test_the_marker_disappears_when_the_follow_stack_goes_quiet():
    view = LeaderView()
    view.receive(LOCKED, True, (3., 1.), now=0.)
    assert view.marker(STALE_S - .01, (0., 0., 0.), (0., 0., 0.)) is not None
    assert view.marker(STALE_S + .01, (0., 0., 0.), (0., 0., 0.)) is None


def test_an_odometry_point_is_carried_into_the_world():
    # Robot at odom (1, 0, 0) is at world (5, 2) facing +y: a point 2 m ahead of
    # it in odom lies 2 m along +y in the world.
    view = LeaderView()
    view.receive(LOCKED, True, (3., 0.), now=0.)
    x, y, _ = view.marker(0., (1., 0., 0.), (5., 2., math.pi / 2))
    assert (x, y) == pytest.approx((5., 4.))


def test_the_lines_ring_the_feet_and_point_down_at_the_head():
    starts, ends, colours, widths = marker_lines(2., -1., COLOURS[LOCKED], segments=16)
    assert len(starts) == len(ends) == len(colours) == len(widths) == 16 + 4
    for x, y, z in starts[:16] + ends[:16]:
        assert math.hypot(x - 2., y + 1.) == pytest.approx(.45) and z == pytest.approx(.03)
    assert all(end == (2., -1., 2.0) for end in ends[16:])
    assert all(start[2] == 2.3 for start in starts[16:])
