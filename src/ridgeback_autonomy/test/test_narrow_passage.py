"""Narrow passages on a planned path: the narrowest chord finds a doorway whatever angle the
path crosses it at; the robot fits only aligned, with the margin each side; it aligns where it
can turn and is released beyond; a retreat keeps every margin, or moves away from what it
touches (2026-11-21 RoboCup arena: wedged diagonally on a 1.0 m doorway's jamb)."""
import math
import os

import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory

from ridgeback_autonomy.frontier_explorer.camera_coverage import MapView
from ridgeback_autonomy.frontier_explorer.narrow_passage import (
    _footprint_clearance, blocked_cells, find_passage, retreat_problem, turn_clear)
from ridgeback_autonomy.mission.parking_geometry import load_nav2_footprint, parking_footprint

RES = 0.05


@pytest.fixture(scope='module')
def footprint():
    return parking_footprint(load_nav2_footprint(os.path.join(
        get_package_share_directory('ridgeback_autonomy'), 'config', 'nav2_params.yaml')))


def doorway(gap=1.0, centre=5.0, wall_x=5.0, size=10.0):
    """A wall across the room at x = wall_x with a doorway ``gap`` wide centred at y = centre."""
    n = int(round(size / RES))
    data = np.zeros((n, n), dtype=np.int16)
    xs = (np.arange(n) + 0.5) * RES
    wall = np.abs(xs - wall_x) <= 0.05
    door = np.abs(xs - centre) < gap / 2
    data[np.ix_(~door, wall)] = 100
    return MapView(data, RES, 0.0, 0.0)


def line(a, b, n=80):
    return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


def test_a_doorway_crossed_diagonally_is_found_with_its_own_axis(footprint):
    grid = doorway(1.0)
    passage = find_passage(line((2.5, 3.0), (7.5, 7.0)), grid, footprint)   # about 39 deg
    assert passage is not None and passage.problem is None
    assert passage.width_m == pytest.approx(1.0, abs=0.06)
    assert abs(math.remainder(passage.heading, 2 * math.pi)) < math.radians(6)   # along +x
    assert passage.align[0] < 5.0 - 0.48 and passage.release[0] > 5.0 + 0.48    # footprint outside
    assert passage.align[2] == passage.heading == passage.release[2]


def test_a_doorway_too_narrow_for_the_aligned_footprint_is_refused(footprint):
    passage = find_passage(line((2.5, 5.0), (7.5, 5.0)), doorway(0.85), footprint)
    assert passage is not None and 'needs 0.90 m' in passage.problem
    assert passage.align is None


def test_diagonal_entry_is_unsafe_where_the_aligned_entry_is_clear(footprint):
    grid = doorway(1.0)
    blocked = blocked_cells(grid)
    assert _footprint_clearance(grid, blocked, footprint, (5.0, 5.0, 0.0)) >= 0.05     # aligned
    assert _footprint_clearance(grid, blocked, footprint, (5.0, 5.0, math.radians(50))) < 0.05


def test_an_off_centre_path_is_recentred_and_aligns_where_the_robot_can_turn(footprint):
    grid = doorway(1.0)
    passage = find_passage(line((2.5, 5.2), (7.5, 5.2)), grid, footprint)
    assert passage.problem is None
    for x, y in passage.centreline:
        assert y == pytest.approx(5.0, abs=0.05)                  # the gap's centre, not the path's
    assert passage.align[1] == pytest.approx(5.0, abs=0.06)       # a lateral correction outside
    assert turn_clear(grid, blocked_cells(grid), footprint, passage.align[0], passage.align[1], 0.05)


def test_no_room_to_turn_before_the_passage_refuses_it(footprint):
    grid = doorway(1.0)
    rows = (np.arange(grid.shape[0]) + 0.5) * RES
    cols = (np.arange(grid.shape[1]) + 0.5) * RES
    # A 1.0 m corridor leading to the doorway: nowhere before it to turn.
    corridor = (np.abs(rows[:, None] - 5.0) > 0.5) & (cols[None, :] < 5.0) & (cols[None, :] > 1.0)
    grid.data[corridor] = 100
    passage = find_passage(line((1.2, 5.0), (7.5, 5.0)), grid, footprint)
    assert passage is not None and passage.problem == ('no pose before the passage where the robot '
                                                        'can turn to align')


def test_an_obstacle_in_the_doorway_refuses_the_crossing(footprint):
    grid = doorway(1.0)
    r, c = grid.cell_of(5.0, 5.3)
    grid.data[r - 1:r + 2, c - 1:c + 2] = 100                     # appeared in the passage
    passage = find_passage(line((2.5, 5.0), (7.5, 5.0)), grid, footprint)
    assert passage is not None and passage.problem is not None


def test_open_floor_has_no_passage(footprint):
    grid = MapView(np.zeros((200, 200), dtype=np.int16), RES, 0.0, 0.0)
    assert find_passage(line((2.0, 2.0), (8.0, 7.0)), grid, footprint) is None


def test_a_clear_straight_retreat_is_allowed(footprint):
    grid = doorway(1.0)
    none = (np.zeros(0), np.zeros(0))
    assert retreat_problem(none, grid, footprint, (5.0, 5.0, 0.0), (3.8, 5.0, 0.0)) is None


def test_a_return_behind_the_robot_blocks_the_retreat(footprint):
    grid = doorway(1.0)
    behind = (np.array([4.0]), np.array([5.0]))                   # a person behind the robot
    assert 'live LiDAR' in retreat_problem(behind, grid, footprint, (5.0, 5.0, 0.0), (3.8, 5.0, 0.0))


def test_a_touching_return_only_allows_moving_away(footprint):
    grid = MapView(np.zeros((200, 200), dtype=np.int16), RES, 0.0, 0.0)
    ahead = (np.array([5.45]), np.array([5.0]))                   # inside the front edge
    assert retreat_problem(ahead, grid, footprint, (5.0, 5.0, 0.0), (4.0, 5.0, 0.0)) is None
    assert 'touching' in retreat_problem(ahead, grid, footprint, (5.0, 5.0, 0.0), (5.3, 5.0, 0.0))


def test_a_mapped_wall_in_the_retreat_blocks_it(footprint):
    grid = doorway(1.0)
    # Straight back through the wall itself, away from the doorway:
    assert 'mapped obstacle' in retreat_problem((np.zeros(0), np.zeros(0)), grid, footprint,
                                                (6.0, 3.0, 0.0), (4.0, 3.0, 0.0))
