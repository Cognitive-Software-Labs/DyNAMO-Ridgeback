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
    assert passage is not None and passage.kind == 'blocked'
    assert 'within 0.05 m of an obstacle in the passage' in passage.problem
    assert passage.release is None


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


# 2026-11-21 RoboCup replay: 106 of 121 refusals had the robot already in the west corridor,
# aligned with it; unmapped cells and a chord reading 0.88-0.93 m for 1.00 m doorways did the rest.

def corridor(width=1.0, x0=1.0, x1=6.0, centre=5.0, size=10.0):
    """Open room with a corridor ``width`` wide (between lethal cell centres) along x."""
    n = int(round(size / RES))
    data = np.zeros((n, n), dtype=np.int16)
    rows = (np.arange(n) + 0.5) * RES
    cols = (np.arange(n) + 0.5) * RES
    along = (cols[None, :] > x0) & (cols[None, :] < x1)
    data[(np.abs(rows[:, None] - centre) >= width / 2 - 1e-6) & along] = 100
    return MapView(data, RES, 0.0, 0.0)


def test_a_robot_aligned_in_a_corridor_crosses_from_where_it_stands(footprint):
    grid = corridor(1.05)
    robot = (4.0, 5.0, math.radians(3))
    passage = find_passage(line((4.0, 5.0), (8.0, 5.0)), grid, footprint, robot=robot)
    assert passage.problem is None and passage.mode == 'in_place'
    assert passage.align == robot                                    # no alignment leg
    assert passage.release[2] == robot[2]                            # its own heading: no turn
    assert passage.release[0] > 6.0 + 0.48 and passage.clearance_m >= 0.05


def test_a_robot_facing_the_wrong_way_in_a_corridor_backs_straight_out_to_turn(footprint):
    grid = corridor(1.05, x0=4.0)
    robot = (5.0, 5.0, math.pi)                                       # facing back along it
    passage = find_passage(line((5.0, 5.0), (8.0, 5.0)), grid, footprint, robot=robot)
    assert passage.problem is None and passage.mode == 'retreat'
    x, y, yaw = passage.retreat
    assert x > 5.0 and y == pytest.approx(5.0) and yaw == math.pi    # straight back, no turn
    assert turn_clear(grid, blocked_cells(grid), footprint, x, y, 0.05)


def test_with_no_room_to_turn_or_clear_retreat_it_is_refused_and_stays(footprint):
    grid = corridor(1.05, x0=1.0, x1=9.5)                             # far too long to back out of
    passage = find_passage(line((5.0, 5.0), (9.8, 5.0)), grid, footprint, robot=(5.0, 5.0, math.pi))
    assert passage.kind == 'blocked' and 'no room to turn' in passage.problem
    assert passage.align is None and passage.release is None and passage.retreat is None


def test_a_robot_touching_a_wall_does_not_move(footprint):
    grid = corridor(1.05)
    passage = find_passage(line((4.0, 4.82), (8.0, 4.82)), grid, footprint, robot=(4.0, 4.82, 0.0))
    assert passage.mode != 'in_place' or passage.problem is not None


def unknown_beyond(grid, x):
    """Unmapped from ``x`` on, the wall itself still mapped."""
    cols = (np.arange(grid.shape[1]) + 0.5) * RES
    grid.data[:, cols > x] = np.where(grid.data[:, cols > x] >= 100, 100, -1)
    return grid


def test_unmapped_cells_beyond_a_doorway_end_the_crossing_where_the_map_does(footprint):
    grid = unknown_beyond(doorway(1.0), 5.9)
    passage = find_passage(line((2.5, 5.0), (7.5, 5.0)), grid, footprint, robot=(2.5, 5.0, 0.0))
    assert passage.problem is None and passage.partial
    release = passage.release
    unknown = grid.data < 0
    assert _footprint_clearance(grid, unknown, footprint, release) >= 0.05    # never into unknown
    assert release[0] > passage.align[0] + 0.3                                # real progress


def test_unmapped_cells_at_the_doorway_send_the_robot_to_look_from_outside(footprint):
    grid = unknown_beyond(doorway(1.0), 4.8)
    far = find_passage(line((2.0, 5.0), (7.5, 5.0)), grid, footprint, robot=(2.0, 5.0, 0.0))
    assert far.problem is None and far.mode == 'approach' and far.release is None
    there = find_passage(line(far.align[:2], (7.5, 5.0)), grid, footprint, robot=far.align)
    assert there.kind == 'unknown' and there.release is None       # nothing clear: refused for now


def test_a_doorway_whose_cells_read_narrow_is_judged_by_the_swept_footprint(footprint):
    # Jamb surfaces inside the cells next to an 18-cell gap: 0.90 m between cell edges (the
    # chord), 0.95 m between the lethal cells' centres, where the costmap places them.
    n = 200
    data = np.zeros((n, n), dtype=np.int16)
    data[:, 99:101] = 100
    data[91:109, 99:101] = 0
    grid = MapView(data, RES, 0.0, 0.0)
    passage = find_passage(line((2.5, 5.0), (7.5, 5.0)), grid, footprint)
    assert passage.width_m <= 0.90 and passage.problem is None
    assert 0.05 <= passage.clearance_m < 0.08
    data[91, 99:101] = data[108, 99:101] = 100                         # 0.80 m: does not fit
    assert find_passage(line((2.5, 5.0), (7.5, 5.0)), grid, footprint).kind == 'blocked'


def test_offset_jambs_are_crossed_at_the_heading_the_footprint_fits(footprint):
    # Arena lower-west opening: the jambs are offset along the path, so the shortest chord
    # between them leans; at its heading the footprint clips, square through it fits.
    n = 200
    data = np.zeros((n, n), dtype=np.int16)
    data[:80, 101:103] = 100            # lower wall, x 5.05-5.15, up to y 4.0
    data[100:, 98:100] = 100            # upper wall, x 4.90-5.00, from y 5.0
    grid = MapView(data, RES, 0.0, 0.0)
    passage = find_passage(line((2.5, 4.5), (7.5, 4.5)), grid, footprint)
    assert passage.problem is None and passage.clearance_m >= 0.05
