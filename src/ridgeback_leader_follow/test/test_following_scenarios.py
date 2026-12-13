import math

import numpy as np
import pytest

from ridgeback_leader_follow.crowd_scenarios import SCENARIOS
from ridgeback_leader_follow.following_scenarios import (
    CROSS_BEHIND, clearances, leader_pose, load_following_scenario)

CASES = [(name, 4) for name in SCENARIOS if name != 'crowd'] + [('crowd', n) for n in (2, 4, 8)]


@pytest.mark.parametrize('name, size', CASES)
def test_the_leader_walks_far_and_everyone_keeps_clear(name, size):
    scenario = load_following_scenario(name, size)
    leader = scenario.people[0]
    assert leader.role == 'leader'
    # The F1 routes walked 4-9 m; a following robot now drives the hall.
    assert leader.distance(scenario.duration) > (14. if name == 'leader_stop' else 30.)
    pairs, follower = clearances(scenario)
    assert min(pairs.values(), default=9.) >= .8, {k: round(v, 2) for k, v in pairs.items() if v < .8}
    assert follower >= .9          # the leader never walks back into the robot following them
    if name == 'crowd':
        assert len(scenario.people) == size + 1


@pytest.mark.parametrize('name, size', CASES)
def test_the_leader_is_the_person_the_start_up_lock_picks(name, size):
    # recognition.json: nearest person within 8 m and 30 degrees of the robot's heading.
    from ridgeback_leader_follow.acquisition import nearest_in_front

    class Track:
        def __init__(self, track_id):
            self.track_id = track_id

    scenario = load_following_scenario(name, size)
    starts = [(Track(i), *p.sample(0.)[:2]) for i, p in enumerate(scenario.people)]
    chosen, _ = nearest_in_front(starts, 8., math.radians(30.))
    assert chosen is not None and chosen.track_id == 0
    x, y = starts[0][1:]
    assert abs(math.degrees(math.atan2(y, x))) < 25.     # with margin for tracking error


def test_the_people_keep_clear_of_furniture():
    from ridgeback_leader_follow.wander_scenario import FURNITURE_CLEARANCE, furniture_distance, static_obstacles
    pytest.importorskip('ament_index_python')
    try:
        obstacles = static_obstacles()
    except Exception as error:           # the office assets are installed with the package
        pytest.skip(f'office layout unavailable: {error}')
    for name, size in CASES:
        scenario = load_following_scenario(name, size)
        for person in scenario.people:
            closest = min(furniture_distance(np.array(person.sample(t)[:2]), obstacles)
                          for t in np.arange(0., scenario.duration, .25))
            assert closest >= FURNITURE_CLEARANCE, (name, person.name, closest)


@pytest.mark.parametrize('name, crosser, time', [
    ('crossing', 'lf_passer', 5.), ('crossing', 'lf_passer_2', 27.), ('crowd', 'lf_crowd_0', 5.), ('crowd', 'lf_crowd_5', 27.)])
def test_crossers_cross_between_the_robot_and_the_leader(name, crosser, time):
    scenario = load_following_scenario(name, 8)
    person = next(p for p in scenario.people if p.name == crosser)
    position, direction = leader_pose(scenario.people[0], time)
    assert np.allclose(person.sample(time)[:2], position - CROSS_BEHIND * direction, atol=1e-6)
    assert person.moving(time)
    # They walk across the leader's path, not along it.
    heading = person.sample(time)[2]
    assert abs(math.cos(heading) * direction[0] + math.sin(heading) * direction[1]) < .05


def test_the_double_walks_beside_the_leader_then_splits_off():
    scenario = load_following_scenario('lookalike_parallel')
    leader, double = scenario.people
    beside = [np.hypot(*(np.array(leader.sample(t)[:2]) - double.sample(t)[:2])) for t in np.arange(0., 7.5, .5)]
    assert max(beside) < 1.15
    assert np.hypot(*(np.array(leader.sample(15.)[:2]) - double.sample(15.)[:2])) > 3.


def test_the_double_and_the_leader_cross_paths():
    scenario = load_following_scenario('lookalike_crossing')
    leader, double = scenario.people
    sides = [np.sign(leader.sample(t)[1] - double.sample(t)[1]) for t in (1., 12.)]
    assert sides == [-1., 1.]                  # leader right of the double, then left of them


def test_the_double_wears_the_leaders_clothes():
    pytest.importorskip('ament_index_python')
    from ridgeback_leader_follow.realistic_scene import assign_people, load_scenario
    for name in ('lookalike_parallel', 'lookalike_crossing'):
        cast = assign_people(load_scenario(name, 4, 'modern_office', following=True))
        assert cast['lf_lookalike'] == cast['lf_leader']


def test_following_routes_only_when_driving():
    pytest.importorskip('ament_index_python')
    from ridgeback_leader_follow.realistic_scene import load_scenario
    observed = load_scenario('crossing', 4, 'modern_office')
    followed = load_scenario('crossing', 4, 'modern_office', following=True)
    assert observed.duration == 20. and followed.duration == 40.
    with pytest.raises(ValueError):
        load_scenario('crossing', 4, 'office', following=True)


def test_run_assets_are_linked_not_copied(tmp_path):
    from ridgeback_leader_follow.crowd_runner import link_or_copy
    source = tmp_path / 'asset.bin'
    source.write_bytes(b'x' * 100)
    link_or_copy(source, tmp_path / 'linked.bin')
    assert (tmp_path / 'linked.bin').stat().st_ino == source.stat().st_ino


@pytest.mark.parametrize('name', ['leader_alone', 'leader_stop'])
def test_the_chase_camera_stays_under_the_ceiling_and_inside_the_walls(name):
    # The office slab starts at 3.0 m; a 3.2 m eye showed only its white top, and
    # 4.5 m behind a robot at the start or the east end lies outside a wall.
    from ridgeback_leader_follow.crowd_isaac import ChaseCamera, chase_room
    from ridgeback_leader_follow.realistic_layout import CEILING, X0, X1, Y0, Y1
    assert chase_room('realistic', None) == (X0, X1, Y0, Y1, CEILING)
    assert chase_room('lab', None) is None
    views = []
    camera = ChaseCamera(room=chase_room('realistic', 'modern_office'),
                         set_view=lambda eye, target: views.append(eye))
    leader = load_following_scenario(name).people[0]
    camera.update(0., 0., 0.)                       # the robot's start pose
    for t in np.arange(2., 40., .1):                # then about 2 m behind the leader
        (x, y), direction = leader_pose(leader, t - 2.)
        camera.update(x, y, math.atan2(direction[1], direction[0]))
    eyes = np.array(views)
    assert eyes[:, 2].max() < CEILING - .4
    assert X0 < eyes[:, 0].min() and eyes[:, 0].max() < X1
    assert Y0 < eyes[:, 1].min() and eyes[:, 1].max() < Y1
