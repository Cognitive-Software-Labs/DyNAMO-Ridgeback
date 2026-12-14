import math

import pytest

from ridgeback_leader_follow.people_predictor import (
    PredictionSettings, avoid_people, braking_travel, bystanders, clearing_ring, distance_to_path, escape_velocity,
    limiting_people, obstacle_points, path_ahead, speed_decision, speed_limit, velocity_change)

S = PredictionSettings()


def closed_loop_clearance(person, robot_speed, settings=S, step=.05, duration=5.):
    """Robot driving along +x at up to max_speed, capped by speed_limit every step."""
    x, v, nearest = 0., robot_speed, math.inf
    for k in range(int(duration / step)):
        t = k * step
        px, py = person[0] + person[2] * t, person[1] + person[3] * t
        cap = speed_limit((x, 0.), (v, 0.), [(px, py, person[2], person[3])], settings)
        target = min(settings.max_speed, cap)
        v = min(v + settings.acceleration * step, target) if target > v else max(target, v - settings.acceleration * step)
        x += v * step
        nearest = min(nearest, math.hypot(px + person[2] * step - x, py + person[3] * step))
    return nearest


def test_braking_travel_respects_the_acceleration_limit():
    travel, speeds = braking_travel(1., 0., [0., .5, 1., 2.], 1.)
    assert list(travel) == pytest.approx([0., .375, .5, .5])
    assert list(speeds) == pytest.approx([1., .5, 0., 0.])
    assert list(braking_travel(0., 1., [2.], 1.)[0]) == pytest.approx([1.5])


def test_speed_limit_brakes_only_when_braking_widens_the_gap():
    assert speed_limit((0., 0.), (.9, 0.), [], S) == S.max_speed
    # Passing wide (1.5 m): no slowing.
    assert speed_limit((0., 0.), (.9, 0.), [(4., 1.5, -1., 0.)], S) == S.max_speed
    # Head-on and unavoidable: brake as hard as the platform can (0.2 m/s in this step).
    assert speed_limit((0., 0.), (.9, 0.), [(1., .1, -1., 0.)], S) <= .7
    # Crossing just ahead of the robot: brake.
    assert speed_limit((0., 0.), (1.1, 0.), [(2.2, 2.7, 0., -1.35)], S) < .8
    # Crossing just behind where the robot will be: braking would meet them, so no cap.
    assert speed_limit((0., 0.), (1.1, 0.), [(1.2, 2.7, 0., -1.35)], S) >= 1.1
    # Nearly still: the heading gives the direction of travel.
    assert speed_limit((0., 0.), (0., 0.), [(1.2, 1.35, 0., -1.35)], S, heading=0.) < .5
    assert speed_limit((0., 0.), (0., 0.), [(1.2, 1.35, 0., -1.35)], S, heading=math.pi) == S.max_speed


@pytest.mark.parametrize('crossing_x', [1.2, 1.95, 2.2, 3.2])
def test_fast_side_crosser_is_not_touched_in_closed_loop(crossing_x):
    # The v7 Gazebo crowd near miss: robot at 1.1 m/s, a walker at 1.35 m/s from the
    # side reaching the robot's line 2 s later. Without a cap the robot passes 0.28 m
    # from them at crossing_x 2.2.
    assert closed_loop_clearance((crossing_x, 2.7, 0., -1.35), 1.1) >= S.contact


def test_grazing_ahead_beats_stopping_in_a_walkers_path():
    # Isaac crowd-2: the robot, curving slightly towards a crosser, would pass
    # them at 0.67 m at full speed or stop 0.1 m from their path. When every
    # contact counted the same, the stop won (0.15 m/s), and the walker then
    # caught the slowed robot's corner at 0.43 m.
    robot, heading = (3.17, -.38), (.96 * .96, -.29 * .96)
    walker = (3.6, -2.09, -.09, 1.33)
    assert speed_limit(robot, heading, [walker], S) >= 1.1


def test_obstacles_follow_prediction_and_exclude_the_leader():
    people = bystanders([(3, 2., 0., 1., 0.), (7, 5., 5., 0., 0.)], leader_id=7)
    assert people == [(2., 0., 1., 0.)]
    xs = [x for x, _ in obstacle_points(people, S)]
    assert min(xs) == pytest.approx(2. - S.body_radius) and max(xs) == pytest.approx(2. + S.body_radius)
    xs = [x for x, _ in obstacle_points(people, PredictionSettings(mark_horizon=1.))]
    assert min(xs) == pytest.approx(2. - S.body_radius) and max(xs) == pytest.approx(3. + S.body_radius)
    ring = clearing_ring(S)
    assert len(ring) == S.clear_points and all(math.hypot(*p) == pytest.approx(S.clear_radius) for p in ring)


def test_settings_validate():
    with pytest.raises(ValueError):
        PredictionSettings(contact=1.5, comfort=1.2)


def test_away_from_drops_only_people_near_the_centre():
    from ridgeback_leader_follow.people_predictor import away_from
    people=[(0.,0.,1.,0.),(.5,.5,0.,0.),(3.,0.,0.,0.)]
    assert away_from(people,(0.,0.),1.) == [(3.,0.,0.,0.)]
    assert away_from(people,None,1.) == people


def test_unavoidable_contact_is_met_slowly():
    # A walker heading straight for the robot: braking cannot avoid them, only soften it.
    capped = closed_loop_clearance((3., 0., -1.3, 0.), 1.1)
    assert capped < S.contact
    x, v, step = 0., 1.1, .05
    for k in range(200):
        t = k * step
        cap = speed_limit((x, 0.), (v, 0.), [(3. - 1.3 * t, 0., -1.3, 0.)], S)
        v = max(min(S.max_speed, cap), v - S.acceleration * step) if cap < v else min(v + S.acceleration * step, cap)
        x += v * step
        if abs(3. - 1.3 * (t + step) - x) < S.contact:
            break
    assert v < .5


def test_duplicate_tracks_of_the_leader_are_not_bystanders():
    people = [(1, 1.5, 0., 0., 0.), (8, 1.6, -.25, 0., 0.), (9, 1.5, -.9, 0., 0.)]
    assert bystanders(people, 1) == [(1.6, -.25, 0., 0.), (1.5, -.9, 0., 0.)]
    assert bystanders(people, 1, (1.5, 0.), .45) == [(1.5, -.9, 0., 0.)]
    assert bystanders(people, 1, None, .45) == [(1.6, -.25, 0., 0.), (1.5, -.9, 0., 0.)]


def test_late_walkers_are_moved_on_to_the_people_stamp():
    from ridgeback_leader_follow.people_predictor import advanced
    assert advanced([(1.,2.,1.5,-1.)],.3) == pytest.approx([(1.45,1.7,1.5,-1.)])
    assert advanced([(1.,2.,1.5,-1.)],-.2) == pytest.approx([(.7,2.2,1.5,-1.)])


def head_on_clearance(escaping, offset=.2, step=.05, duration=6.):
    """Robot heading +x from rest, a walker coming straight at it; escapes optional."""
    robot, velocity, nearest, escaped, last = [0., 0.], [0., 0.], math.inf, -1., None
    for k in range(int(duration / step)):
        walker = (5. - 1.35 * k * step, offset, -1.35, 0.)
        cap, away = avoid_people(tuple(robot), tuple(velocity), [walker], S, 0., k * step - escaped <= .5, last)
        away = last = away if escaping else None
        escaped = k * step if away is not None else escaped
        # Nav2 heads back along +x at the cap, wherever an escape left the robot going.
        target = away if away is not None else (min(cap, S.max_speed), 0.)
        change = (target[0] - velocity[0], target[1] - velocity[1])
        scale = min(1., S.acceleration * step / max(math.hypot(*change), 1e-9))
        velocity = [velocity[0] + change[0] * scale, velocity[1] + change[1] * scale]
        robot = [robot[0] + velocity[0] * step, robot[1] + velocity[1] * step]
        nearest = min(nearest, math.hypot(walker[0] - 1.35 * step - robot[0], walker[1] - robot[1]))
    return nearest


def test_velocity_change_respects_the_acceleration_limit():
    xs, ys, speeds = velocity_change((1., 0.), (0., 1.), [0., .5, 2.], 1.)
    change = math.sqrt(2.)                       # seconds to swing the velocity round
    assert speeds[0] == pytest.approx(1.) and speeds[1] < 1. and speeds[2] == pytest.approx(1.)
    assert xs[2] == pytest.approx(.5 * change) and ys[2] == pytest.approx(.5 * change + (2. - change))


def test_a_walker_coming_straight_at_the_robot_is_escaped_sideways():
    # Every forward speed meets them, so the cap alone freezes the robot in their path.
    assert head_on_clearance(escaping=False) < .4
    assert head_on_clearance(escaping=True) > S.contact
    cap, score = speed_decision((0., 0.), (0., 0.), [(2., .2, -1.35, 0.)], S)
    away = escape_velocity((0., 0.), (0., 0.), [(2., .2, -1.35, 0.)], S, 0., score)
    assert away is not None and away[1] < -.2                    # away from the walker's side
    assert abs(away[1]) <= S.escape_lateral + 1e-9


def test_a_crossing_misjudged_too_late_is_escaped():
    # Isaac crowd-8: 0.5 m short of a walker's line at 0.59 m/s, the cap
    # brakes, but stopping there still grazes them; stepping aside does not.
    robot, velocity, walker = (3.17, -.24), (.59, 0.), (3.7, -1.7, .2, .9)
    cap, away = avoid_people(robot, velocity, [walker], S, 0.)
    assert cap == pytest.approx(S.min_speed) and away is not None


def crossing_clearance(hold, seed=0, step=1 / 30, duration=5.):
    """Robot at full speed along +x; a walker crosses 1.6 m ahead with noisy estimates, as messages arrive.

    Nav2 drives +x at the cap; an escape replaces it. ``hold`` passes each
    message's escape on to the next, as people_predictor does.
    """
    import random
    rng = random.Random(seed)
    robot, velocity, nearest, escaped, last = [0., 0.], [S.max_speed, 0.], math.inf, -1., None
    for k in range(int(duration / step)):
        t = k * step
        walker = (1.6, -2.6 + 1.35 * t)
        estimate = (walker[0] + rng.gauss(0, .05), walker[1] + rng.gauss(0, .05), rng.gauss(0, .1), 1.35 + rng.gauss(0, .1))
        cap, away = avoid_people(tuple(robot), tuple(velocity), [estimate], S, 0., t - escaped <= .5,
                                 last if hold else None)
        last, escaped = away, t if away is not None else escaped
        target = away if away is not None else (min(cap, S.max_speed), 0.)
        change = (target[0] - velocity[0], target[1] - velocity[1])
        scale = min(1., S.acceleration * step / max(math.hypot(*change), 1e-9))
        velocity = [velocity[0] + change[0] * scale, velocity[1] + change[1] * scale]
        robot = [robot[0] + velocity[0] * step, robot[1] + velocity[1] * step]
        nearest = min(nearest, math.hypot(walker[0] - robot[0], walker[1] + 1.35 * step - robot[1]))
    return nearest


def test_an_escape_under_way_is_held_so_the_robot_does_not_drift_into_a_crossing():
    # Gazebo crowd-4: decided afresh on every message, a marginal escape
    # lapsed every few messages and Nav2's forward command in between carried
    # the robot into the crosser's lane. In this noisy pass the lapses end
    # 0.14 m from the walker; holding the escape keeps three times that.
    assert crossing_clearance(hold=False) < .2
    assert crossing_clearance(hold=True) > .4


def test_a_held_escape_goes_on_without_the_starting_margin():
    # Gazebo crowd-4 r01 at 6.07 s (odometry frame): backing off left scores
    # about the same as resuming, too close to start an escape, enough to keep one.
    robot, velocity, walker = (2.46, -.47), (1.3, 0.), (4.04, -3.36, -.04, 1.47)
    cap, score = speed_decision(robot, velocity, [walker], S, 0., along_heading=True)
    assert escape_velocity(robot, velocity, [walker], S, 0., score) is None
    assert escape_velocity(robot, velocity, [walker], S, 0., score, (-.25, .433)) == (-.25, .433)
    # Its direction is kept against a slightly better candidate, not against a much better one.
    assert escape_velocity(robot, velocity, [walker], S, 0., score, (-.433, .25)) == (-.433, .25)
    switch = PredictionSettings(escape_switch=0.)
    assert escape_velocity(robot, velocity, [walker], switch, 0., score, (-.433, .25)) != (-.433, .25)
    assert escape_velocity(robot, velocity, [walker], S, 0., score, (.5, 0.)) != (.5, 0.)


def test_a_held_escape_ends_once_going_on_is_safe():
    assert escape_velocity((0., 0.), (1., 0.), [(5., 5., 0., 0.)], S, 0., S.escape_release - .01, (-.25, .433)) is None


def test_escape_hysteresis_settings_are_validated():
    with pytest.raises(ValueError):
        PredictionSettings(escape_release=S.escape_threshold + .1)
    with pytest.raises(ValueError):
        PredictionSettings(escape_switch=-.1)


@pytest.mark.parametrize('robot_velocity, walker', [
    ((1.1, 0.), (1.2, 2.7, 0., -1.35)),     # passing ahead of them works
    ((.9, 0.), (4., 1.5, -1., 0.)),         # they pass well to the side
    ((1.1, 0.), (2.2, 2.7, 0., -1.35)),     # braking lets them cross
])
def test_no_escape_when_a_forward_speed_keeps_clear(robot_velocity, walker):
    cap, score = speed_decision((0., 0.), robot_velocity, [walker], S)
    assert escape_velocity((0., 0.), robot_velocity, [walker], S, 0., score) is None
    assert escape_velocity((0., 0.), robot_velocity, [], S, 0., 5.) is None


# A walker who stopped 1.1 m ahead and 0.45 m aside of a stopped robot
# (20261214-hard-isaac-crowd-8): every faster speed brushes them sooner, so
# scoring them held the limit at min_speed for good.
STANDING = (1.1, .45, 0., 0.)
AROUND = [(0., 0.), (.5, -.35), (1.1, -.6), (1.7, -.35), (2.5, 0.), (6., 0.)]  # Nav2 routing about 1 m around them
# NavFn's plan around someone marked only with body_radius: 0.7 m from their
# centre. The robot stopped 0.74 m from them and the stop zone held it for the
# last 12 s (20261214-fix-isaac-crowd-8).
TIGHT = [(0., 0.), (.5, -.1), (1.1, -.25), (1.7, -.1), (2.5, 0.), (6., 0.)]
THROUGH = [(x * .1, 0.) for x in range(60)]                                     # a plan that ignores them


def test_standing_person_beside_the_path_freezes_the_robot_without_a_plan():
    assert speed_limit((0., 0.), (0., 0.), limiting_people([STANDING], (0., 0.), None, S), S) == pytest.approx(S.min_speed)


def test_standing_person_the_plan_routes_around_does_not_limit_speed():
    people = limiting_people([STANDING], (0., 0.), AROUND, S)
    assert people == []
    limit, escape = avoid_people((0., 0.), (0., 0.), people, S, 0.)
    assert limit == S.max_speed and escape is None


def test_standing_person_on_the_plan_still_limits_speed():
    assert limiting_people([STANDING], (0., 0.), THROUGH, S) == [STANDING]
    assert speed_limit((0., 0.), (0., 0.), [STANDING], S) == pytest.approx(S.min_speed)


def test_moving_people_limit_speed_whatever_the_plan():
    walker = (1.1, .45, 0., -1.)
    assert limiting_people([walker, STANDING], (0., 0.), AROUND, S) == [walker]


def test_a_plan_far_from_the_robot_or_beyond_the_horizon_is_not_used():
    assert limiting_people([STANDING], (0., 3.), AROUND, S) == [STANDING]
    # Someone standing on the plan beyond max_speed * horizon (3.9 m) does not limit speed.
    far = (5., 0., 0., 0.)
    assert limiting_people([far], (0., 0.), THROUGH, S) == []
    assert len(path_ahead(THROUGH, (1., 0.), 1., S.plan_offset)) == 11
    assert path_ahead([], (0., 0.), 1., 1.) is None


def test_distance_to_path():
    assert distance_to_path((1., 1.), [(0., 0.), (2., 0.)]) == pytest.approx(1.)
    assert distance_to_path((3., 0.), [(0., 0.), (2., 0.)]) == pytest.approx(1.)
    assert distance_to_path((0., 1.), [(0., 0.)]) == pytest.approx(1.)


def test_a_plan_that_brushes_a_standing_person_does_not_exempt_them():
    assert distance_to_path(STANDING[:2], AROUND) >= S.plan_clearance
    assert distance_to_path(STANDING[:2], TIGHT) == pytest.approx(.7, abs=.03)
    assert limiting_people([STANDING], (0., 0.), TIGHT, S) == [STANDING]


def test_standing_people_get_a_wide_ring_and_walkers_do_not():
    walker, standing = (0., 0., 1., 0.), (5., 0., 0., 0.)
    far = [math.hypot(x - 5., y) for x, y in obstacle_points([standing], S)]
    assert max(far) == pytest.approx(S.standing_radius)
    ring = sorted(math.atan2(y, x - 5.) for x, y in obstacle_points([standing], S)
                  if math.hypot(x - 5., y) == pytest.approx(S.standing_radius))
    gaps = [b - a for a, b in zip(ring, ring[1:])] + [ring[0] + 2 * math.pi - ring[-1]]
    assert max(gaps) * S.standing_radius <= .1          # no gap the costmap could plan through
    assert max(math.hypot(*p) for p in obstacle_points([walker], S)) == pytest.approx(S.body_radius)


def test_the_standing_ring_never_covers_the_robot():
    beside = (0.95, .46, 0., 0.)     # where the walker stopped in 20261214-hard-isaac-crowd-8
    points = obstacle_points([beside], S, robot=(0., 0.))
    ring = [p for p in points if math.hypot(p[0] - beside[0], p[1] - beside[1]) > S.body_radius + 1e-6]
    assert ring and min(math.hypot(*p) for p in ring) >= S.standing_keep_out
    assert len(ring) < len([p for p in obstacle_points([beside], S)
                            if math.hypot(p[0] - beside[0], p[1] - beside[1]) > S.body_radius + 1e-6])


def test_standing_settings_match_the_nav2_stop_zone_and_footprint():
    """Plans keep a standing person beyond plan_clearance, which keeps their legs out of the stop zone."""
    import json
    import pathlib
    import yaml
    config = yaml.safe_load((pathlib.Path(__file__).parents[1] / 'config' / 'follow_nav2_params.yaml').read_text())
    zone = json.loads(config['collision_monitor']['ros__parameters']['StopZone']['points'])
    footprint = json.loads(config['local_costmap']['local_costmap']['ros__parameters']['footprint'])
    half_width = max(abs(y) for _, y in zone)
    legs = .2
    assert S.plan_clearance >= half_width + legs
    robot_half_width = max(abs(y) for _, y in footprint)
    assert S.standing_radius + robot_half_width >= S.plan_clearance
    assert S.standing_keep_out >= max(math.hypot(*p) for p in footprint)
