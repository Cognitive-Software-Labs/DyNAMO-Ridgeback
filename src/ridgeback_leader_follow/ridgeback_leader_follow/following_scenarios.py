"""The plan's six scenario families, staged for a robot that follows.

The F1 routes (``realistic_scene.natural_scenario``) keep everyone 2-9 m in
front of a stationary observer for 20 s, so a following robot drives only a
few metres. Here the leader walks a loop of the modern office's open hall
(about 35 m: down the hall, round a turn at the far end and back along the
other side) and each family's event happens while the robot follows:

- ``leader_alone``: the loop by itself, straight legs and turns.
- ``crossing``: a passer-by crosses between the robot and the leader on the
  way out, and another on the way back.
- ``lookalike_parallel``: the leader's double walks beside them down the
  hall, then the two split up; the double stands where the leader passes
  again on the way back.
- ``lookalike_crossing``: the double walks ahead on the other side, and the
  two cross each other's paths (at different times) while walking.
- ``leader_stop``: the leader walks down the hall and stops among a group of
  standing people.
- ``crowd``: the loop among 2, 4 or 8 bystanders: crossers between robot and
  leader, oncoming walkers, a pair crossing ahead and people standing.

Every person keeps ``PEOPLE_CLEARANCE`` from every other at every moment and
``FURNITURE_CLEARANCE`` from furniture, except the pair who walk together.
A crosser passes between the robot and the leader by construction: their
crossing point is ``CROSS_BEHIND`` metres behind where the leader is then.
"""
import math

import numpy as np

from .crowd_scenarios import CrowdScenario, PersonPath, Waypoint

PACE = 1.1                  # m/s, the leader's walking pace (as realistic_scene.PACE)
START = .5                  # s the leader stands before walking, so the robot locks on first
DURATION = 40.
HALL_Y = (-3.2, 3.2)        # crossers start and end inside this band (open hall, clear of walls)
CROSS_BEHIND = 1.05         # metres behind the leader where a crosser crosses their path
# A crosser at CROSS_PACE across a leader walking at PACE comes no closer than
# CROSS_BEHIND * CROSS_PACE / hypot(PACE, CROSS_PACE) = 0.85 m to the leader;
# the robot, about 2.2 m behind, has a similar margin on the other side.
CROSS_HALF = 3.2            # metres either side of the leader's path where a crosser starts and ends
CROSS_PACE = 1.5
LEADER_COLOUR = (.15, .35, .85)
GREY = (.5, .5, .5)

# Down the hall, a drift left, round the far end and back along the right side.
# The return leg keeps 1.6 m from where crossers stand by the wall (y = -3.2).
LOOP = ((1.4, 0.), (7.5, 0.), (11.5, 2.), (17.5, 2.), (19.8, 0.), (17.5, -1.6), (9., -1.6), (5., -1.6))


def _route(points, start=0., pace=PACE, duration=DURATION):
    from .realistic_scene import route
    return route(points, start, pace, duration)


def _person(name, role, waypoints, colour=GREY, heading=None):
    if heading is None:
        moved = [w for w in waypoints if (w.x, w.y) != (waypoints[0].x, waypoints[0].y)]
        heading = math.atan2(moved[0].y - waypoints[0].y, moved[0].x - waypoints[0].x) if moved else 0.
    return PersonPath(name, role, colour, tuple(waypoints), initial_heading=float(heading))


def _standing(name, point, heading, duration=DURATION):
    return _person(name, 'bystander', (Waypoint(0., *point), Waypoint(duration, *point)), heading=heading)


def _leader(points=LOOP, duration=DURATION):
    return _person('lf_leader', 'leader', _route(points, START, PACE, duration), LEADER_COLOUR, 0.)


def _walk(name, points, depart, pace=PACE, duration=DURATION, colour=GREY):
    return _person(name, 'bystander', _route(points, depart, pace, duration), colour)


def leader_pose(leader, time):
    """Leader position and unit walking direction at ``time``."""
    x, y, heading = leader.sample(time)
    return np.array((x, y)), np.array((math.cos(heading), math.sin(heading)))


def crosser(name, leader, time, side=1., behind=CROSS_BEHIND, pace=CROSS_PACE, duration=DURATION):
    """A walker who crosses the leader's path ``behind`` metres behind them at ``time``.

    They walk across the hall (perpendicular to the leader), from the ``side``
    (+1 left of the leader, -1 right) to the other, and stand at both ends.
    """
    position, direction = leader_pose(leader, time)
    point = position - behind * direction
    normal = np.array((-direction[1], direction[0])) * side
    ends = [point + CROSS_HALF * normal, point - CROSS_HALF * normal]
    for end in ends:
        end[1] = min(max(end[1], HALL_Y[0]), HALL_Y[1])
    depart = time - float(np.linalg.norm(point - ends[0])) / pace
    if depart <= 0:
        raise ValueError(f'{name} would have to start walking before the scene')
    return _walk(name, [tuple(ends[0]), tuple(point), tuple(ends[1])], depart, pace, duration)


def beside(name, leader, offset, until, then, pace=PACE, duration=DURATION, step=.25, colour=LEADER_COLOUR):
    """Walk ``offset`` metres to the leader's left (negative: right) until ``until``,
    then walk on through ``then`` and stand."""
    waypoints = []
    for t in np.arange(0., until + 1e-9, step):
        position, direction = leader_pose(leader, float(t))
        p = position + offset * np.array((-direction[1], direction[0]))
        waypoints.append(Waypoint(round(float(t), 4), float(p[0]), float(p[1])))
    rest = _route([(waypoints[-1].x, waypoints[-1].y), *then], 0., pace, 1e6)
    for w in rest[1:]:
        if w.time >= 1e6:
            break
        waypoints.append(Waypoint(round(until + w.time, 4), w.x, w.y))
    if waypoints[-1].time > duration - .05:
        raise ValueError(f'{name} does not finish inside the scenario')
    waypoints.append(Waypoint(duration, waypoints[-1].x, waypoints[-1].y))
    return _person(name, 'bystander', waypoints, colour, heading=0.)


def load_following_scenario(name, crowd_size=4):
    """One of the plan's six families with the leader walking the hall loop."""
    from .crowd_scenarios import CROWD_SIZES
    if crowd_size not in CROWD_SIZES:
        raise ValueError(f'crowd_size must be one of {CROWD_SIZES}')
    leader = _leader()
    if name == 'leader_alone':
        people = ()
    elif name == 'crossing':
        # Out: from the left across the first straight. Back: from the left
        # (the hall's middle) across the return leg.
        people = (crosser('lf_passer', leader, 5.), crosser('lf_passer_2', leader, 27., side=1.))
    elif name == 'lookalike_parallel':
        # The double walks 1 m to the leader's right until the drift left, carries
        # straight on and stands; the leader passes them again on the way back.
        people = (beside('lf_lookalike', leader, -1., 7.5, ((14.5, -.2),)),)
    elif name == 'lookalike_crossing':
        # The leader starts on the right, inside the start-up lock's 30-degree
        # sector (at 1.6, -1 they stood just outside it, so the double alone was
        # in it and was locked), and drifts left; the double starts ahead
        # on the left and drifts right, so their paths cross 2.4 m apart in time.
        # The double then slows, the leader overtakes, and the double stands aside.
        leader = _leader(((1.8, -.7), (4., -1.), (8., 1.), (11.5, 2.), *LOOP[3:]))
        double = _route(((4., 1.), (6.4, 1.), (10.4, -1.), (13., -1.), (14.5, -.5)), START, PACE * .85)
        people = (_person('lf_lookalike', 'bystander', double, LEADER_COLOUR),)
    elif name == 'leader_stop':
        # The leader walks down the hall and joins three people standing at its far end.
        leader = _person('lf_leader', 'leader', _route(LOOP[:3] + ((16.3, 2.),), START, PACE, 25.), LEADER_COLOUR, 0.)
        group = (((17.3, 2.85), -2.4), ((17.4, 1.), 2.4), ((18., 2.), math.pi))
        people = tuple(_standing(f'lf_standing_{i}', p, h, 25.) for i, (p, h) in enumerate(group))
        return CrowdScenario(name, 25., (leader,) + people)
    elif name == 'crowd':
        # In order of joining as the crowd grows (2, 4, 8): a fast crosser between
        # robot and leader; an oncoming walker on the left; a pair crossing far
        # ahead; a walker overtaking on the way back; a crosser between robot and
        # leader on the return leg; and two people standing beside the drift.
        crowd = (
            crosser('lf_crowd_0', leader, 5.),
            _walk('lf_crowd_1', ((14., -1.3), (-1., -1.3)), 0.),
            _walk('lf_crowd_2', ((14.5, -3.2), (14.5, 3.1)), 2., .8),
            _walk('lf_crowd_3', ((15.4, -3.2), (15.4, 3.1)), 2., .8),
            _walk('lf_crowd_4', ((-2., -.3), (13., -.3)), 10.),
            crosser('lf_crowd_5', leader, 27.),
            _standing('lf_crowd_6', (8.6, 2.6), -1.6),
            _standing('lf_crowd_7', (9.4, 3.1), -2.),
        )
        people = crowd[:crowd_size]
    else:
        raise ValueError('Unknown scenario ' + name)
    return CrowdScenario(name, DURATION, (leader,) + people)


def clearances(scenario, dt=.1):
    """Closest pairwise centre distance among people, and closest leader approach
    to a simulated follower (``wander_scenario.follower_gap``)."""
    from .wander_scenario import follower_gap
    times = np.arange(0., scenario.duration + 1e-9, dt)
    tracks = {p.name: np.array([p.sample(t)[:2] for t in times]) for p in scenario.people}
    names = list(tracks)
    pairs = {(a, b): float(np.hypot(*(tracks[a] - tracks[b]).T).min())
             for i, a in enumerate(names) for b in names[i + 1:]}
    return pairs, follower_gap(tracks['lf_leader'], dt)
