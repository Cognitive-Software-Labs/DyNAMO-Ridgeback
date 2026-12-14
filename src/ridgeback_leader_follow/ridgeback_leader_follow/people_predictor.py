#!/usr/bin/env python3
"""Tell Nav2 where bystanders are heading, so it plans and paces around them.

The tracker publishes camera-confirmed people with velocities, and walkers
seen only by the lidar (``leader_follow/moving_people``: people approaching
from outside the camera view), moved on from their scan's stamp to the
people message's. This node excludes the leader, any other
tracked person within ``duplicate_radius`` of the leader (the tracker's
duplicates of them), and any lidar walker within ``leader_exclusion`` of the
leader's last position, and, for every other person:

* publishes a ``PointCloud2`` in the robot frame that marks the person's body
  now, and along ``mark_horizon`` seconds of their constant-velocity
  prediction when that is set (``leader_follow/people_obstacles``).
  A dedicated Nav2 obstacle layer consumes it; a ring of points beyond the
  layer's marking range clears the previous prediction on every update;
* publishes ``nav2_msgs/SpeedLimit`` on ``speed_limit``: the speed along the
  robot's current direction that, rolled out with the platform's acceleration
  limit, keeps it clearest of everyone's predicted motion over ``horizon``.
  Nav2's controller caps its speed accordingly, so the robot brakes for people
  it is about to pass close to, but not for someone who will pass behind it;
* publishes ``geometry_msgs/TwistStamped`` on ``leader_follow/escape``: when
  every speed along the current direction still ends in contact (someone
  walking straight at the robot, or a crossing it misjudged), the robot-frame
  velocity in any direction that keeps it clearest, which follow_controller
  drives instead of Nav2's command; zero otherwise. Nav2 cannot find this
  itself: its controller scales sideways and turning speed with the speed
  limit, so a robot capped to a crawl cannot step aside either.

A person standing still (``still_speed``) whom Nav2's latest plan
(``plan``) keeps ``plan_clearance`` from over the next ``max_speed`` times
``horizon`` metres is left out of the speed limit and the escape: the costmap
already routes the robot around them, and slowing does not widen a gap that
does not change. Scoring them let the robot crawl forever beside someone who
stopped 1 m ahead and 0.45 m aside: every faster speed brushed them sooner.

That exemption is only safe if the plan keeps them outside the collision
monitor's stop zone, which reaches 0.65 m to each side of the robot's centre.
A person marked with ``body_radius`` lets NavFn pass 0.7 m from their centre
(the 0.3 m disc plus the robot's 0.4 m half-width), close enough for their legs
to trip that zone and hold the robot for good. A standing person is therefore
marked with ``standing_radius`` instead, so plans keep about 1 m from them, and
``plan_clearance`` only exempts them when the plan actually does. The wider
ring is left out within ``standing_keep_out`` of the robot, so someone who
stops right beside it never covers the robot's own footprint.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple

Person2D = Tuple[float, float, float, float]  # x, y, vx, vy in the global frame


@dataclass(frozen=True)
class PredictionSettings:
    horizon: float = 3.          # seconds of motion considered for the speed limit
    mark_horizon: float = 0.     # seconds of predicted path marked in the costmap (0: where people are now)
    mark_step: float = .25       # seconds between marked predictions
    body_radius: float = .3      # metres marked around each predicted position
    comfort: float = 1.2         # centre distance at which no slowing is needed
    contact: float = .7          # centre distance treated as touching
    min_speed: float = .05       # slowest speed limit (m/s); Nav2 reads 0 as "no limit"
    max_speed: float = 1.3       # speed limit when nobody is predicted near (platform limit)
    acceleration: float = 1.     # platform acceleration limit used in the rollouts (m/s^2)
    speed_step: float = .05      # spacing of the candidate speeds
    time_step: float = .1        # rollout sampling (s)
    speed_preference: float = .1 # score a full stop pays over max_speed, to break near-ties
    impact_weight: float = 2.    # extra score for contact depth times speed (fraction of max_speed)
    escape_threshold: float = .3 # best forward score above which escaping is considered
    escape_margin: float = .2    # how much better than the best forward score an escape must be to start
    escape_release: float = .15  # forward score below which an escape under way ends
    escape_switch: float = .05   # how much better another escape must score to replace the one under way
    escape_keep: float = 0.      # how much worse than going on an escape under way may score and still go on
    escape_speeds: Tuple[float, ...] = (.3, .5, .8)   # candidate escape speeds (m/s)
    escape_directions: int = 12  # candidate escape directions, evenly spaced around the robot
    escape_lateral: float = .5   # sideways (robot-frame y) escape speed limit (m/s)
    escape_cost: float = .05     # score per m/s of escape speed, to prefer the gentlest escape
    still_speed: float = .2      # speed (m/s) below which a person counts as standing
    plan_clearance: float = .95  # distance from the plan beyond which a standing person does not limit speed:
                                 # stop-zone half-width 0.65 + legs 0.2 + 0.1 margin
    standing_radius: float = .6  # metres marked around a standing person: with the robot's 0.4 m half-width,
                                 # plans keep 1 m from their centre, beyond plan_clearance
    standing_keep_out: float = .7  # robot distance within which the standing ring is not marked
    plan_offset: float = 1.      # robot distance from the plan beyond which the plan is not trusted
    clear_radius: float = 7.     # ring radius that clears the previous prediction
    clear_points: int = 900

    def __post_init__(self):
        if not (0 < self.contact < self.comfort and 0 < self.min_speed < self.max_speed
                and self.acceleration > 0 and self.speed_step > 0 and self.time_step > 0
                and self.speed_preference >= 0 and self.impact_weight >= 0 and self.horizon > 0
                and self.escape_threshold >= 0 and self.escape_margin >= 0 and self.escape_cost >= 0
                and 0 <= self.escape_release <= self.escape_threshold and self.escape_switch >= 0 and self.escape_keep >= 0
                and self.escape_speeds and all(v > 0 for v in self.escape_speeds)
                and self.escape_directions >= 4 and self.escape_lateral > 0 and 0 <= self.mark_horizon and self.mark_step > 0
                and self.still_speed >= 0 and self.plan_clearance >= 0 and self.plan_offset > 0
                and self.standing_radius >= self.body_radius and self.standing_keep_out >= 0
                and self.body_radius > 0 and self.clear_radius > 0 and self.clear_points >= 8):
            raise ValueError('invalid people prediction settings')


def braking_travel(speed: float, target: float, times, acceleration: float):
    """Distance covered, and speed, at ``times`` while changing from ``speed`` to ``target``."""
    import numpy as np
    change = abs(target - speed) / acceleration
    a = math.copysign(acceleration, target - speed)
    times = np.asarray(times, dtype=float)
    reached = speed * change + .5 * a * change * change
    changing = times < change
    return (np.where(changing, speed * times + .5 * a * times * times, reached + target * (times - change)),
            np.where(changing, speed + a * times, target))


def velocity_change(velocity: Tuple[float, float], target: Tuple[float, float], times, acceleration: float):
    """Offsets (x, y), and speed, at ``times`` while changing ``velocity`` to ``target`` at ``acceleration``."""
    import numpy as np
    times = np.asarray(times, dtype=float)
    v0, v1 = np.asarray(velocity, dtype=float), np.asarray(target, dtype=float)
    change = float(np.hypot(*(v1 - v0)))
    a = (v1 - v0) / change * acceleration if change > 1e-9 else np.zeros(2)
    changing = np.minimum(times, change / acceleration)[:, None]
    offsets = v0 * changing + .5 * a * changing * changing + (times[:, None] - changing) * v1
    return offsets[:, 0], offsets[:, 1], np.hypot(*(v0 + a * changing).T)


def encounter_score(robot: Tuple[float, float], direction: Tuple[float, float], travel, speeds,
                    people: Sequence[Person2D], times, settings: PredictionSettings) -> float:
    """Score of one robot motion against everyone's predicted motion; lower is better.

    Closeness is zero at ``comfort``, one at ``contact``, and keeps growing
    inside ``contact``, so grazing a walker scores just above passing them and
    far below standing in their way. Inside ``contact`` the robot's speed adds
    ``impact_weight`` times the depth, so an unavoidable contact is met slowly.
    The score is the worst of these, discounted by how far in the future it
    happens.
    """
    import numpy as np
    travel = np.asarray(travel, dtype=float)
    return path_score(robot[0] + direction[0] * travel, robot[1] + direction[1] * travel, speeds,
                      people, times, settings)


def path_score(xs, ys, speeds, people: Sequence[Person2D], times, settings: PredictionSettings) -> float:
    """``encounter_score`` of a robot path given as positions and speeds at ``times``."""
    import numpy as np
    if not people:
        return 0.
    p = np.asarray(people, dtype=float)
    times = np.asarray(times, dtype=float)
    px, py = p[:, 0, None] + p[:, 2, None] * times, p[:, 1, None] + p[:, 3, None] * times
    distance = np.hypot(px - xs, py - ys)
    urgency = 1. - times / settings.horizon
    closeness = np.clip((settings.comfort - distance) / (settings.comfort - settings.contact), 0., None)
    depth = np.clip((settings.contact - distance) / settings.contact, 0., 1.)
    impact = settings.impact_weight * depth * np.asarray(speeds) / settings.max_speed
    return float(((closeness + impact) * urgency).max())


def speed_limit(robot: Tuple[float, float], robot_velocity: Tuple[float, float],
                people: Iterable[Person2D], settings: PredictionSettings, heading: float = 0.) -> float:
    """Speed cap that keeps the robot clearest of everyone's predicted motion.

    Each candidate speed along the robot's current direction of travel (its
    heading when nearly still) is rolled out over ``horizon`` with the
    platform's ``acceleration`` limit, against every person moving at constant
    velocity, and scored by ``encounter_score``; the cap is the candidate with
    the lowest score, with a small ``speed_preference`` for faster ones. Braking is therefore chosen only when it actually widens the
    gap: when a walker will pass behind, slowing would put the robot in their
    path, so the cap stays high.
    """
    return speed_decision(robot, robot_velocity, people, settings, heading)[0]


def speed_decision(robot: Tuple[float, float], robot_velocity: Tuple[float, float],
                   people: Iterable[Person2D], settings: PredictionSettings,
                   heading: float = 0., along_heading: bool = False) -> Tuple[float, float]:
    """``speed_limit`` and the ``encounter_score`` of the motion it chose.

    ``along_heading`` scores the candidates along ``heading``, turning the
    current velocity toward it, instead of along the current direction of
    travel: what Nav2 would resume once an escape that moved the robot some
    other way ends.
    """
    import numpy as np
    people = list(people)
    if not people:
        return settings.max_speed, 0.
    speed = math.hypot(*robot_velocity)
    direction = ((robot_velocity[0] / speed, robot_velocity[1] / speed) if speed > .1 and not along_heading
                 else (math.cos(heading), math.sin(heading)))
    times = np.arange(0., settings.horizon + 1e-9, settings.time_step)
    best = None
    count = int(round((settings.max_speed - settings.min_speed) / settings.speed_step))
    for k in range(count + 1):
        candidate = settings.max_speed - k * settings.speed_step
        if along_heading:
            xs, ys, speeds = velocity_change(robot_velocity, (direction[0] * candidate, direction[1] * candidate),
                                             times, settings.acceleration)
            encounter = path_score(robot[0] + xs, robot[1] + ys, speeds, people, times, settings)
        else:
            travel, speeds = braking_travel(speed, candidate, times, settings.acceleration)
            encounter = encounter_score(robot, direction, travel, speeds, people, times, settings)
        score = encounter + settings.speed_preference * (settings.max_speed - candidate) / settings.max_speed
        if best is None or score < best[0] - 1e-9:
            best = (score, candidate, encounter)
    return best[1], best[2]


def avoid_people(robot: Tuple[float, float], robot_velocity: Tuple[float, float],
                 people: Iterable[Person2D], settings: PredictionSettings, heading: float,
                 escaping: bool = False, previous: Optional[Tuple[float, float]] = None
                 ) -> Tuple[float, Optional[Tuple[float, float]]]:
    """The speed limit and, when needed, an escape velocity (global frame).

    ``escaping`` says an escape was under way: the speed limit is then scored
    along ``heading`` (``speed_decision``), so the escape goes on until
    resuming toward the heading is safe, rather than ending as soon as the
    sidestep's own direction looks clear. ``previous`` is the escape
    published for the last message, if any, which ``escape_velocity`` holds.
    """
    people = list(people)
    limit, score = speed_decision(robot, robot_velocity, people, settings, heading, along_heading=escaping)
    return limit, escape_velocity(robot, robot_velocity, people, settings, heading, score, previous)


def escape_velocity(robot: Tuple[float, float], robot_velocity: Tuple[float, float],
                    people: Iterable[Person2D], settings: PredictionSettings, heading: float,
                    forward_score: float,
                    previous: Optional[Tuple[float, float]] = None) -> Optional[Tuple[float, float]]:
    """Global-frame velocity that gets the robot out of someone's way, or ``None``.

    Considered only when the best speed along the current direction still
    scores ``escape_threshold`` or more (``forward_score``): every candidate
    in ``escape_directions`` around the robot at ``escape_speeds`` is rolled
    out with the acceleration limit and scored like the forward ones, plus
    ``escape_cost`` per m/s. Sideways speed in the robot frame stays within
    ``escape_lateral``. The best escape is returned only if it beats
    ``forward_score`` by ``escape_margin``: the robot steps aside or backs off
    only when that clearly avoids a contact going on would not.

    An escape under way (``previous``, the one published last) no longer
    needs the margin: it goes on while it scores better than going on plus
    ``escape_keep`` and going on scores at least ``escape_release``,
    and its velocity is kept unless another candidate beats it by
    ``escape_switch``. Deciding afresh on every message let a marginal escape
    lapse or change direction every few messages, and Nav2's forward command
    between them carried the robot into a crossing walker's lane. A stickier
    hold (keep 0.2, switch 0.1) cleared Gazebo but in Isaac, whose lagging
    commands and noisy walker speeds change the best answer faster, held
    escapes past the moment going on became better.
    """
    import numpy as np
    people = list(people)
    under_way = previous is not None and any(previous)
    if not people or forward_score < (settings.escape_release if under_way else settings.escape_threshold):
        return None
    times = np.arange(0., settings.horizon + 1e-9, settings.time_step)

    def score(target):
        xs, ys, speeds = velocity_change(robot_velocity, target, times, settings.acceleration)
        return (path_score(robot[0] + xs, robot[1] + ys, speeds, people, times, settings)
                + settings.escape_cost * math.hypot(*target))

    best = None
    for k in range(settings.escape_directions):
        relative = 2 * math.pi * k / settings.escape_directions
        for speed in settings.escape_speeds:
            if abs(math.sin(relative)) * speed > settings.escape_lateral + 1e-9:
                continue
            target = (speed * math.cos(heading + relative), speed * math.sin(heading + relative))
            candidate = score(target)
            if best is None or candidate < best[0] - 1e-9:
                best = (candidate, target)
    if best is None:
        return None
    if not under_way:
        return best[1] if best[0] < forward_score - settings.escape_margin else None
    kept = (score(previous), tuple(previous))
    if best[0] >= kept[0] - settings.escape_switch:
        best = kept
    return best[1] if best[0] < forward_score + settings.escape_keep else None


def path_ahead(path: Sequence[Tuple[float, float]], robot: Tuple[float, float], length: float,
               offset: float):
    """The part of ``path`` from the vertex nearest ``robot`` on, up to ``length`` metres of arc.

    ``None`` when the path is empty or the robot is more than ``offset`` from
    every vertex: such a plan is stale or belongs elsewhere.
    """
    import numpy as np
    if not path:
        return None
    points = np.asarray(path, dtype=float).reshape(-1, 2)
    gaps = np.hypot(points[:, 0] - robot[0], points[:, 1] - robot[1])
    start = int(np.argmin(gaps))
    if gaps[start] > offset:
        return None
    ahead = points[start:]
    arc = np.concatenate([[0.], np.cumsum(np.hypot(*np.diff(ahead, axis=0).T))])
    return ahead[arc <= length + 1e-9]


def distance_to_path(point: Tuple[float, float], path) -> float:
    """Shortest distance from ``point`` to the polyline ``path`` (one vertex is a point)."""
    import numpy as np
    p, path = np.asarray(point, dtype=float), np.asarray(path, dtype=float)
    if len(path) == 1:
        return float(np.hypot(*(p - path[0])))
    a, b = path[:-1], path[1:]
    ab = b - a
    length2 = (ab * ab).sum(axis=1)
    u = np.clip(((p - a) * ab).sum(axis=1) / np.where(length2 > 0, length2, 1.), 0., 1.)
    nearest = a + u[:, None] * ab
    return float(np.hypot(*(p - nearest).T).min())


def limiting_people(people: Iterable[Person2D], robot: Tuple[float, float],
                    path: Optional[Sequence[Tuple[float, float]]], settings: PredictionSettings) -> List[Person2D]:
    """The people the speed limit and escape consider.

    Everyone, except people standing still (below ``still_speed``) whom the
    upcoming ``path`` (Nav2's plan, ``path_ahead``) keeps at least
    ``plan_clearance`` from. Without a trusted plan nobody is left out.
    """
    people = list(people)
    ahead = None if path is None else path_ahead(path, robot, settings.max_speed * settings.horizon,
                                                  settings.plan_offset)
    if ahead is None or not len(ahead):
        return people
    return [p for p in people
            if math.hypot(p[2], p[3]) >= settings.still_speed
            or distance_to_path((p[0], p[1]), ahead) < settings.plan_clearance]


STANDING_RING_SPACING = .08   # metres between points of the standing ring: under two 0.05 m costmap cells


def obstacle_points(people: Iterable[Person2D], settings: PredictionSettings,
                    robot: Optional[Tuple[float, float]] = None) -> List[Tuple[float, float]]:
    """Body discs at each person's current and predicted positions (global frame).

    A person standing still (below ``still_speed``) also gets a ring at
    ``standing_radius``, except its points within ``standing_keep_out`` of
    ``robot``.
    """
    points = []
    steps = int(round(settings.mark_horizon / settings.mark_step))
    count = max(12, math.ceil(2 * math.pi * settings.standing_radius / STANDING_RING_SPACING))
    for x, y, vx, vy in people:
        for k in range(steps + 1):
            t = k * settings.mark_step
            cx, cy = x + vx * t, y + vy * t
            points.append((cx, cy))
            for ring, n in ((settings.body_radius / 2, 6), (settings.body_radius, 12)):
                for i in range(n):
                    a = 2 * math.pi * i / n
                    points.append((cx + ring * math.cos(a), cy + ring * math.sin(a)))
        if math.hypot(vx, vy) < settings.still_speed and settings.standing_radius > settings.body_radius:
            for i in range(count):
                a = 2 * math.pi * i / count
                px, py = x + settings.standing_radius * math.cos(a), y + settings.standing_radius * math.sin(a)
                if robot is None or math.hypot(px - robot[0], py - robot[1]) >= settings.standing_keep_out:
                    points.append((px, py))
    return points


def clearing_ring(settings: PredictionSettings) -> List[Tuple[float, float]]:
    """Robot-frame points beyond the marking range: their rays clear old predictions."""
    n = settings.clear_points
    return [(settings.clear_radius * math.cos(2 * math.pi * i / n),
             settings.clear_radius * math.sin(2 * math.pi * i / n)) for i in range(n)]


def bystanders(people: Sequence[Tuple[int, float, float, float, float]], leader_id: Optional[int],
               leader: Optional[Tuple[float, float]] = None, duplicate_radius: float = 0.) -> List[Person2D]:
    """Everyone but the leader's track and tracks within ``duplicate_radius`` of ``leader``.

    Two people's centres cannot be closer than a body width, so a second track
    that close to the leader is the tracker's duplicate of them, not a
    bystander to brake for.
    """
    others = [(x, y, vx, vy) for track_id, x, y, vx, vy in people if track_id != leader_id]
    return away_from(others, leader, duplicate_radius) if duplicate_radius > 0 else others


def away_from(people: Iterable[Person2D], centre: Optional[Tuple[float, float]], radius: float) -> List[Person2D]:
    """People further than ``radius`` from ``centre`` (all of them without a centre)."""
    if centre is None:
        return list(people)
    return [p for p in people if math.hypot(p[0] - centre[0], p[1] - centre[1]) > radius]


def advanced(people: Iterable[Person2D], seconds: float) -> List[Person2D]:
    """People moved on at their velocity by ``seconds`` (negative moves them back)."""
    return [(x + vx * seconds, y + vy * seconds, vx, vy) for x, y, vx, vy in people]


def main():
    import struct

    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav2_msgs.msg import SpeedLimit
    from nav_msgs.msg import Odometry, Path
    from rclpy.node import Node
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2, PointField
    from tf2_ros import Buffer, TransformException, TransformListener

    from leader_follow_interfaces.msg import LeaderState, People

    class PeoplePredictorNode(Node):
        def __init__(self):
            super().__init__('people_predictor')
            defaults = dict(people_topic='leader_follow/people', leader_topic='leader_follow/leader',
                            odom_topic='platform/odom', base_frame='base_link',
                            obstacle_topic='leader_follow/people_obstacles', speed_limit_topic='speed_limit',
                            escape_topic='leader_follow/escape', escape_hold=.5,
                            plan_topic='plan', plan_max_age=1.,
                            moving_topic='leader_follow/moving_people', moving_max_age=.5,
                            leader_exclusion=1., leader_memory=2., duplicate_radius=.45,
                            cloud_height=.5, horizon=3., mark_horizon=0., comfort=1.2, contact=.7,
                            min_speed=.05, max_speed=1.3, acceleration=1.)
            for name, value in defaults.items():
                self.declare_parameter(name, value)
            p = lambda name: self.get_parameter(name).value
            self.settings = PredictionSettings(horizon=p('horizon'), mark_horizon=p('mark_horizon'),
                                               comfort=p('comfort'), contact=p('contact'),
                                               min_speed=p('min_speed'), max_speed=p('max_speed'),
                                               acceleration=p('acceleration'))
            self.base_frame, self.height = p('base_frame'), float(p('cloud_height'))
            self.ring = clearing_ring(self.settings)
            self.leader_id = None
            self.leader_seen = None   # (stamp, x, y, vx, vy) of the leader's last track
            self.moving = None        # latest lidar-only walkers message
            self.moving_max_age = float(p('moving_max_age'))
            self.leader_exclusion = float(p('leader_exclusion'))
            self.leader_memory = float(p('leader_memory'))
            self.duplicate_radius = float(p('duplicate_radius'))
            self.escaped_at = None    # stamp of the last escape published
            self.away = None          # escape published for the last message (global frame), held next time
            self.escape_hold = float(p('escape_hold'))
            self.robot_velocity = (0., 0.)
            self.plan = None          # (stamp, frame, [(x, y), ...]) of Nav2's latest plan
            self.plan_max_age = float(p('plan_max_age'))
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.cloud = self.create_publisher(PointCloud2, p('obstacle_topic'), 10)
            self.limit = self.create_publisher(SpeedLimit, p('speed_limit_topic'), 10)
            self.escape = self.create_publisher(TwistStamped, p('escape_topic'), 10)
            self.create_subscription(LeaderState, p('leader_topic'), self.on_leader, 10)
            self.create_subscription(Odometry, p('odom_topic'), self.on_odom, 10)
            self.create_subscription(People, p('moving_topic'), self.on_moving, 10)
            self.create_subscription(People, p('people_topic'), self.on_people, 10)
            self.create_subscription(Path, p('plan_topic'), self.on_plan, 10)

        def on_plan(self, msg):
            self.plan = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg.header.frame_id,
                         [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses])

        def current_plan(self, at, frame):
            if self.plan is None or self.plan[1] != frame or not abs(at - self.plan[0]) <= self.plan_max_age:
                return None
            return self.plan[2]

        def on_leader(self, msg):
            self.leader_id = int(msg.track_id) if msg.has_leader else None

        def on_moving(self, msg):
            self.moving = msg

        def leader_centre(self, at):
            if self.leader_seen is None or not 0 <= at - self.leader_seen[0] <= self.leader_memory:
                return None
            seen, x, y, vx, vy = self.leader_seen
            return x + vx * (at - seen), y + vy * (at - seen)

        def on_odom(self, msg):
            # Body-frame twist; rotated into the global frame with the TF yaw below.
            self.robot_velocity = (msg.twist.twist.linear.x, msg.twist.twist.linear.y)

        def on_people(self, msg):
            try:
                tf = self.tf_buffer.lookup_transform(msg.header.frame_id, self.base_frame, Time())
            except TransformException:
                return
            t, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            c, s = math.cos(yaw), math.sin(yaw)
            bx, by = self.robot_velocity
            velocity = (c * bx - s * by, s * bx + c * by)
            at = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            for p in msg.people:
                if int(p.id) == self.leader_id:
                    self.leader_seen = (at, p.position.x, p.position.y, p.velocity.x, p.velocity.y)
            people = bystanders([(int(p.id), p.position.x, p.position.y, p.velocity.x, p.velocity.y)
                                 for p in msg.people], self.leader_id, self.leader_centre(at), self.duplicate_radius)
            moving = self.moving
            moving_at = None if moving is None else moving.header.stamp.sec + moving.header.stamp.nanosec * 1e-9
            if (moving is not None and moving.header.frame_id == msg.header.frame_id
                    and abs(at - moving_at) <= self.moving_max_age):
                # Walkers come from scans, which can run late (about 0.3 s in
                # Isaac): move them on to this message's stamp. Duplicates of
                # confirmed people are harmless here; the leader is not.
                walkers = advanced([(m.position.x, m.position.y, m.velocity.x, m.velocity.y) for m in moving.people],
                                   at - moving_at)
                people += away_from(walkers, self.leader_centre(at), self.leader_exclusion)
            escaping = self.escaped_at is not None and 0 <= at - self.escaped_at <= self.escape_hold
            limiting = limiting_people(people, (t.x, t.y), self.current_plan(at, msg.header.frame_id), self.settings)
            limit, away = avoid_people((t.x, t.y), velocity, limiting, self.settings, yaw, escaping, self.away)
            self.away = away
            self.limit.publish(SpeedLimit(header=msg.header, percentage=False, speed_limit=float(limit)))
            escape = TwistStamped()
            escape.header.stamp, escape.header.frame_id = msg.header.stamp, self.base_frame
            if away is not None:   # to the robot frame; zero means no escape
                self.escaped_at = at
                escape.twist.linear.x, escape.twist.linear.y = c * away[0] + s * away[1], -s * away[0] + c * away[1]
            self.escape.publish(escape)
            # Points to the robot frame: the obstacle layer raytraces from the cloud's origin.
            local = []
            for gx, gy in obstacle_points(people, self.settings, (t.x, t.y)):
                dx, dy = gx - t.x, gy - t.y
                local.append((c * dx + s * dy, -s * dx + c * dy))
            cloud = PointCloud2()
            cloud.header.frame_id = self.base_frame
            cloud.header.stamp = self.get_clock().now().to_msg()
            cloud.height, cloud.is_bigendian, cloud.is_dense = 1, False, True
            cloud.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                            for i, n in enumerate('xyz')]
            cloud.point_step = 12
            points = local + self.ring
            cloud.width = len(points)
            cloud.row_step = 12 * len(points)
            cloud.data = b''.join(struct.pack('<fff', x, y, self.height) for x, y in points)
            self.cloud.publish(cloud)

    rclpy.init()
    node = PeoplePredictorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
