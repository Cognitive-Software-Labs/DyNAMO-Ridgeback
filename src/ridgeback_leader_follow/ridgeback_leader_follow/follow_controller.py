#!/usr/bin/env python3
"""Follow the locked leader through Nav2, reacting continuously to their motion.

The ROS-free ``FollowPlanner`` turns the leader and robot positions into a
standoff goal. ``FollowControllerNode`` sends that goal to Nav2's
``navigate_to_pose`` with a goal-updating behaviour tree and refreshes it
through ``goal_update``. Nav2 chooses the way around obstacles; this node
sets how fast to drive it from the leader's distance and velocity
(``pace_speed``) and keeps the robot facing the leader. While people_predictor
publishes an escape (someone about to walk into the robot whatever its speed
along Nav2's direction), that velocity replaces Nav2's translation.

Only a LOCKED leader starts or sustains following. A lock that drops is
bridged for ``coast_time`` on the leader's last LOCKED position and velocity,
so a brief perception gap does not halt and restart navigation. After that
navigation is cancelled and the robot only turns toward where the leader was
heading (``search_time``), to bring them back into the camera's view.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

Pose2D = Tuple[float, float, float]  # x, y, yaw in the global frame


@dataclass(frozen=True)
class FollowSettings:
    follow_distance: float = 1.2   # metres from robot centre to leader
    hold_tolerance: float = .15    # within follow_distance + this, turn in place only
    stale_timeout: float = .5      # seconds without a fresh LOCKED state before stopping
    # Aim at the leader's predicted position this far ahead (plus the state's
    # age). Without it the robot only matches the leader's speed and trails
    # by a constant gap.
    lead_time: float = 1.5
    max_speed: float = 2.          # leader speeds above this are clamped
    # Keep following the last LOCKED position, moved on at its velocity, for
    # this long after the lock drops. Zero stops at once.
    coast_time: float = 1.

    def __post_init__(self):
        if not (self.follow_distance > 0 and self.hold_tolerance >= 0 and self.stale_timeout > 0
                and self.lead_time >= 0 and self.max_speed > 0 and self.coast_time >= 0):
            raise ValueError('follow_distance, stale_timeout and max_speed must be positive; '
                             'hold_tolerance, lead_time and coast_time non-negative')


class LeaderVelocity:
    """Smoothed leader velocity from successive LOCKED positions of one track.

    ``time_constant`` (seconds) sets the smoothing whatever the message rate.
    A gap up to ``max_gap`` keeps the estimate, so it survives a bridged lock
    drop; a longer gap or another track starts again from zero. ``fast`` is
    the same estimate with a third of the smoothing: noisier, but it shows a
    leader slowing or turning back sooner.
    """

    def __init__(self, time_constant: float = .3, max_gap: float = 1.) -> None:
        self.time_constant, self.max_gap = time_constant, max_gap
        self.reset()

    def reset(self) -> None:
        self.track_id = self.stamp = self.position = None
        self.velocity = self.fast = (0., 0.)

    def update(self, track_id: int, stamp: float, position: Tuple[float, float]) -> Tuple[float, float]:
        if (track_id != self.track_id or self.stamp is None or stamp < self.stamp
                or stamp - self.stamp > self.max_gap):
            self.reset()
            self.track_id, self.stamp, self.position = track_id, stamp, position
            return self.velocity
        dt = stamp - self.stamp
        if dt <= 0:
            return self.velocity
        raw = ((position[0] - self.position[0]) / dt, (position[1] - self.position[1]) / dt)
        a = 1. - math.exp(-dt / self.time_constant) if self.time_constant > 0 else 1.
        self.velocity = (a * raw[0] + (1 - a) * self.velocity[0], a * raw[1] + (1 - a) * self.velocity[1])
        a = 1. - math.exp(-3. * dt / self.time_constant) if self.time_constant > 0 else 1.
        self.fast = (a * raw[0] + (1 - a) * self.fast[0], a * raw[1] + (1 - a) * self.fast[1])
        self.stamp, self.position = stamp, position
        return self.velocity


@dataclass(frozen=True)
class FollowDecision:
    goal: Optional[Pose2D]   # None: stop (cancel navigation)
    mode: str                # following | holding | stopped
    reason: str


class FollowPlanner:
    def __init__(self, settings: FollowSettings = FollowSettings()) -> None:
        self.settings = settings

    def decide(self, locked: bool, leader: Optional[Tuple[float, float]], age: Optional[float],
               robot: Optional[Pose2D], velocity: Tuple[float, float] = (0., 0.),
               coasting: bool = False) -> FollowDecision:
        """Return the goal for this tick. Every uncertain input stops the robot.

        ``leader``, ``age`` and ``velocity`` describe the latest LOCKED
        observation. ``coasting`` says the lock has dropped since: following
        then continues on that observation until it is ``coast_time`` old.
        """
        if not locked and not coasting:
            return FollowDecision(None, 'stopped', 'leader_not_locked')
        if leader is None or age is None or not math.isfinite(age):
            return FollowDecision(None, 'stopped', 'leader_state_stale')
        if coasting and age > self.settings.coast_time:
            return FollowDecision(None, 'stopped', 'leader_not_locked')
        if not coasting and age > self.settings.stale_timeout:
            return FollowDecision(None, 'stopped', 'leader_state_stale')
        if robot is None:
            return FollowDecision(None, 'stopped', 'no_robot_pose')
        speed = math.hypot(*velocity)
        if not math.isfinite(speed):
            velocity, speed = (0., 0.), 0.
        if speed > self.settings.max_speed:
            velocity = (velocity[0] * self.settings.max_speed / speed, velocity[1] * self.settings.max_speed / speed)
        horizon = age + self.settings.lead_time
        target = (leader[0] + velocity[0] * horizon, leader[1] + velocity[1] * horizon)
        dx, dy = target[0] - robot[0], target[1] - robot[1]
        distance = math.hypot(dx, dy)
        if not math.isfinite(distance):
            return FollowDecision(None, 'stopped', 'invalid_position')
        # Face the leader so it stays in the front camera's view.
        yaw = math.atan2(dy, dx) if distance > 1e-6 else robot[2]
        if distance <= self.settings.follow_distance + self.settings.hold_tolerance:
            return FollowDecision((robot[0], robot[1], yaw), 'holding', 'within_follow_distance')
        scale = (distance - self.settings.follow_distance) / distance
        return FollowDecision((robot[0] + dx * scale, robot[1] + dy * scale, yaw), 'following',
                              'coasting_through_lock_gap' if coasting else 'leader_locked')


def heading_rate(robot: Pose2D, leader: Tuple[float, float], gain: float, max_rate: float) -> float:
    """Turn rate that points the robot's front (and camera) at the leader."""
    error = math.atan2(leader[1] - robot[1], leader[0] - robot[0]) - robot[2]
    error = math.atan2(math.sin(error), math.cos(error))
    return max(-max_rate, min(max_rate, gain * error))


def pace_speed(gap: float, receding_speed: float, follow_distance: float, gain: float, max_speed: float,
               close_margin: float = .3) -> float:
    """Translation speed that matches the leader's pace and closes the gap.

    ``receding_speed`` is the leader's velocity along the robot-to-leader
    direction: positive walking away, negative walking toward the robot. The
    speed is that plus ``gain`` per metre the robot is too far back, so a
    slowing or stopping leader slows the robot, a lagging robot catches up,
    the robot glides to a stop at the follow distance, and a leader who turns
    back toward the robot stops it rather than raising its speed.

    The leader's speed is an estimate that lags when they turn or slow down.
    Closer than the follow distance it is trusted less, down to nothing at
    ``close_margin`` inside it, so a stale estimate cannot carry the robot
    into the leader.
    """
    if not all(math.isfinite(v) for v in (gap, receding_speed)):
        return 0.
    if receding_speed > 0. and gap < follow_distance:
        receding_speed *= max(0., 1. - (follow_distance - gap) / close_margin) if close_margin > 0 else 0.
    return max(0., min(max_speed, receding_speed + gain * (gap - follow_distance)))


def safe_speed(gap: float, stop_distance: float, reaction_time: float, deceleration: float) -> float:
    """Fastest approach from which the robot still stops ``stop_distance`` short.

    The leader's position and speed reach the robot about half a second late,
    and a tracked person who turns back is first reported as still walking
    away. So the robot assumes the leader may stop dead: it travels at its
    speed for ``reaction_time``, then brakes at ``deceleration``, and that
    must fit in the gap. The result is a headway that grows with speed.
    """
    budget = gap - stop_distance
    if not math.isfinite(budget) or budget <= 0.:
        return 0.
    return deceleration * (math.sqrt(reaction_time ** 2 + 2. * budget / deceleration) - reaction_time)


def retreat_speed(gap: float, follow_distance: float, margin: float, gain: float, max_speed: float) -> float:
    """Speed straight away from a leader who has come closer than the follow distance.

    Zero until the leader is ``margin`` inside the follow distance, then
    ``gain`` per metre, so the robot gives way to a leader walking back toward
    it instead of letting them walk into its stop zone.
    """
    if not math.isfinite(gap):
        return 0.
    return max(0., min(max_speed, gain * (follow_distance - margin - gap)))


def search_turn(robot: Pose2D, leader: Tuple[float, float], velocity: Tuple[float, float], rate: float) -> float:
    """Turn rate that sweeps the camera the way the leader was last moving.

    Positive (left) when the leader was crossing to the robot's left, negative
    to its right; when they were not crossing, toward the side they were on.
    """
    dx, dy = leader[0] - robot[0], leader[1] - robot[1]
    crossing = dx * velocity[1] - dy * velocity[0]
    if abs(crossing) < 1e-3:
        crossing = math.sin(math.atan2(dy, dx) - robot[2])
    return rate if crossing >= 0. else -rate


def receding_speed(robot: Tuple[float, float], leader: Tuple[float, float], velocity: Tuple[float, float]) -> float:
    """Leader velocity component away from the robot (negative: approaching)."""
    dx, dy = leader[0] - robot[0], leader[1] - robot[1]
    distance = math.hypot(dx, dy)
    if distance < 1e-6:
        return 0.
    return (velocity[0] * dx + velocity[1] * dy) / distance


def limit_speed(vx: float, vy: float, limit: float) -> Tuple[float, float]:
    """Scale (vx, vy) down to at most ``limit``, keeping Nav2's direction."""
    speed = math.hypot(vx, vy)
    if speed <= limit or speed == 0.:
        return vx, vy
    return vx * limit / speed, vy * limit / speed


def drive_speed(vx: float, vy: float, speed: float, lateral_max: float, minimum: float = .05) -> Tuple[float, float]:
    """Drive Nav2's direction of travel (robot frame) at ``speed``.

    Nav2's controller picks a cautious speed of its own on the short, moving
    follow goal and builds it up slowly after every replan. Its direction is
    kept, because that is what steers around obstacles; the magnitude becomes
    ``speed``. Sideways motion stays within ``lateral_max``. A command that is
    reversing or slower than ``minimum`` has no direction worth speeding up,
    so it is only capped at ``speed``.
    """
    current = math.hypot(vx, vy)
    if current < minimum or vx < 0. or not math.isfinite(speed):
        return limit_speed(vx, vy, max(0., speed) if math.isfinite(speed) else 0.)
    scale = speed / current
    if abs(vy) * scale > lateral_max:
        scale = max(lateral_max / abs(vy), min(1., scale))
    return vx * scale, vy * scale


def closing_speed_limit(pace: float, vx: float, vy: float, bearing: float, max_speed: float,
                        minimum_alignment: float = .3) -> float:
    """Speed along Nav2's direction that closes on the leader at ``pace``.

    ``pace`` is how fast the gap may shrink (``pace_speed``). Nav2 drives
    toward where the leader is heading, which is seldom straight at them:
    ``bearing`` is the leader's direction in the robot frame and (vx, vy)
    Nav2's command. Only the part of the motion toward the leader closes the
    gap, so a robot cutting a corner is slowed by how fast it nears the
    leader, not by how fast it moves, and one moving away from them is not
    held back by a gap it is not closing.
    """
    speed = math.hypot(vx, vy)
    if speed < 1e-6 or not math.isfinite(pace):
        return max(0., pace) if math.isfinite(pace) else 0.
    alignment = (vx * math.cos(bearing) + vy * math.sin(bearing)) / speed
    if alignment < -.1:
        return max_speed
    return min(max_speed, max(0., pace) / max(alignment, minimum_alignment))


def yaw_to_quaternion(yaw: float):
    return 0., 0., math.sin(yaw / 2), math.cos(yaw / 2)


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def main():
    import rclpy
    from action_msgs.msg import GoalStatus
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav2_msgs.action import NavigateToPose
    from nav2_msgs.msg import SpeedLimit
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.time import Time
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    from leader_follow_interfaces.msg import LeaderState

    class FollowControllerNode(Node):
        def __init__(self):
            super().__init__('follow_controller')
            share = get_package_share_directory('ridgeback_leader_follow')
            defaults = dict(leader_topic='leader_follow/leader', global_frame='odom', base_frame='base_link',
                            follow_distance=1.2, hold_tolerance=.15, stale_timeout=.5, lead_time=1.5,
                            coast_time=1., search_time=20., search_lead=2., search_rate=.6,
                            update_rate=5.,
                            behavior_tree=f'{share}/config/behavior_trees/follow_leader.xml',
                            navigate_action='navigate_to_pose', goal_update_topic='goal_update',
                            heading_gain=2., max_heading_rate=1.,
                            pace_matching=True, pace_gain=.8, max_pace=1.3, max_lateral_speed=.5,
                            # braking: what the base delivered when commanded to slow
                            # (about 1 m/s^2 in Isaac), not the smoother's limit.
                            stop_distance=.95, reaction_time=.5, braking=1.,
                            retreat_margin=.1, retreat_gain=1.5, max_retreat=.4,
                            speed_limit_topic='speed_limit', escape_topic='leader_follow/escape',
                            escape_timeout=.3,
                            controller_cmd_topic='cmd_vel_mppi', output_cmd_topic='cmd_vel_nav')
            for name, value in defaults.items():
                self.declare_parameter(name, value)
            p = lambda name: self.get_parameter(name).value
            self.global_frame, self.base_frame = p('global_frame'), p('base_frame')
            self.behavior_tree = p('behavior_tree')
            self.planner = FollowPlanner(FollowSettings(p('follow_distance'), p('hold_tolerance'),
                                                        p('stale_timeout'), p('lead_time'),
                                                        coast_time=p('coast_time')))
            self.velocity = LeaderVelocity(max_gap=max(1., p('coast_time')))
            # Latest LOCKED observation: (stamp, x, y). It outlives the lock so
            # the robot can coast through a gap and then look for the leader.
            self.last_locked = None
            # After a loss: face where the leader was heading (their last
            # position carried forward search_lead seconds), then sweep the
            # camera that way at search_rate until search_time has passed.
            self.search_time, self.search_lead, self.search_rate = p('search_time'), p('search_lead'), p('search_rate')
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.navigate = ActionClient(self, NavigateToPose, p('navigate_action'))
            self.goal_update = self.create_publisher(PoseStamped, p('goal_update_topic'), 10)
            self.status = self.create_publisher(String, 'leader_follow/follow_status', 10)
            self.leader = None
            self.goal_handle = None
            self.sending = False
            self.mode = None
            self.heading_gain, self.max_heading_rate = p('heading_gain'), p('max_heading_rate')
            self.stale_timeout = p('stale_timeout')
            # Nav2 chooses the direction; this node sets the speed from the
            # leader's pace and the gap (pace_speed), within people_predictor's
            # speed limit, so the robot speeds up and slows down with the leader.
            self.pace_matching, self.pace_gain, self.max_pace = p('pace_matching'), p('pace_gain'), p('max_pace')
            self.max_lateral_speed = p('max_lateral_speed')
            self.stop_distance, self.reaction_time, self.braking = p('stop_distance'), p('reaction_time'), p('braking')
            self.retreat_margin, self.retreat_gain, self.max_retreat = (
                p('retreat_margin'), p('retreat_gain'), p('max_retreat'))
            self.follow_distance = p('follow_distance')
            self.speed_limit = math.inf
            self.create_subscription(SpeedLimit, p('speed_limit_topic'), self.on_speed_limit, 10)
            # people_predictor's escape velocity (robot frame), with when it arrived.
            self.escape, self.escape_timeout = None, p('escape_timeout')
            self.create_subscription(TwistStamped, p('escape_topic'), self.on_escape, 10)
            # Nav2 plans translation; this node owns the turn rate so the
            # camera stays on the leader while the holonomic base sidesteps.
            self.cmd_out = self.create_publisher(TwistStamped, p('output_cmd_topic'), 10)
            self.create_subscription(TwistStamped, p('controller_cmd_topic'), self.on_controller_cmd, 10)
            # Whenever the controller is silent (navigation cancelled, aborted or
            # not yet started), command zero explicitly. A base without a command
            # timeout, such as Gazebo's drive bridge, otherwise keeps executing
            # the last non-zero command.
            self.last_controller_cmd = None
            self.create_timer(.05, self.hold_still)
            self.create_subscription(LeaderState, p('leader_topic'), self.on_leader, 10)
            self.create_timer(1. / float(p('update_rate')), self.tick)

        def on_speed_limit(self, msg):
            # people_predictor publishes an absolute limit; Nav2 reads 0 as none.
            self.speed_limit = msg.speed_limit if not msg.percentage and msg.speed_limit > 0 else math.inf

        def on_escape(self, msg):
            vx, vy = msg.twist.linear.x, msg.twist.linear.y
            self.escape = (self.get_clock().now(), vx, vy) if vx or vy else None

        def step_aside(self, cmd):
            """Drive people_predictor's escape, while it is fresh, instead of the command's translation."""
            if self.escape is None:
                return
            received, vx, vy = self.escape
            if (self.get_clock().now() - received).nanoseconds * 1e-9 > self.escape_timeout:
                self.escape = None
                return
            cmd.twist.linear.x, cmd.twist.linear.y = vx, vy

        def on_leader(self, msg):
            self.leader = msg
            if msg.state == LeaderState.LOCKED and msg.has_leader and msg.header.frame_id == self.global_frame:
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                if self.last_locked is not None and stamp < self.last_locked[0]:
                    self.velocity.reset()   # the clock went back: a new run
                self.velocity.update(msg.track_id, stamp, (msg.position.x, msg.position.y))
                self.last_locked = (stamp, msg.position.x, msg.position.y)

        def leader_estimate(self, max_age, lead_limit=math.inf):
            """The leader's position now, from the last LOCKED observation and velocity.

            ``None`` when that observation is older than ``max_age``. The
            velocity carries it forward for at most ``lead_limit`` seconds.
            """
            if self.last_locked is None:
                return None
            stamp, x, y = self.last_locked
            age = max(0., self.get_clock().now().nanoseconds * 1e-9 - stamp)
            if age > max_age:
                return None
            lead = min(age, lead_limit)
            vx, vy = self.velocity.velocity
            return x + vx * lead, y + vy * lead

        def hold_still(self):
            now = self.get_clock().now()
            if (self.last_controller_cmd is not None
                    and (now - self.last_controller_cmd).nanoseconds * 1e-9 < .15):
                return
            zero = TwistStamped()
            zero.header.stamp = now.to_msg()
            zero.header.frame_id = self.base_frame
            # Holding or between goals while LOCKED: stay in place but keep
            # turning toward the leader so the camera does not lose them, and
            # give way if they come closer than the follow distance.
            self.give_way(zero)
            self.step_aside(zero)
            self.face_leader(zero)
            self.cmd_out.publish(zero)

        def face_leader(self, cmd):
            robot = self.robot_pose()
            if robot is None:
                return
            if self.mode in ('following', 'holding'):
                leader = self.leader_estimate(self.planner.settings.coast_time)
                if leader is not None:
                    cmd.twist.angular.z = heading_rate(robot, leader, self.heading_gain, self.max_heading_rate)
                return
            # Lock lost: look for the leader without translating. First face
            # where they were heading; if they are not found there, sweep on
            # in the direction they were moving.
            leader = self.leader_estimate(self.search_time, self.search_lead)
            if leader is None:
                return
            age = self.get_clock().now().nanoseconds * 1e-9 - self.last_locked[0]
            if age <= self.search_lead + self.planner.settings.coast_time + 1.:
                cmd.twist.angular.z = heading_rate(robot, leader, self.heading_gain, self.max_heading_rate)
            else:
                cmd.twist.angular.z = search_turn(robot, leader, self.velocity.velocity, self.search_rate)

        def on_controller_cmd(self, cmd):
            self.last_controller_cmd = self.get_clock().now()
            self.match_pace(cmd)
            self.give_way(cmd)
            self.step_aside(cmd)
            self.face_leader(cmd)
            self.cmd_out.publish(cmd)

        def match_pace(self, cmd):
            if not self.pace_matching or self.mode != 'following':
                return
            robot = self.robot_pose()
            leader = self.leader_estimate(self.planner.settings.coast_time)
            if robot is None or leader is None:
                return
            gap = math.hypot(leader[0] - robot[0], leader[1] - robot[1])
            # The lower of the smooth and the quick estimate: slow to believe
            # the leader sped up, quick to believe they slowed or turned back.
            receding = min(receding_speed(robot[:2], leader, self.velocity.velocity),
                           receding_speed(robot[:2], leader, self.velocity.fast))
            pace = min(pace_speed(gap, receding, self.follow_distance, self.pace_gain, self.max_pace),
                       safe_speed(gap, self.stop_distance, self.reaction_time, self.braking))
            bearing = math.atan2(leader[1] - robot[1], leader[0] - robot[0]) - robot[2]
            speed = min(self.speed_limit, closing_speed_limit(
                pace, cmd.twist.linear.x, cmd.twist.linear.y, bearing, self.max_pace))
            cmd.twist.linear.x, cmd.twist.linear.y = drive_speed(
                cmd.twist.linear.x, cmd.twist.linear.y, speed, self.max_lateral_speed)

        def give_way(self, cmd):
            """Back straight away from a leader who has come inside the follow distance."""
            if not self.pace_matching or self.mode not in ('following', 'holding'):
                return
            robot = self.robot_pose()
            leader = self.leader_estimate(self.planner.settings.coast_time)
            if robot is None or leader is None:
                return
            gap = math.hypot(leader[0] - robot[0], leader[1] - robot[1])
            speed = retreat_speed(gap, self.follow_distance, self.retreat_margin, self.retreat_gain, self.max_retreat)
            if speed > 0.:
                bearing = math.atan2(leader[1] - robot[1], leader[0] - robot[0]) - robot[2]
                cmd.twist.linear.x, cmd.twist.linear.y = -speed * math.cos(bearing), -speed * math.sin(bearing)

        def robot_pose(self) -> Optional[Pose2D]:
            try:
                transform = self.tf_buffer.lookup_transform(self.global_frame, self.base_frame, Time())
            except TransformException:
                return None
            t, q = transform.transform.translation, transform.transform.rotation
            return t.x, t.y, quaternion_to_yaw(q.x, q.y, q.z, q.w)

        def tick(self):
            msg = self.leader
            now = self.get_clock().now().nanoseconds * 1e-9
            locked = msg is not None and msg.state == LeaderState.LOCKED and msg.has_leader
            if locked and msg.header.frame_id != self.global_frame:
                locked = False
                self.last_locked = None
                self.get_logger().warn(
                    f'leader frame {msg.header.frame_id!r} is not {self.global_frame!r}; stopping',
                    throttle_duration_sec=5.)
            leader = age = None
            if self.last_locked is not None:
                leader = self.last_locked[1:]
                age = max(0., now - self.last_locked[0])
            # Coast only out of following: a lock that drops before the robot
            # ever moved, or after it stopped, does not start it.
            coasting = not locked and leader is not None and self.mode in ('following', 'holding')
            decision = self.planner.decide(locked, leader, age, self.robot_pose(), self.velocity.velocity,
                                           coasting=coasting)
            if decision.mode != self.mode:
                self.get_logger().info(f'{decision.mode}: {decision.reason}')
                self.mode = decision.mode
            self.status.publish(String(data=f'{decision.mode}:{decision.reason}'))
            if decision.goal is None:
                self.stop()
                return
            pose = PoseStamped()
            pose.header.frame_id = self.global_frame
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = decision.goal[0], decision.goal[1]
            q = yaw_to_quaternion(decision.goal[2])
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
            if self.goal_handle is None and not self.sending:
                self.start(pose)
            else:
                self.goal_update.publish(pose)

        def start(self, pose):
            if not self.navigate.server_is_ready():
                self.get_logger().warn('navigate_to_pose is not ready', throttle_duration_sec=5.)
                return
            goal = NavigateToPose.Goal(pose=pose, behavior_tree=self.behavior_tree)
            self.sending = True
            self.navigate.send_goal_async(goal).add_done_callback(self.on_accepted)

        def on_accepted(self, future):
            self.sending = False
            handle = future.result()
            if not handle.accepted:
                self.get_logger().warn('follow goal rejected')
                return
            self.goal_handle = handle
            if self.mode == 'stopped':
                self.stop()   # the lock dropped while the goal was in flight
                return
            handle.get_result_async().add_done_callback(lambda f, h=handle: self.on_result(h, f))

        def on_result(self, handle, future):
            if self.goal_handle is handle:
                self.goal_handle = None   # aborted or finished: the next tick re-sends
                status = future.result().status
                if status != GoalStatus.STATUS_CANCELED:
                    self.get_logger().info(f'navigation ended with status {status}; re-sending')

        def stop(self):
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
                self.goal_handle = None

    rclpy.init()
    node = FollowControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
