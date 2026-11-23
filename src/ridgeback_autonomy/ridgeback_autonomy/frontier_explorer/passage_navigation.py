"""Narrow-passage crossings, shared by the explorer and the mission manager: check it fits,
align before it, cross at that heading, and retreat and retry once if a crossing stalls.

One ``PassageNavigator`` runs the whole protocol; its node supplies a small host (the lock it
works under, how a leg is sent, cancelled and finished, the map it checks against, and where
heavy geometry runs). ``ExplorerPassageHost`` below drives frontier goals through the
explorer's MissionGuard; ``mission.passage_host.MissionPassageHost`` drives the mission's own
goals (views of G1, the pre-parking pose, the way home) through its single Nav2 goal slot,
with the geometry on a worker thread so its single-threaded executor keeps serving odometry.

Before a goal is sent, Nav2's own planner gives the path; ``narrow_passage``
finds the first stretch of it too narrow to turn in. Without one the goal goes out as before.
With one that fits, the goal becomes legs, each owned by the explorer's MissionGuard like any
frontier goal: the alignment pose (tight goal checker, the robot turning where it can), the
release pose beyond the passage at the same heading (Nav2's controller, holonomic, keeps the
heading and corrects sideways), then a fresh plan from there, so a second passage on the way
is crossed the same way, and finally the original goal with the shared checker. A robot
already aligned in the passage crosses from where it stands; one that is not, and cannot turn
there, first backs straight out to where it can (checked like the stall retreat below). Where
the map ends inside or just beyond a passage, the crossing stops at the last pose the map
shows clear, or at the alignment pose, and plans again once the LiDAR has looked. Both passage
legs use a Nav2 behaviour tree without recoveries, so no spin or back-up runs inside a passage.

A passage that cannot be crossed is refused like an unreachable goal and remembered, so the
explorer does not pick that goal again (and exploration can finish) until something the
refusal depended on changes: the robot's pose, lethal cells around the passage, or, for a
refusal caused by unmapped cells, how much of that area is mapped.

The crossing leg itself is not a Nav2 navigation goal: Nav2's planner replans its own path
(2026-11-21 RoboCup: up to 0.07 m beside the checked line) and SLAM places walls a few
centimetres off (0.06 m there), so the robot passed a real jamb at 0.013 m. Stopped at the
start, the crossing is checked again against both live scans, which show the jambs where they
are relative to the robot: the route is moved across by up to 0.10 m to where the swept
footprint keeps the margin to every return, or the passage is not entered. That exact route
goes to Nav2's controller (FollowPath: no planner, no recoveries) under a speed limit, and
every scan and odometry message checks the parking legs' LiDAR rule against it: the margin
over the stopping path at the current velocity (lateral drift and any turn included, as the
footprint is held at the robot's actual pose), nothing on the rest of the route, and fresh
scans. A violation stops the crossing like a stall.

A crossing that makes no progress (neither the pose nor Nav2's remaining distance changes
over ``stall_window_s``, so slow motion under the collision monitor does not count) is
cancelled. Once Nav2 has released it and odometry confirms the stop, both scans are fresh,
the robot is still aligned, and the straight backward retreat to the alignment pose keeps
the margin to the costmap and to every live return, it backs up slowly with Nav2's own
collision-checked BackUp, realigns and crosses once more on a fresh plan. Anything else, or
a second stall, stops there and marks the passage blocked. Off unless
``narrow_passage_enabled`` (the parking mission sets it).
"""
import math
import os
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import BackUp, ComputePathToPose, FollowPath
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException

from ridgeback_autonomy.frontier_explorer.camera_coverage import map_view
from ridgeback_autonomy.frontier_explorer.narrow_passage import (
    PassageLimits, crossing_route, find_passage, heading_error, live_crossing, retreat_problem)
from ridgeback_autonomy.mission.motion_settlement import MotionSettlement
from ridgeback_autonomy.mission.parking_clearance import ClearanceLimits, clearance_reason, scan_points
from ridgeback_autonomy.mission.parking_geometry import (
    load_nav2_footprint, normalize_angle, parking_footprint)

NO_RECOVERY_BT = '/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_w_replanning_time.xml'


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ExplorerPassageHost:
    """The explorer's side: its MissionGuard owns every leg, its global costmap is the map,
    and a refused or failed passage counts as a failure of the frontier goal."""

    def __init__(self, node):
        self.node = node
        self._grid_cache = (None, None)

    @property
    def lock(self):
        return self.node.mission_guard.lock

    def frame(self):
        return self.node.current_costmap_frame()

    def base_frame(self):
        return self.node.robot_base_frame

    def paused(self):
        return self.node.mission_guard.paused

    def can_send(self):
        guard = self.node.mission_guard
        return guard.allowed() and guard.handle is None

    def driving(self):
        guard = self.node.mission_guard
        return guard.handle is not None or guard.goal_pending

    def grid(self):
        msg = self.node.current_costmap
        if msg is None:
            return None
        if self._grid_cache[0] is not msg:
            self._grid_cache = (msg, map_view(msg))
        return self._grid_cache[1]

    def send_leg(self, pose, behavior_tree):
        return self.node.send_goal_to_nav2((pose[0], pose[1]), yaw=pose[2], behavior_tree=behavior_tree)

    def send_action(self, client, goal):
        self.node.mission_guard.goal_pending = True
        client.send_goal_async(goal).add_done_callback(self.node._goal_response_callback)
        return True

    def cancel(self):
        self.node.mission_guard.cancel()

    def compute(self, work, then):
        then(work())                    # the explorer's executor has threads to spare

    def final(self, crossing, start_xy):
        if not self.node.send_goal_to_nav2(crossing['target'], start_xy):
            self.node.current_goal = None

    def abandoned(self):
        self.node.current_goal = None

    def failed(self, crossing, why, blocked):
        node = self.node
        if node.current_goal is not None:
            node._register_goal_failure(node.current_goal, why)
        node.current_goal = None
        node._retry_after_wall_time = time.time() + node._abort_retry_delay


class PassageNavigator:
    PARAMETERS = dict(
        narrow_passage_enabled=False,
        narrow_passage_margin_m=0.05,
        narrow_passage_align_tolerance=[0.05, 0.10],      # m, rad at the alignment pose
        narrow_passage_cross_tolerance=[0.10, 0.15],      # m, rad at the release pose
        narrow_passage_shared_tolerance=[0.40, 3.15],     # nav2_params.yaml general checker
        narrow_passage_goal_checker='general_goal_checker',
        narrow_passage_stall_window_s=12.0,
        narrow_passage_stall_motion_m=0.03,
        narrow_passage_stall_progress_m=0.03,
        narrow_passage_retreat_speed=0.05,
        narrow_passage_max_aligned_rad=0.25,
        narrow_passage_scan_max_age_s=0.5,
        narrow_passage_settle_timeout_s=10.0,
        narrow_passage_odometry_topic='platform/odom/filtered',
        narrow_passage_lidar_topics=['sensors/lidar2d_0/scan', 'sensors/lidar2d_1/scan'],
        narrow_passage_path_timeout_s=5.0,
        narrow_passage_cross_speed=0.15,                  # m/s, Nav2 speed limit while crossing
        narrow_passage_controller='FollowPath',
        narrow_passage_progress_checker='progress_checker',
    )
    WATCH_PERIOD_S = 0.1
    REFUSALS_KEPT = 64               # bounded record of refused goals
    REPEAT_RADIUS_M = 0.30           # a goal this close to a refused one is the same goal
    MOVED_M = 0.25                   # the robot moved: refusals are judged again from here
    # Cells in a band along a refused passage (1.5 m beyond each end, 0.6 m to each side)
    # that must change to plan it again: lethal ones that appeared or went, and stayed so for
    # PERSIST_S (the live costmap's obstacle layer flickers: 16 of 26 reconsiderations on
    # 2026-11-21 came from cells that flipped back), or, for a refusal over unmapped cells,
    # cells newly mapped. A goal is reconsidered for map changes at most MAP_RECONSIDERATIONS
    # times until the robot moves.
    LETHAL_CHANGE_CELLS = 4
    MAPPED_CHANGE_CELLS = 20
    PERSIST_S = 4.0
    MAP_RECONSIDERATIONS = 3
    BAND_ALONG_M, BAND_ACROSS_M = 1.5, 0.6
    MAX_LEGS = 6                     # passage legs for one goal

    def __init__(self, node, host=None):
        self.node = node
        self.host = host if host is not None else ExplorerPassageHost(node)
        for name, value in self.PARAMETERS.items():
            node.declare_parameter(name, value)
        node.declare_parameter('narrow_passage_nav2_params_path', os.path.join(
            get_package_share_directory('ridgeback_autonomy'), 'config', 'nav2_params.yaml'))
        p = lambda n: node.get_parameter('narrow_passage_' + n).value
        self.enabled = bool(p('enabled'))
        self.max_aligned = float(p('max_aligned_rad'))
        self.limits = PassageLimits(margin_m=float(p('margin_m')), aligned_rad=self.max_aligned)
        self.align_tol = tuple(map(float, p('align_tolerance')))
        self.cross_tol = tuple(map(float, p('cross_tolerance')))
        self.shared_tol = tuple(map(float, p('shared_tolerance')))
        self.checker = str(p('goal_checker'))
        self.stall_s = float(p('stall_window_s'))
        self.stall_motion = float(p('stall_motion_m'))
        self.stall_progress = float(p('stall_progress_m'))
        self.retreat_speed = float(p('retreat_speed'))
        self.scan_age = float(p('scan_max_age_s'))
        self.settle_s = float(p('settle_timeout_s'))
        self.path_timeout = float(p('path_timeout_s'))
        self.cross_speed = float(p('cross_speed'))
        self.controller = str(p('controller'))
        self.progress_checker = str(p('progress_checker'))
        self.twist = None             # (vx, vy, wz, monotonic s) from the latest odometry
        self._watched_s = 0.0
        self.crossing = None          # the current goal's passage legs and recovery state
        self.blocked = []             # (x, y) of passages found blocked, never crossed again
        self.refusals = []            # refused goals and what the refusal depended on
        self.reconsidered = []        # [goal, map-change reconsiderations since the robot moved]
        self.unfinished = None        # a passage left where the map ended, robot still in it
        self.reports = []             # one summary per crossing, for logs and tests
        self.scans = {}
        self.motion = MotionSettlement(stable_s=0.5)
        if not self.enabled:
            return
        self.footprint = parking_footprint(load_nav2_footprint(
            str(node.get_parameter('narrow_passage_nav2_params_path').value)))
        group = MutuallyExclusiveCallbackGroup()
        self.path_client = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
        self.backup_client = ActionClient(node, BackUp, 'backup')
        self.follow_client = ActionClient(node, FollowPath, 'follow_path')
        self.speed_publisher = node.create_publisher(SpeedLimit, 'speed_limit', 10)
        self.param_client = node.create_client(SetParameters, 'controller_server/set_parameters')
        node.create_subscription(Odometry, str(p('odometry_topic')), self.on_odometry, 10,
                                 callback_group=group)
        for topic in p('lidar_topics'):
            node.create_subscription(LaserScan, topic, lambda m, t=topic: self.on_scan(t, m), 10,
                                     callback_group=group)
        node.get_logger().info(f'Narrow-passage crossings enabled ({type(self.host).__name__}): align, '
                               'cross, one retreat and retry')

    @property
    def active(self):
        return self.crossing is not None

    # Inputs.

    def on_odometry(self, msg):
        t = msg.twist.twist
        self.twist = (t.linear.x, t.linear.y, t.angular.z, time.monotonic())
        self.watch()
        with self.host.lock:
            self.motion.observe((t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z),
                                Time.from_msg(msg.header.stamp).nanoseconds,
                                self.node.get_clock().now().nanoseconds, time.monotonic(),
                                frame_valid=msg.child_frame_id == self.host.base_frame())

    def on_scan(self, topic, msg):
        self.scans[topic] = (msg, time.monotonic())
        self.watch()

    def robot_pose(self, max_age_s=None):
        """(x, y, yaw) in the costmap frame, or None; with ``max_age_s``, None unless the
        localization transform is at most that old on the node's clock."""
        try:
            stamped = self.node.tf_buffer.lookup_transform(
                self.host.frame(), self.host.base_frame(), Time())
        except TransformException:
            return None
        if max_age_s is not None:
            age = (self.node.get_clock().now() - Time.from_msg(stamped.header.stamp)).nanoseconds * 1e-9
            if not -max_age_s <= age <= max_age_s:
                return None
        t = stamped.transform
        return t.translation.x, t.translation.y, _yaw(t.rotation)

    def base_points(self):
        """(xs, ys, oldest age s) of both scans' returns in the base frame, or why they cannot
        be used now."""
        import numpy as np
        xs, ys, age = [], [], 0.0
        for topic in self.node.get_parameter('narrow_passage_lidar_topics').value:
            entry = self.scans.get(topic)
            if entry is None or time.monotonic() - entry[1] > self.scan_age:
                return f'lidar_stale: {topic}'
            scan = entry[0]
            try:
                t = self.node.tf_buffer.lookup_transform(self.host.base_frame(), scan.header.frame_id,
                                                         Time()).transform
            except TransformException:
                return f'lidar_frame_unavailable: {scan.header.frame_id}'
            bx, by = scan_points(scan, (t.translation.x, t.translation.y, _yaw(t.rotation)))
            xs.append(bx)
            ys.append(by)
            age = max(age, time.monotonic() - entry[1])
        return np.concatenate(xs), np.concatenate(ys), age

    def live_points(self, robot):
        """Map (xs, ys) of both scans' returns, or why they cannot be used now."""
        points = self.base_points()
        if isinstance(points, str):
            return points
        bx, by, _ = points
        c, s = math.cos(robot[2]), math.sin(robot[2])
        return robot[0] + c * bx - s * by, robot[1] + s * bx + c * by

    # Starting a goal.

    def navigate(self, target, start):
        """Plan ``target`` (map xy) first; the host's goal stays its own while this runs.
        False when nothing could be started (the caller retries next tick)."""
        if not self.path_client.server_is_ready():
            return False
        goal = ComputePathToPose.Goal()
        goal.goal = self._pose(target[0], target[1], 0.0)
        goal.use_start = False
        self.crossing = dict(phase='planning', target=tuple(target), attempts=0, started=time.monotonic(),
                             deadline=time.monotonic() + self.path_timeout, passage=None, notes=[])
        future = self.path_client.send_goal_async(goal)
        future.add_done_callback(lambda f, c=self.crossing: self._on_path_goal(f, c))
        return True

    def _pose(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = self.host.frame()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return msg

    def _on_path_goal(self, future, crossing):
        try:
            handle = future.result()
        except Exception as exc:
            return self._planned(crossing, None, f'path request failed: {exc}')
        if not handle.accepted:
            return self._planned(crossing, None, 'path request rejected')
        handle.get_result_async().add_done_callback(lambda f: self._on_path(f, crossing))

    def _on_path(self, future, crossing):
        try:
            wrapped = future.result()
            ok = wrapped.status == GoalStatus.STATUS_SUCCEEDED and wrapped.result.path.poses
            path = [(p.pose.position.x, p.pose.position.y) for p in wrapped.result.path.poses] if ok else None
        except Exception as exc:
            return self._planned(crossing, None, f'path unavailable: {exc}')
        self._planned(crossing, path, None if path else 'no path to the goal')

    def _planned(self, crossing, path, problem):
        node = self.node
        with self.host.lock:
            if crossing is not self.crossing or crossing['phase'] not in ('planning', 'replanning'):
                return
            if problem is not None:
                # Unknown passages: the goal goes out as the explorer always sent it.
                return self._send_final(f'{problem}; goal sent unchanged')
            costmap = self.host.grid()
            robot = self.robot_pose()
            path = self._behind(robot) + list(path)
            if costmap is None:
                return self._send_final(None)
            crossing['phase'] = 'checking'
        self.host.compute(lambda: find_passage(path, costmap, self.footprint, self.limits, robot),
                          lambda passage: self._apply_plan(crossing, passage, costmap, robot))

    def _apply_plan(self, crossing, passage, costmap, robot):
        node = self.node
        with self.host.lock:
            if crossing is not self.crossing or crossing['phase'] != 'checking':
                return
            if passage is None:
                return self._send_final(None)
            crossing['passage'] = passage
            centre = passage.centreline[len(passage.centreline) // 2]
            if any(math.dist(centre, b) < 0.5 for b in self.blocked):
                passage.problem, passage.kind = 'passage already found blocked', 'blocked'
            if passage.problem is not None:
                self._remember_refusal(crossing, passage, costmap, robot)
                return self._fail(f'passage refused ({passage.kind}): {passage.problem}', blocked=False)
            crossing['legs'] = crossing.get('legs', 0) + 1
            if crossing['legs'] > self.MAX_LEGS:
                return self._fail(f'more than {self.MAX_LEGS} passage legs for one goal', blocked=False)
            crossing['notes'].append(
                f'passage {passage.width_m:.2f} m chord at ({centre[0]:.2f}, {centre[1]:.2f}), heading '
                f'{math.degrees(passage.heading):.0f} deg, {passage.mode}'
                + (f', swept clearance {passage.clearance_m:.3f} m' if passage.clearance_m < math.inf else '')
                + (', release where the map ends' if passage.partial else ''))
            where = f'{passage.width_m:.2f} m chord at ({centre[0]:.2f}, {centre[1]:.2f})'
            if passage.mode == 'retreat':
                if crossing.get('retreated'):
                    return self._fail('a second retreat out of a passage for one goal', blocked=False)
                crossing['retreated'] = True
                node.get_logger().info(
                    f'Narrow passage: in one at {where}, not aligned and unable to turn; backing '
                    f'straight out to ({passage.retreat[0]:.2f}, {passage.retreat[1]:.2f}) first')
                crossing.update(phase='settle', then='replan', deadline=time.monotonic() + self.settle_s)
                self.motion.reset()
                return
            release = f'({passage.release[0]:.2f}, {passage.release[1]:.2f})' if passage.release else '-'
            node.get_logger().info(
                f'Narrow passage on the way: {where}; {passage.mode}: from ({passage.align[0]:.2f}, '
                f'{passage.align[1]:.2f}) heading {math.degrees(passage.align[2]):.0f} deg to {release}'
                + (' (where the map ends)' if passage.partial else ''))
            if passage.mode == 'in_place':
                self._cross()
            else:
                self._leg('align', passage.align, self.align_tol)

    def _behind(self, robot):
        """The centreline of a passage a crossing left unfinished (where the map ended), behind
        the robot, while its footprint may still be in it: prepended to every plan, so the
        passage is found again and finished straight before anything may turn the robot."""
        passage = self.unfinished
        if passage is None or robot is None:
            return []
        u = (math.cos(passage.heading), math.sin(passage.heading))
        along = lambda p: (p[0] - robot[0]) * u[0] + (p[1] - robot[1]) * u[1]
        half_length = max(abs(x) for x, _ in self.footprint)
        if -along(passage.exit) > half_length + self.limits.margin_m or \
                min(math.dist(p, robot[:2]) for p in passage.centreline) > 2.0:
            self.unfinished = None              # clear of it, or gone elsewhere
            return []
        return [p for p in passage.centreline if along(p) < 0]

    # Legs.

    def _leg(self, phase, pose, tolerance):
        crossing = self.crossing
        crossing.update(phase=phase, leg_pose=pose)

        def tolerance_set(ok):
            with self.host.lock:
                if crossing is not self.crossing or crossing['phase'] != phase:
                    return
                if not ok:
                    return self._fail('goal checker tolerance not applied', blocked=False)
                sent = self.host.can_send() and self.host.send_leg(pose, NO_RECOVERY_BT)
                if not sent:
                    return self._fail('exploration paused or Nav2 unavailable', blocked=False)
                robot = self.robot_pose()
                crossing.update(window=(time.monotonic(), robot, None), best=None)
        self._set_tolerance(tolerance, tolerance_set)

    def _send_final(self, note):
        crossing = self.crossing

        def restored(ok):
            with self.host.lock:
                if crossing is not self.crossing:
                    return
                self.crossing = None
                self._report(crossing, note or ('no narrow passage' if crossing.get('passage') is None
                                                else 'crossed'))
                self.host.final(crossing, self._start_xy())
        if crossing.get('passage') is None and crossing['attempts'] == 0 and not crossing.get('tightened'):
            restored(True)          # the host's checker was never changed
        else:
            self._set_tolerance(self._base_tolerance(), restored)

    def _base_tolerance(self):
        """The goal checker the host's own goal runs with (the explorer's shared one, or the
        tolerance the mission set for its goal)."""
        return tuple(getattr(self.host, 'tolerance', None) or self.shared_tol)

    def _start_xy(self):
        robot = self.robot_pose()
        return None if robot is None else robot[:2]

    def _set_tolerance(self, tolerance, then):
        if tolerance != self._base_tolerance() and self.crossing is not None:
            self.crossing['tightened'] = True
        if not self.param_client.service_is_ready():
            then(False)
            return
        request = SetParameters.Request()
        request.parameters = [Parameter(name=f'{self.checker}.{name}', value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))
            for name, value in zip(('xy_goal_tolerance', 'yaw_goal_tolerance'), tolerance)]

        def done(future):
            try:
                ok = all(r.successful for r in future.result().results)
            except Exception:
                ok = False
            then(ok)
        self.param_client.call_async(request).add_done_callback(done)

    def on_leg_result(self, status):
        """A passage leg (or the retreat) reached a terminal status; under the guard lock."""
        c = self.crossing
        if c is None:
            return
        phase = c['phase']
        if self.host.paused() and phase != 'stall_cancel':
            # The mission took Nav2 (a G1 confirmation): not a failure of the passage.
            return self.abandon('exploration paused')
        if phase == 'stall_cancel':
            c.update(phase='settle', deadline=time.monotonic() + self.settle_s)
            self.motion.reset()
            return
        if status != GoalStatus.STATUS_SUCCEEDED:
            if phase == 'retreat':
                return self._fail(f'retreat ended with status {status}', blocked=True)
            if phase == 'cross':
                return self._fail(f'crossing ended with status {status}', blocked=True)
            return self._fail(f'{phase} leg ended with status {status}', blocked=False)
        if phase == 'align':
            if c['passage'].mode == 'approach':
                c['notes'].append('at the alignment pose; looking again')
                return self._replan(c)
            heading = c['passage'].heading
            robot = self.robot_pose()
            if robot is None or heading_error(robot[2], heading) > self.max_aligned:
                return self._fail('not aligned with the passage after the alignment leg', blocked=False)
            return self._cross()
        if phase == 'cross':
            self._speed(0.0)
            # A fresh plan from here: the rest of the way may hold another passage, or more of
            # this one now that the LiDAR sees past where the map ended.
            c['notes'].append('crossed as far as mapped' if c['passage'].partial else 'crossed')
            if c['passage'].partial:
                self.unfinished = c['passage']
            return self._replan(c)
        if phase == 'retreat':
            if c.get('then') == 'replan':
                c['then'] = None
                return self._replan(c)
            return self._leg('realign', c['passage'].align, self.align_tol)
        if phase == 'realign':
            # One retry, on a fresh plan from here: the passage is judged again.
            c['attempts'] += 1
            c['retrying'] = True
            return self._replan(c)

    def _replan(self, c):
        c.update(phase='replanning', deadline=time.monotonic() + self.path_timeout)
        goal = ComputePathToPose.Goal()
        goal.goal = self._pose(c['target'][0], c['target'][1], 0.0)
        future = self.path_client.send_goal_async(goal)
        future.add_done_callback(lambda f, cc=c: self._on_path_goal(f, cc))

    def on_feedback(self, distance):
        if self.crossing is not None:
            self.crossing['distance'] = distance

    # Stall detection and recovery; polled by the explorer's timer under the guard lock.

    def poll(self):
        c = self.crossing
        if c is None:
            return
        now = time.monotonic()
        if c['phase'] in ('planning', 'replanning') and now > c['deadline']:
            return self._fail('no fresh plan for the retry', blocked=True) if c.get('retrying') \
                else self._send_final('path request timed out; goal sent unchanged')
        if c['phase'] == 'cross' and c.get('window'):
            start_s, start_pose, _ = c['window']
            robot = self.robot_pose()
            distance = c.get('distance')
            if robot is None or start_pose is None:
                return
            # Only a remaining distance that keeps falling restarts the progress window.
            if distance is not None and (c.get('best') is None or distance < c['best'] - self.stall_progress):
                c['best'] = distance
                c['best_s'] = now
            moved = math.hypot(robot[0] - start_pose[0], robot[1] - start_pose[1])
            turned = abs(normalize_angle(robot[2] - start_pose[2]))
            if moved > self.stall_motion or turned > 2 * self.stall_motion:
                c['window'] = (now, robot, None)                # moving: a fresh window
                return
            if now - start_s >= self.stall_s and now - c.get('best_s', start_s) >= self.stall_s:
                return self._stop_crossing(f'stalled: moved {moved:.3f} m in {now - start_s:.0f} s',
                                           'second crossing attempt stalled')
            return
        if c['phase'] == 'settle':
            if self.motion.ready(self.node.get_clock().now().nanoseconds, now):
                return self._retreat()
            if now >= c['deadline']:
                return self._fail(f'stop not confirmed: {self.motion.explain()}', blocked=True)

    def _stop_crossing(self, why, final):
        """Cancel the crossing leg; the recovery below follows once Nav2 has released it. A
        second stop ends the goal there, the passage marked blocked."""
        c = self.crossing
        c['notes'].append(why)
        self._speed(0.0)
        self.node.get_logger().warning(f'Narrow-passage crossing stopped: {why}; cancelling')
        if c['attempts'] >= 1:
            c['phase'] = 'stall_final'
            self.host.cancel()
            return self._fail(f'{final}: {why}', blocked=True, cancelled=True)
        c['phase'] = 'stall_cancel'
        self.host.cancel()

    # The crossing leg.

    def _cross(self):
        """From where the robot stopped (aligned, or already in the passage): check the route
        against both live scans, move it across to where they show the margin kept, and send
        exactly that route to Nav2's controller. Not entered when the scans do not allow it."""
        c, node = self.crossing, self.node
        passage = c['passage']
        # Where the robot actually stands and faces, from fresh localization.
        robot, grid = self.robot_pose(max_age_s=self.scan_age), self.host.grid()
        if robot is None or grid is None:
            return self._fail('fresh robot pose or costmap unavailable for the crossing', blocked=False)
        points = self.live_points(robot)
        if isinstance(points, str):
            return self._fail(f'crossing not started: {points}', blocked=False)
        c['phase'] = 'checking_cross'
        self.host.compute(
            lambda: live_crossing(crossing_route(passage, robot), points, grid, self.footprint, self.limits.margin_m),
            lambda result: self._apply_cross(c, robot, grid, *result))

    def _apply_cross(self, c, robot, grid, route, least, problem):
        node = self.node
        with self.host.lock:
            if c is not self.crossing or c['phase'] != 'checking_cross':
                return
            self._start_cross(c, robot, grid, route, least, problem)

    def _start_cross(self, c, robot, grid, route, least, problem):
        node, passage = self.node, c['passage']
        if problem is not None:
            passage.problem, passage.kind = problem, 'blocked'
            self._remember_refusal(c, passage, grid, robot)
            return self._fail(f'passage refused (blocked): {problem}', blocked=False)
        shift = math.hypot(route[-1][0] - passage.release[0], route[-1][1] - passage.release[1])
        c['notes'].append(f'live clearance {least:.3f} m, route moved {shift:.2f} m to the scans')
        c.update(phase='cross', leg_pose=route[-1], route=route, window=None, best=None)

        def tolerance_set(ok):
            with self.host.lock:
                if c is not self.crossing or c['phase'] != 'cross':
                    return
                if not ok:
                    return self._fail('goal checker tolerance not applied', blocked=False)
                if not self.host.can_send() or not self.follow_client.server_is_ready():
                    return self._fail('goal owner busy or Nav2 controller unavailable', blocked=False)
                goal = FollowPath.Goal()
                goal.path = Path()
                goal.path.header.frame_id = self.host.frame()
                goal.path.header.stamp = node.get_clock().now().to_msg()
                goal.path.poses = [self._pose(*pose) for pose in route]
                goal.controller_id = self.controller
                goal.goal_checker_id = self.checker
                goal.progress_checker_id = self.progress_checker
                self._speed(self.cross_speed)
                c.update(window=(time.monotonic(), robot, None), best=None)
                node.get_logger().info(
                    f'Crossing along the checked route ({len(route)} poses, live clearance {least:.3f} m, '
                    f'{self.cross_speed:.2f} m/s)')
                self.host.send_action(self.follow_client, goal)
        self._set_tolerance(self.cross_tol, tolerance_set)

    def _speed(self, limit):
        """Nav2's speed limit (m/s); 0 lifts it."""
        msg = SpeedLimit()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = float(limit)
        self.speed_publisher.publish(msg)

    def watch(self):
        """On every scan and odometry message during the crossing leg: the parking legs' LiDAR
        rule at the robot's actual pose (fresh scans, the margin over the stopping path at the
        current velocity, nothing on the rest of the route)."""
        c = self.crossing
        if c is None or c.get('phase') != 'cross' or not c.get('route'):
            return
        if not self.host.driving():
            return                      # the route is not driving yet
        now = time.monotonic()
        if now - self._watched_s < self.WATCH_PERIOD_S:
            return
        self._watched_s = now
        robot = self.robot_pose()
        points = self.base_points()
        twist = self.twist
        if robot is None:
            why = 'robot pose unavailable'
        elif isinstance(points, str):
            why = points
        elif twist is None or now - twist[3] > self.scan_age:
            why = 'odometry stale'
        else:
            result = clearance_reason(points[:2], self.footprint, twist[:3], points[2], robot, c['route'],
                                      (robot[0] + 1e6, robot[1]), 0.0,
                                      limits=ClearanceLimits(margin_m=self.limits.margin_m,
                                                             scan_max_age_s=self.scan_age))
            why = result.reason
            if why is not None and result.nearest_m is not None:
                why += f' (nearest return {result.nearest_m:.3f} m)'
        if why is None:
            return
        with self.host.lock:
            if c is self.crossing and c['phase'] == 'cross':
                self._stop_crossing(why, 'second crossing attempt stopped')

    def _retreat(self):
        c = self.crossing
        robot = self.robot_pose()
        costmap = self.host.grid()
        if robot is None or costmap is None:
            return self._fail('robot pose or costmap unavailable for the retreat', blocked=True)
        points = self.live_points(robot)
        if isinstance(points, str):
            return self._fail(points, blocked=True)
        passage = c['passage']
        if c.get('then') == 'replan':
            # Out of a passage it is not aligned with, along its own heading.
            target = passage.retreat
        else:
            target = passage.align
            if heading_error(robot[2], passage.release[2]) > self.max_aligned:
                return self._fail('not aligned: a straight retreat would not follow the passage', blocked=True)
        back = (target[0] - robot[0]) * -math.cos(robot[2]) + (target[1] - robot[1]) * -math.sin(robot[2])
        if back <= 0.0:
            return self._fail('the retreat pose is not behind the robot', blocked=True)
        goal = (robot[0] - back * math.cos(robot[2]), robot[1] - back * math.sin(robot[2]), robot[2])
        problem = retreat_problem(points, costmap, self.footprint, robot, goal, self.limits.margin_m)
        if problem is not None:
            return self._fail(f'retreat not safe: {problem}', blocked=True)
        if not self.host.can_send() or not self.backup_client.server_is_ready():
            return self._fail('goal owner busy or Nav2 back-up unavailable', blocked=True)
        request = BackUp.Goal()
        request.target.x = float(back)
        request.speed = float(self.retreat_speed)
        allowance = back / self.retreat_speed + 10.0
        request.time_allowance = Duration(sec=int(allowance), nanosec=0)
        c.update(phase='retreat')
        c['notes'].append(f'retreating {back:.2f} m at {self.retreat_speed:.2f} m/s')
        self.node.get_logger().info(f'Retreating {back:.2f} m straight back')
        self.host.send_action(self.backup_client, request)

    def abandon(self, why):
        """Exploration was paused (the mission takes Nav2): drop the crossing quietly. The goal
        checker is left as it is: the mission sets its own before each of its goals, and a late
        restore here could loosen the one it just set."""
        c, self.crossing = self.crossing, None
        if c is not None:
            if c.get('route'):
                self._speed(0.0)
            self._report(c, f'abandoned: {why}')
            self.host.abandoned()

    def _fail(self, why, *, blocked, cancelled=False):
        c, self.crossing = self.crossing, None
        if c is None:
            return
        if c.get('route'):
            self._speed(0.0)
        passage = c.get('passage')
        if blocked and passage is not None:
            self.blocked.append(passage.centreline[len(passage.centreline) // 2])
        self._report(c, ('passage blocked: ' if blocked else '') + why)
        self.node.get_logger().error(f'Narrow passage: {why}' + ('; stopped, passage marked blocked'
                                                               if blocked else ''))
        if c.get('tightened'):
            self._set_tolerance(self._base_tolerance(), lambda ok: None)
        self.host.failed(c, why, blocked)

    # Refusals: remembered until what they depended on changes.

    def _band(self, passage):
        ux, uy = math.cos(passage.heading), math.sin(passage.heading)
        xs = [passage.entry[0] - ux * self.BAND_ALONG_M, passage.exit[0] + ux * self.BAND_ALONG_M]
        ys = [passage.entry[1] - uy * self.BAND_ALONG_M, passage.exit[1] + uy * self.BAND_ALONG_M]
        return (min(xs) - self.BAND_ACROSS_M, min(ys) - self.BAND_ACROSS_M,
                max(xs) + self.BAND_ACROSS_M, max(ys) + self.BAND_ACROSS_M)

    @staticmethod
    def _cells(grid, box):
        """(map xy of the first cell's centre, lethal mask, unknown mask) of ``grid`` in ``box``."""
        r0, c0 = grid.cell_of(box[0], box[1])
        r1, c1 = grid.cell_of(box[2], box[3])
        h, w = grid.shape
        r0, c0, r1, c1 = max(r0, 0), max(c0, 0), min(r1, h - 1), min(c1, w - 1)
        sub = grid.data[r0:r1 + 1, c0:c1 + 1]
        corner = (grid.origin_x + (c0 + 0.5) * grid.resolution, grid.origin_y + (r0 + 0.5) * grid.resolution)
        return corner, sub >= 100, sub < 0

    @staticmethod
    def _differences(grid, cells):
        """(mask of lethal cells that appeared or went, count of cells newly mapped) since
        ``cells``, over the part still on the (rolling) costmap."""
        import numpy as np
        corner, lethal, unknown = cells
        changed = np.zeros(lethal.shape, bool)
        r0, c0 = grid.cell_of(*corner)
        h, w = grid.shape
        rr0, cc0 = max(r0, 0), max(c0, 0)
        rr1, cc1 = min(r0 + lethal.shape[0], h), min(c0 + lethal.shape[1], w)
        if rr1 <= rr0 or cc1 <= cc0:
            return changed, 0
        sub = grid.data[rr0:rr1, cc0:cc1]
        old = (slice(rr0 - r0, rr1 - r0), slice(cc0 - c0, cc1 - c0))
        changed[old] = (sub >= 100) != lethal[old]
        return changed, int((unknown[old] & (sub >= 0)).sum())

    def _reconsiderations(self, goal):
        for entry in self.reconsidered:
            if math.dist(entry[0], goal) <= self.REPEAT_RADIUS_M:
                return entry
        self.reconsidered.append([goal, 0])
        del self.reconsidered[:-self.REFUSALS_KEPT]
        return self.reconsidered[-1]

    def _remember_refusal(self, crossing, passage, grid, robot):
        self.refusals.append(dict(goal=tuple(crossing['target']), robot=robot, kind=passage.kind,
                                  why=passage.problem, cells=self._cells(grid, self._band(passage))))
        del self.refusals[:-self.REFUSALS_KEPT]

    def _change(self, record, robot, grid):
        """What changed since ``record`` was refused, or None."""
        was = record['robot']
        if robot is not None and was is not None and (
                math.dist(robot[:2], was[:2]) > self.MOVED_M
                or heading_error(robot[2], was[2]) > self.max_aligned):
            return 'the robot moved'
        if grid is None or self._reconsiderations(record['goal'])[1] >= self.MAP_RECONSIDERATIONS:
            return None
        changed, mapped = self._differences(grid, record['cells'])
        if record['kind'] == 'unknown' and mapped >= self.MAPPED_CHANGE_CELLS:
            return f'{mapped} cells newly mapped along the passage'
        if changed.sum() < self.LETHAL_CHANGE_CELLS:
            record['pending'] = None
            return None
        # Only cells that are still changed after PERSIST_S count: flicker flips back.
        now, pending = time.monotonic(), record.get('pending')
        if pending is None or not (pending[0] & changed).any():
            record['pending'] = (changed, now)
            return None
        lasting = pending[0] & changed
        if now - pending[1] < self.PERSIST_S or lasting.sum() < self.LETHAL_CHANGE_CELLS:
            return None
        return f'{int(lasting.sum())} lethal cells changed along the passage for {now - pending[1]:.0f} s'

    def refused(self, goal_xy):
        """Why a goal near ``goal_xy`` (map) was refused, while nothing that refusal depended
        on has changed; otherwise None, and a changed record is dropped so the goal is planned
        once more."""
        if not self.refusals:
            return None
        robot, grid = self.robot_pose(), self.host.grid()
        for record in list(self.refusals):
            if math.dist(record['goal'], goal_xy) > self.REPEAT_RADIUS_M:
                continue
            change = self._change(record, robot, grid)
            if change is None:
                return record['why']
            count = self._reconsiderations(record['goal'])
            count[1] = 0 if change == 'the robot moved' else count[1] + 1
            self.refusals.remove(record)
            self.node.get_logger().info(
                f'Narrow passage: reconsidering the goal near ({goal_xy[0]:.2f}, {goal_xy[1]:.2f}) '
                f'refused for "{record["why"]}": {change}')
        return None

    def _report(self, c, outcome):
        self.reports.append({'outcome': outcome, 'attempts': c['attempts'], 'notes': list(c['notes'])})
        if c.get('passage') is not None:
            self.node.get_logger().info(f'Narrow passage: {outcome}; ' + '; '.join(c['notes']))
