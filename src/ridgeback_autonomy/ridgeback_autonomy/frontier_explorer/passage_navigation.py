"""Narrow-passage crossings for the explorer's goals: check it fits, align before it, cross at
that heading, and retreat and retry once if a crossing genuinely stalls.

Before an exploration goal is sent, Nav2's own planner gives the path; ``narrow_passage``
finds the first stretch of it too narrow to turn in. Without one the goal goes out as before.
With one that fits, the goal becomes three legs, each owned by the explorer's MissionGuard like
any frontier goal: the alignment pose (tight goal checker, the robot turning where it can),
the release pose beyond the passage at the same heading (Nav2's controller, holonomic, keeps
the heading and corrects sideways), then the original goal with the shared checker. Both
passage legs use a Nav2 behaviour tree without recoveries, so no spin or back-up runs inside
a passage. A passage that does not fit is refused like an unreachable goal.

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
from nav2_msgs.action import BackUp, ComputePathToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException

from ridgeback_autonomy.frontier_explorer.camera_coverage import map_view
from ridgeback_autonomy.frontier_explorer.narrow_passage import (
    PassageLimits, find_passage, heading_error, retreat_problem)
from ridgeback_autonomy.mission.motion_settlement import MotionSettlement
from ridgeback_autonomy.mission.parking_clearance import scan_points
from ridgeback_autonomy.mission.parking_geometry import (
    load_nav2_footprint, normalize_angle, parking_footprint)

NO_RECOVERY_BT = '/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_w_replanning_time.xml'


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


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
    )

    def __init__(self, node):
        self.node = node
        for name, value in self.PARAMETERS.items():
            node.declare_parameter(name, value)
        node.declare_parameter('narrow_passage_nav2_params_path', os.path.join(
            get_package_share_directory('ridgeback_autonomy'), 'config', 'nav2_params.yaml'))
        p = lambda n: node.get_parameter('narrow_passage_' + n).value
        self.enabled = bool(p('enabled'))
        self.limits = PassageLimits(margin_m=float(p('margin_m')))
        self.align_tol = tuple(map(float, p('align_tolerance')))
        self.cross_tol = tuple(map(float, p('cross_tolerance')))
        self.shared_tol = tuple(map(float, p('shared_tolerance')))
        self.checker = str(p('goal_checker'))
        self.stall_s = float(p('stall_window_s'))
        self.stall_motion = float(p('stall_motion_m'))
        self.stall_progress = float(p('stall_progress_m'))
        self.retreat_speed = float(p('retreat_speed'))
        self.max_aligned = float(p('max_aligned_rad'))
        self.scan_age = float(p('scan_max_age_s'))
        self.settle_s = float(p('settle_timeout_s'))
        self.path_timeout = float(p('path_timeout_s'))
        self.crossing = None          # the current goal's passage legs and recovery state
        self.blocked = []             # (x, y) of passages found blocked, never crossed again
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
        self.param_client = node.create_client(SetParameters, 'controller_server/set_parameters')
        node.create_subscription(Odometry, str(p('odometry_topic')), self.on_odometry, 10,
                                 callback_group=group)
        for topic in p('lidar_topics'):
            node.create_subscription(LaserScan, topic, lambda m, t=topic: self.on_scan(t, m), 10,
                                     callback_group=group)
        node.get_logger().info('Narrow-passage crossings enabled: align, cross, one retreat and retry')

    @property
    def active(self):
        return self.crossing is not None

    # Inputs.

    def on_odometry(self, msg):
        t = msg.twist.twist
        with self.node.mission_guard.lock:
            self.motion.observe((t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z),
                                Time.from_msg(msg.header.stamp).nanoseconds,
                                self.node.get_clock().now().nanoseconds, time.monotonic(),
                                frame_valid=msg.child_frame_id == self.node.robot_base_frame)

    def on_scan(self, topic, msg):
        self.scans[topic] = (msg, time.monotonic())

    def robot_pose(self):
        try:
            t = self.node.tf_buffer.lookup_transform(
                self.node.current_costmap_frame(), self.node.robot_base_frame, Time()).transform
        except TransformException:
            return None
        return t.translation.x, t.translation.y, _yaw(t.rotation)

    def live_points(self, robot):
        """Map (xs, ys) of both scans' returns, or why they cannot be used now."""
        import numpy as np
        xs, ys = [], []
        for topic in self.node.get_parameter('narrow_passage_lidar_topics').value:
            entry = self.scans.get(topic)
            if entry is None or time.monotonic() - entry[1] > self.scan_age:
                return f'lidar_stale: {topic}'
            scan = entry[0]
            try:
                t = self.node.tf_buffer.lookup_transform(self.node.robot_base_frame, scan.header.frame_id,
                                                         Time()).transform
            except TransformException:
                return f'lidar_frame_unavailable: {scan.header.frame_id}'
            bx, by = scan_points(scan, (t.translation.x, t.translation.y, _yaw(t.rotation)))
            c, s = math.cos(robot[2]), math.sin(robot[2])
            xs.append(robot[0] + c * bx - s * by)
            ys.append(robot[1] + s * bx + c * by)
        return np.concatenate(xs), np.concatenate(ys)

    # Starting a goal.

    def navigate(self, target, start):
        """Plan ``target`` (world xy) first; the explorer's goal stays ``current_goal`` while
        this runs. False when nothing could be started (the caller retries next tick)."""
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
        msg.header.frame_id = self.node.current_costmap_frame()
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
        with node.mission_guard.lock:
            if crossing is not self.crossing or crossing['phase'] not in ('planning', 'replanning'):
                return
            if problem is not None:
                # Unknown passages: the goal goes out as the explorer always sent it.
                return self._send_final(f'{problem}; goal sent unchanged')
            costmap = None if node.current_costmap is None else map_view(node.current_costmap)
            passage = None if costmap is None else find_passage(path, costmap, self.footprint, self.limits)
            if passage is None:
                return self._send_final(None)
            crossing['passage'] = passage
            centre = passage.centreline[len(passage.centreline) // 2]
            if any(math.dist(centre, b) < 0.5 for b in self.blocked):
                return self._fail('passage already found blocked', blocked=False)
            if passage.problem is not None:
                return self._fail(f'passage refused: {passage.problem}', blocked=False)
            crossing['notes'].append(
                f'passage {passage.width_m:.2f} m wide at ({centre[0]:.2f}, {centre[1]:.2f}), heading '
                f'{math.degrees(passage.heading):.0f} deg')
            node.get_logger().info(
                f'Narrow passage on the way: {passage.width_m:.2f} m wide at ({centre[0]:.2f}, '
                f'{centre[1]:.2f}); aligning at ({passage.align[0]:.2f}, {passage.align[1]:.2f}) heading '
                f'{math.degrees(passage.heading):.0f} deg, crossing to ({passage.release[0]:.2f}, '
                f'{passage.release[1]:.2f})')
            self._leg('align', passage.align, self.align_tol)

    # Legs.

    def _leg(self, phase, pose, tolerance):
        crossing = self.crossing
        crossing.update(phase=phase, leg_pose=pose)

        def tolerance_set(ok):
            with self.node.mission_guard.lock:
                if crossing is not self.crossing or crossing['phase'] != phase:
                    return
                if not ok:
                    return self._fail('goal checker tolerance not applied', blocked=False)
                sent = self.node.send_goal_to_nav2((pose[0], pose[1]), yaw=pose[2], behavior_tree=NO_RECOVERY_BT)
                if not sent:
                    return self._fail('exploration paused or Nav2 unavailable', blocked=False)
                robot = self.robot_pose()
                crossing.update(window=(time.monotonic(), robot, None), best=None)
        self._set_tolerance(tolerance, tolerance_set)

    def _send_final(self, note):
        crossing = self.crossing

        def restored(ok):
            with self.node.mission_guard.lock:
                if crossing is not self.crossing:
                    return
                self.crossing = None
                self._report(crossing, note or ('no narrow passage' if crossing.get('passage') is None
                                                else 'crossed'))
                if not self.node.send_goal_to_nav2(crossing['target'], self._start_xy()):
                    self.node.current_goal = None
        if crossing.get('passage') is None and crossing['attempts'] == 0 and not crossing.get('tightened'):
            restored(True)          # the shared checker was never changed
        else:
            self._set_tolerance(self.shared_tol, restored)

    def _start_xy(self):
        robot = self.robot_pose()
        return None if robot is None else robot[:2]

    def _set_tolerance(self, tolerance, then):
        if tolerance != self.shared_tol and self.crossing is not None:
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
        if self.node.mission_guard.paused and phase != 'stall_cancel':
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
            heading = c['passage'].heading
            robot = self.robot_pose()
            if robot is None or heading_error(robot[2], heading) > self.max_aligned:
                return self._fail('not aligned with the passage after the alignment leg', blocked=False)
            return self._leg('cross', c['passage'].release, self.cross_tol)
        if phase == 'cross':
            c['notes'].append('crossed')
            return self._send_final(None)
        if phase == 'retreat':
            return self._leg('realign', c['passage'].align, self.align_tol)
        if phase == 'realign':
            # One retry, on a fresh plan from here: the passage is judged again.
            c['attempts'] += 1
            c['phase'] = 'replanning'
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
            return self._send_final('path request timed out; goal sent unchanged') \
                if c['phase'] == 'planning' else self._fail('no fresh plan for the retry', blocked=True)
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
                c['notes'].append(f'stalled: moved {moved:.3f} m in {now - start_s:.0f} s')
                self.node.get_logger().warning(
                    f'Narrow-passage crossing stalled ({moved:.3f} m in {now - start_s:.0f} s); cancelling')
                if c['attempts'] >= 1:
                    c['phase'] = 'stall_final'
                    self.node.mission_guard.cancel()
                    return self._fail('second crossing attempt stalled', blocked=True, cancelled=True)
                c['phase'] = 'stall_cancel'
                self.node.mission_guard.cancel()
            return
        if c['phase'] == 'settle':
            if self.motion.ready(self.node.get_clock().now().nanoseconds, now):
                return self._retreat()
            if now >= c['deadline']:
                return self._fail(f'stop not confirmed: {self.motion.explain()}', blocked=True)

    def _retreat(self):
        c = self.crossing
        robot = self.robot_pose()
        costmap = None if self.node.current_costmap is None else map_view(self.node.current_costmap)
        if robot is None or costmap is None:
            return self._fail('robot pose or costmap unavailable for the retreat', blocked=True)
        points = self.live_points(robot)
        if isinstance(points, str):
            return self._fail(points, blocked=True)
        heading = c['passage'].heading
        if heading_error(robot[2], heading) > self.max_aligned:
            return self._fail('not aligned: a straight retreat would not follow the passage', blocked=True)
        align = c['passage'].align
        back = (align[0] - robot[0]) * -math.cos(robot[2]) + (align[1] - robot[1]) * -math.sin(robot[2])
        if back <= 0.0:
            return self._fail('the alignment pose is not behind the robot', blocked=True)
        goal = (robot[0] - back * math.cos(robot[2]), robot[1] - back * math.sin(robot[2]), robot[2])
        problem = retreat_problem(points, costmap, self.footprint, robot, goal, self.limits.margin_m)
        if problem is not None:
            return self._fail(f'retreat not safe: {problem}', blocked=True)
        guard = self.node.mission_guard
        if not guard.allowed() or guard.handle is not None or not self.backup_client.server_is_ready():
            return self._fail('exploration paused or Nav2 back-up unavailable', blocked=True)
        request = BackUp.Goal()
        request.target.x = float(back)
        request.speed = float(self.retreat_speed)
        allowance = back / self.retreat_speed + 10.0
        request.time_allowance = Duration(sec=int(allowance), nanosec=0)
        guard.goal_pending = True
        c.update(phase='retreat')
        c['notes'].append(f'retreating {back:.2f} m at {self.retreat_speed:.2f} m/s')
        self.node.get_logger().info(f'Retreating {back:.2f} m straight back to the alignment pose')
        future = self.backup_client.send_goal_async(request)
        future.add_done_callback(self.node._goal_response_callback)

    def abandon(self, why):
        """Exploration was paused (the mission takes Nav2): drop the crossing quietly. The goal
        checker is left as it is: the mission sets its own before each of its goals, and a late
        restore here could loosen the one it just set."""
        c, self.crossing = self.crossing, None
        if c is not None:
            self._report(c, f'abandoned: {why}')
            self.node.current_goal = None

    def _fail(self, why, *, blocked, cancelled=False):
        c, self.crossing = self.crossing, None
        if c is None:
            return
        passage = c.get('passage')
        if blocked and passage is not None:
            self.blocked.append(passage.centreline[len(passage.centreline) // 2])
        self._report(c, ('passage blocked: ' if blocked else '') + why)
        self.node.get_logger().error(f'Narrow passage: {why}' + ('; stopped, passage marked blocked'
                                                               if blocked else ''))
        if c.get('tightened'):
            self._set_tolerance(self.shared_tol, lambda ok: None)
        node = self.node
        if node.current_goal is not None:
            node._register_goal_failure(node.current_goal, why)
        node.current_goal = None
        node._retry_after_wall_time = time.time() + node._abort_retry_delay

    def _report(self, c, outcome):
        self.reports.append({'outcome': outcome, 'attempts': c['attempts'], 'notes': list(c['notes'])})
        if c.get('passage') is not None:
            self.node.get_logger().info(f'Narrow passage: {outcome}; ' + '; '.join(c['notes']))
