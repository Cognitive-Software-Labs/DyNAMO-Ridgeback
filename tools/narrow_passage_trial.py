#!/usr/bin/env python3
"""One controlled narrow-passage trial: the shared crossing (frontier_explorer/
passage_navigation.py, unchanged) drives one goal through Nav2 from wherever the robot stands,
with a minimal host that owns its own goals, while the robot's actual footprint is measured
against both live scans.

Nothing else may command the robot (start the stack with autonomous_motion_enabled:=false).
Writes OUT/trial.csv (10 Hz: time, map pose, speed, phase, live clearance of the actual
footprint to the nearest return) and OUT/trial.json (the crossing's notes and outcome).

    python3 tools/narrow_passage_trial.py OUT X Y YAW [--timeout S] \
        --ros-args -r __ns:=/r100_0001 -r /tf:=tf -r /tf_static:=tf_static
"""
import argparse
import csv
import json
import math
import os
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import Buffer, TransformListener

from ridgeback_autonomy.frontier_explorer.camera_coverage import map_view
from ridgeback_autonomy.frontier_explorer.passage_navigation import PassageNavigator
from ridgeback_autonomy.mission.parking_geometry import rotated_footprint_vertices
from ridgeback_autonomy.mission.parking_planner import points_to_polygon_distance


class TrialHost:
    def __init__(self, node):
        self.node, self.lock, self.handle, self.pending = node, threading.RLock(), None, False
        self.costmap, self._view = None, (None, None)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.outcome = None

    def frame(self):
        return 'map'

    def base_frame(self):
        return 'base_link'

    def paused(self):
        return False

    def can_send(self):
        return self.handle is None and not self.pending and self.outcome is None

    def driving(self):
        return self.handle is not None or self.pending

    def grid(self):
        if self.costmap is None:
            return None
        if self._view[0] is not self.costmap:
            self._view = (self.costmap, map_view(self.costmap))
        return self._view[1]

    def _send(self, client, goal, label):
        self.pending = True
        self.node.get_logger().info(f'trial leg: {label}')
        client.send_goal_async(goal).add_done_callback(self._accepted)
        return True

    def _accepted(self, future):
        with self.lock:
            self.pending = False
            handle = future.result()
            if not handle.accepted:
                return self.node.nav.on_leg_result(GoalStatus.STATUS_ABORTED)
            self.handle = handle
            handle.get_result_async().add_done_callback(self._result)

    def _result(self, future):
        with self.lock:
            self.handle = None
            status = future.result().status
            if self.node.final_sent:
                self.outcome = f'goal status {status}'
                return
            self.node.nav.on_leg_result(status)

    def send_leg(self, pose, behavior_tree):
        goal = NavigateToPose.Goal()
        goal.pose = self.node.nav._pose(*pose)
        goal.behavior_tree = behavior_tree
        return self._send(self.node.navigate, goal, f'NavigateToPose ({pose[0]:.2f}, {pose[1]:.2f}) no-recovery tree')

    def send_action(self, client, goal):
        return self._send(client, goal, type(goal).__name__)

    def cancel(self):
        if self.handle is not None:
            self.handle.cancel_goal_async()

    def compute(self, work, then):
        self.pool.submit(lambda: then(work()))

    def final(self, crossing, start_xy):
        self.node.final_sent = True
        goal = NavigateToPose.Goal()
        goal.pose = self.node.nav._pose(*self.node.target)
        self._send(self.node.navigate, goal, 'the goal itself (default tree)')

    def abandoned(self):
        self.outcome = 'abandoned'

    def failed(self, crossing, why, blocked):
        self.outcome = f'failed: {why}'


class Trial(Node):
    def __init__(self, out, target):
        super().__init__('narrow_passage_trial', parameter_overrides=[
            Parameter('use_sim_time', value=True), Parameter('narrow_passage_enabled', value=True)])
        self.out, self.target, self.final_sent = out, target, False
        self.tf_buffer = Buffer()
        TransformListener(self.tf_buffer, self)
        self.navigate = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.host = TrialHost(self)
        self.nav = PassageNavigator(self, self.host)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap', self._costmap, qos)
        self.rows, self.started, self.route = [], None, None
        self.create_timer(0.1, self._tick)

    def _costmap(self, msg):
        self.host.costmap = msg

    def _tick(self):
        with self.host.lock:
            if self.nav.active:
                self.nav.poll()
            if self.started is None:
                if self.host.costmap is None or self.nav.robot_pose() is None \
                        or not self.nav.path_client.server_is_ready():
                    return
                self.started = time.monotonic()
                self.get_logger().info(f'trial start at {self.nav.robot_pose()}')
                self.nav.navigate(self.target[:2], None)
            robot, points = self.nav.robot_pose(), self.nav.base_points()
            clearance = None
            if not isinstance(points, str):
                d = points_to_polygon_distance(points[0], points[1], rotated_footprint_vertices(self.nav.footprint, 0, 0, 0))
                clearance = float(d.min()) if d.size else None
            twist = self.nav.twist
            c = self.nav.crossing
            if c and c.get('route') and self.route is None:
                self.route = [list(map(float, p)) for p in c['route']]     # the checked crossing
            self.rows.append([round(time.monotonic() - self.started, 2), *(robot or (None, None, None)),
                              None if twist is None else round(math.hypot(twist[0], twist[1]), 3),
                              None if twist is None else round(twist[2], 3),
                              (c or {}).get('phase', 'final' if self.final_sent else '-'), clearance])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('out')
    parser.add_argument('x', type=float)
    parser.add_argument('y', type=float)
    parser.add_argument('yaw', type=float)
    parser.add_argument('--timeout', type=float, default=240.0)
    args, ros_args = parser.parse_known_args()
    os.makedirs(args.out, exist_ok=True)
    rclpy.init(args=['narrow_passage_trial', *ros_args])
    node = Trial(args.out, (args.x, args.y, args.yaw))
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    end = time.monotonic() + args.timeout
    while rclpy.ok() and time.monotonic() < end and node.host.outcome is None:
        executor.spin_once(timeout_sec=0.1)
    with open(os.path.join(args.out, 'trial.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'x', 'y', 'yaw', 'speed_mps', 'wz', 'phase', 'live_clearance_m'])
        w.writerows(node.rows)
    summary = {'target': node.target, 'outcome': node.host.outcome or 'timeout', 'reports': node.nav.reports,
               'checked_route': node.route}
    json.dump(summary, open(os.path.join(args.out, 'trial.json'), 'w'), indent=2, default=str)
    print(json.dumps(summary, indent=2, default=str))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
