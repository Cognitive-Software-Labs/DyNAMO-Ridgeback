#!/usr/bin/env python3
"""Live check of the Nav2 costmaps with the RoboCup overhead-obstacle map, robot stationary.

Captures the global and local costmaps, SLAM's map, the overhead map, both scans and TF, three
times: as running, after Nav2's clear-entire-costmap services, and after the keepout mask is
published again (a late mask). Each capture is judged against:

  walls      SLAM's occupied cells are lethal in the global costmap
  lidar      both scans' returns within the obstacle range are lethal in both costmaps
  overhead   the overhead map's marked cells are lethal (global; local inside its window)
  unknown    SLAM-unknown cells away from the robot and outside the mask stay unknown (global)
  footprint  no lethal cell under the robot's footprint (global and local)
  alignment  SLAM's walls lie on the world's ground-truth walls (map = world at the spawn)
  doorway    Nav2's route to OUT's goal has its narrow passage found and fitting

Writes OUT/costmap_check.json; exit status 0 only when every check passes in every capture.
Reads only, except the two clear services and re-activating the keepout mask server.

    python3 tools/costmap_check_live.py OUT GOAL_X GOAL_Y --ros-args -r __ns:=/r100_0001 \\
        -r /tf:=tf -r /tf_static:=tf_static
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time

import numpy as np
import rclpy
import yaml
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.msg import Transition
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import PoseStamped

from ridgeback_autonomy.frontier_explorer import narrow_passage as npg
from ridgeback_autonomy.frontier_explorer.camera_coverage import map_view
from ridgeback_autonomy.mission.parking_clearance import scan_points
from ridgeback_autonomy.mission.parking_geometry import load_nav2_footprint, parking_footprint, rotated_footprint_vertices
from ridgeback_autonomy.mission.parking_planner import points_in_polygon

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FOOTPRINT = parking_footprint(load_nav2_footprint(os.path.join(ROOT, 'src/ridgeback_autonomy/config/nav2_params.yaml')))
GT_MAP = os.path.join(ROOT, 'src/ridgeback_autonomy/sim/ground_truth_maps/robocup_hcc_arena.yaml')
LIDARS = ('sensors/lidar2d_0/scan', 'sensors/lidar2d_1/scan')


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def load_pgm_map(path):
    meta = yaml.safe_load(open(path))
    raw = open(os.path.join(os.path.dirname(path), meta['image']), 'rb').read().split(b'\n', 3)
    w, h = map(int, raw[1].split())
    img = np.frombuffer(raw[3][:w * h], np.uint8).reshape(h, w)[::-1]
    occ = (255 - img.astype(float)) / 255.0
    return np.where(occ > meta['occupied_thresh'], 100, np.where(occ < meta['free_thresh'], 0, -1)), meta


class Check(Node):
    def __init__(self):
        super().__init__('costmap_check_live', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.msgs = {}
        for topic in ('global_costmap/costmap', 'local_costmap/costmap', 'map', 'overhead_obstacles'):
            self.create_subscription(OccupancyGrid, topic, lambda m, t=topic: self.msgs.__setitem__(t, m), latched)
        for topic in LIDARS:
            self.create_subscription(LaserScan, topic, lambda m, t=topic: self.msgs.__setitem__(t, m), qos_profile_sensor_data)
        self.path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

    def wait(self, seconds, need=()):
        end = time.monotonic() + seconds
        while time.monotonic() < end or any(n not in self.msgs for n in need):
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() > end + 60:
                raise RuntimeError(f'missing {[n for n in need if n not in self.msgs]}')

    def call(self, client, request):
        client.wait_for_service(timeout_sec=10)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10)
        return future.result()

    def transform(self, target, source):
        t = self.tf.lookup_transform(target, source, Time()).transform
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    def path(self, goal_xy):
        self.path_client.wait_for_server(timeout_sec=10)
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = 'map'
        goal.goal.pose.position.x, goal.goal.pose.position.y = goal_xy
        goal.goal.pose.orientation.w = 1.0
        future = self.path_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10)
        result = future.result().get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=10)
        return [(p.pose.position.x, p.pose.position.y) for p in result.result().result.path.poses]


def cells_value(grid, xs, ys):
    """Costmap values at map points (None outside)."""
    r, c = grid.cell_of(np.asarray(xs), np.asarray(ys))
    h, w = grid.shape
    inside = (r >= 0) & (r < h) & (c >= 0) & (c < w)
    out = np.full(np.asarray(xs).shape, -2, int)
    out[inside] = grid.data[r[inside], c[inside]]
    return out, inside


def lethal_near(grid, xs, ys, cells=1):
    """Whether a lethal cell lies within ``cells`` of each point (a return on a cell border)."""
    r, c = grid.cell_of(np.asarray(xs), np.asarray(ys))
    h, w = grid.shape
    hit = np.zeros(np.asarray(xs).shape, bool)
    for dr in range(-cells, cells + 1):
        for dc in range(-cells, cells + 1):
            rr, cc = r + dr, c + dc
            ok = (rr >= 0) & (rr < h) & (cc >= 0) & (cc < w)
            hit[ok] |= grid.data[rr[ok], cc[ok]] >= 99
    return hit


def judge(node, label, goal_xy, gt):
    m = node.msgs
    glob, loc = map_view(m['global_costmap/costmap']), map_view(m['local_costmap/costmap'])
    slam, mask = map_view(m['map']), map_view(m['overhead_obstacles'])
    robot = node.transform('map', 'base_link')
    map_odom = node.transform('map', 'odom')
    out = {'robot_map': [round(v, 3) for v in robot], 'map_to_odom': [round(v, 4) for v in map_odom]}

    def to_odom(x, y):
        tx, ty, th = map_odom
        c, s = math.cos(-th), math.sin(-th)
        return c * (x - tx) - s * (y - ty), s * (x - tx) + c * (y - ty)

    # walls: SLAM occupied -> global lethal
    rows, cols = np.nonzero(slam.data >= 65)
    wx = slam.origin_x + (cols + .5) * slam.resolution
    wy = slam.origin_y + (rows + .5) * slam.resolution
    v, inside = cells_value(glob, wx, wy)
    out['walls'] = {'slam_occupied': int(rows.size), 'lethal_in_global': float((v[inside] >= 99).mean())}
    # lidar: returns within the obstacle range -> lethal in both costmaps
    lid = {}
    for topic in LIDARS:
        scan = m[topic]
        laser = node.transform('base_link', scan.header.frame_id)
        bx, by = scan_points(scan, laser)
        near = np.hypot(bx, by) <= 2.4
        bx, by = bx[near], by[near]
        c, s = math.cos(robot[2]), math.sin(robot[2])
        mx, my = robot[0] + c * bx - s * by, robot[1] + s * bx + c * by
        ox, oy = to_odom(mx, my)
        lid[topic] = {'returns': int(bx.size), 'lethal_global': float(lethal_near(glob, mx, my).mean()) if bx.size else None,
                      'lethal_local': float(lethal_near(loc, ox, oy).mean()) if bx.size else None}
    out['lidar'] = lid
    # overhead: marked cells -> global lethal; local lethal inside its window
    rows, cols = np.nonzero(mask.data >= 100)
    mx = mask.origin_x + (cols + .5) * mask.resolution
    my = mask.origin_y + (rows + .5) * mask.resolution
    v, inside = cells_value(glob, mx, my)
    sv, sin = cells_value(slam, mx, my)
    unknown_floor = sin & (sv < 0)
    ox, oy = to_odom(mx, my)
    lv, linside = cells_value(loc, ox, oy)
    out['overhead'] = {'marked': int(rows.size), 'lethal_in_global': float((v[inside] >= 99).mean()),
                       'over_unknown_slam_cells': int((unknown_floor & inside).sum()),
                       'lethal_over_unknown': float((v[unknown_floor & inside] >= 99).mean()) if (unknown_floor & inside).any() else None,
                       'in_local_window': int(linside.sum()),
                       'lethal_in_local': float((lv[linside] >= 99).mean()) if linside.any() else None}
    # unknown: SLAM-unknown, unmasked cells more than 3.5 m from the robot stay unknown
    rows, cols = np.mgrid[0:glob.shape[0], 0:glob.shape[1]]
    gx = glob.origin_x + (cols + .5) * glob.resolution
    gy = glob.origin_y + (rows + .5) * glob.resolution
    sv, sin = cells_value(slam, gx, gy)
    mv, min_ = cells_value(mask, gx, gy)
    far = np.hypot(gx - robot[0], gy - robot[1]) > 3.5
    candidate = far & ((~sin) | (sv < 0)) & ~(min_ & (mv >= 100))
    out['unknown'] = {'cells': int(candidate.sum()), 'still_unknown': float((glob.data[candidate] < 0).mean())}
    # footprint: nothing lethal under the robot in either costmap
    poly = rotated_footprint_vertices(FOOTPRINT, *robot)
    under = points_in_polygon(gx.ravel(), gy.ravel(), poly).reshape(gx.shape)
    lrows, lcols = np.mgrid[0:loc.shape[0], 0:loc.shape[1]]
    lx = loc.origin_x + (lcols + .5) * loc.resolution
    ly = loc.origin_y + (lrows + .5) * loc.resolution
    odom_robot = node.transform('odom', 'base_link')
    lunder = points_in_polygon(lx.ravel(), ly.ravel(), rotated_footprint_vertices(FOOTPRINT, *odom_robot)).reshape(lx.shape)
    out['footprint'] = {'global_max': int(glob.data[under].max()), 'local_max': int(loc.data[lunder].max())}
    # alignment: SLAM occupied cells within 0.10 m of the ground-truth walls
    gtd, gtm = gt
    gtr, gtc = np.nonzero(gtd >= 100)
    from scipy import ndimage
    dist = ndimage.distance_transform_edt(gtd < 100) * gtm['resolution']
    rows, cols = np.nonzero(slam.data >= 65)
    wx = slam.origin_x + (cols + .5) * slam.resolution
    wy = slam.origin_y + (rows + .5) * slam.resolution
    c = np.floor((wx - gtm['origin'][0]) / gtm['resolution']).astype(int)
    r = np.floor((wy - gtm['origin'][1]) / gtm['resolution']).astype(int)
    ok = (r >= 0) & (r < dist.shape[0]) & (c >= 0) & (c < dist.shape[1])
    out['alignment'] = {'slam_walls_within_0.10m_of_truth': float((dist[r[ok], c[ok]] <= 0.10).mean())}
    # doorway: Nav2's route to the goal, its first narrow passage
    path = node.path(goal_xy)
    passage = npg.find_passage(path, glob, FOOTPRINT, robot=robot) if len(path) > 1 else None
    out['doorway'] = {'route_points': len(path), 'passage': None if passage is None else {
        'chord_m': round(passage.width_m, 3), 'mode': passage.mode, 'problem': passage.problem,
        'swept_clearance_m': round(passage.clearance_m, 3),
        'centre': [round(v, 2) for v in passage.centreline[len(passage.centreline) // 2]]}}
    checks = {
        'walls': out['walls']['lethal_in_global'] >= 0.98,
        'lidar': all(v['lethal_global'] is None or (v['lethal_global'] >= 0.95 and v['lethal_local'] >= 0.95)
                     for v in lid.values()),
        'overhead': out['overhead']['lethal_in_global'] >= 0.999 and (out['overhead']['lethal_in_local'] in (None,)
                                                                       or out['overhead']['lethal_in_local'] >= 0.999),
        'unknown': out['unknown']['still_unknown'] >= 0.99,
        'footprint': out['footprint']['global_max'] < 99 and out['footprint']['local_max'] < 99,
        'alignment': out['alignment']['slam_walls_within_0.10m_of_truth'] >= 0.90,
        'doorway': passage is not None and passage.problem is None,
    }
    out['checks'] = checks
    print(f'== {label}: ' + ', '.join(f'{k} {"PASS" if v else "FAIL"}' for k, v in checks.items()), flush=True)
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('out')
    parser.add_argument('goal_x', type=float)
    parser.add_argument('goal_y', type=float)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=['costmap_check_live', *ros_args])
    node = Check()
    gt = load_pgm_map(GT_MAP)
    need = ('global_costmap/costmap', 'local_costmap/costmap', 'map', 'overhead_obstacles', *LIDARS)
    node.wait(10.0, need)
    results = {'as_running': judge(node, 'as running', (args.goal_x, args.goal_y), gt)}
    for name in ('global_costmap/clear_entirely_global_costmap', 'local_costmap/clear_entirely_local_costmap'):
        node.call(node.create_client(ClearEntireCostmap, name), ClearEntireCostmap.Request())
    node.msgs.pop('global_costmap/costmap'); node.msgs.pop('local_costmap/costmap')
    node.wait(6.0, need)
    results['after_clearing'] = judge(node, 'after clearing', (args.goal_x, args.goal_y), gt)
    client = node.create_client(ChangeState, 'overhead_keepout_mask_server/change_state')
    for transition in (Transition.TRANSITION_DEACTIVATE, Transition.TRANSITION_ACTIVATE):
        node.call(client, ChangeState.Request(transition=Transition(id=transition)))
    node.msgs.pop('global_costmap/costmap'); node.msgs.pop('local_costmap/costmap')
    node.wait(6.0, need)
    results['after_late_mask'] = judge(node, 'after the mask is published again', (args.goal_x, args.goal_y), gt)
    os.makedirs(args.out, exist_ok=True)
    json.dump(results, open(os.path.join(args.out, 'costmap_check.json'), 'w'), indent=2)
    ok = all(all(r['checks'].values()) for r in results.values())
    print('ALL PASS' if ok else 'SOME CHECK FAILED', flush=True)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
