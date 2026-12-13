"""Elevated-obstacle source from the forward depth camera (development candidate, opt-in).

The 2D LiDARs see one plane each (0.2264 m); G1's forearms (0.85-0.95 m) and tabletop edges lie
above it. This node turns the camera's organized point cloud into a filtered cloud in the base frame
that the collision monitor and the local costmap can use as one more observation source:

* only points whose own-stamp camera->base transform is available (no latest-TF substitution); a
  cloud older than ``max_age_s`` is dropped, so a stale view is never re-published as current;
* floor removed (z below ``min_height_m``) and nothing above the robot (``max_height_m``);
* self returns removed: points inside the configured robot outline grown by ``self_margin_m``;
* range limited to ``max_range_m`` from the camera (depth error grows with range).

What it cannot do (and the evaluation must not claim): the camera looks forward (horizontal half
view 39.8 deg), so it does not cover the final parking leg, which the robot drives rear-first
(0/32 recorded final legs had any motion inside the view; protection/camera_motion_coverage.md).
"""
from __future__ import annotations

import numpy as np

from ridgeback_autonomy.mission.parking_planner import points_in_polygon


def grow_polygon(polygon, margin):
    """Outline moved outward by ``margin`` along each vertex's direction from the centroid (convex)."""
    p = np.asarray(polygon, float)
    c = p.mean(axis=0)
    d = p - c
    n = np.linalg.norm(d, axis=1, keepdims=True)
    return [tuple(v) for v in (p + d / np.where(n == 0, 1, n) * margin)]


def filter_points(points_base, camera_xy, footprint, *, min_height_m, max_height_m, self_margin_m,
                  max_range_m):
    """Rows of ``points_base`` (N,3, base frame, z above the floor) kept as obstacles."""
    pts = np.asarray(points_base, float).reshape(-1, 3)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    keep = (pts[:, 2] >= min_height_m) & (pts[:, 2] <= max_height_m)
    keep &= np.hypot(pts[:, 0] - camera_xy[0], pts[:, 1] - camera_xy[1]) <= max_range_m
    if keep.any():
        grown = grow_polygon(footprint, self_margin_m)
        inside = np.asarray(points_in_polygon(pts[keep, 0], pts[keep, 1], grown), bool)
        idx = np.flatnonzero(keep)
        keep[idx[inside]] = False
    return pts[keep]


def main(args=None):  # pragma: no cover - ROS node wrapper, exercised in the P-D pilot
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from tf2_ros import Buffer, TransformException, TransformListener

    from ridgeback_autonomy.mission.parking_geometry import load_nav2_footprint

    class DepthObstacleFilter(Node):
        def __init__(self):
            super().__init__('depth_obstacle_filter')
            p = self.declare_parameter
            self.base_frame = p('base_frame', 'base_link').value
            self.min_h = float(p('min_height_m', 0.05).value)
            self.max_h = float(p('max_height_m', 1.20).value)
            self.margin = float(p('self_margin_m', 0.05).value)
            self.max_range = float(p('max_range_m', 3.0).value)
            self.max_age = float(p('max_age_s', 0.3).value)
            self.footprint = load_nav2_footprint(str(p('nav2_params_path', '').value))
            self.tf = Buffer(); self.listener = TransformListener(self.tf, self, spin_thread=True)
            self.pub = self.create_publisher(PointCloud2, str(p('output_topic', 'sensors/camera_0/obstacle_points').value), 2)
            self.create_subscription(PointCloud2, str(p('input_topic', 'sensors/camera_0/points').value), self.on_cloud, 2)
            self.dropped = {'stale': 0, 'no_tf': 0}

        def on_cloud(self, msg):
            stamp = Time.from_msg(msg.header.stamp)
            if (self.get_clock().now() - stamp).nanoseconds * 1e-9 > self.max_age:
                self.dropped['stale'] += 1
                return
            try:
                t = self.tf.lookup_transform(self.base_frame, msg.header.frame_id, stamp)
            except TransformException:
                self.dropped['no_tf'] += 1
                return
            q, tr = t.transform.rotation, t.transform.translation
            R = np.array([[1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.w * q.z), 2 * (q.x * q.z + q.w * q.y)],
                          [2 * (q.x * q.y + q.w * q.z), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.w * q.x)],
                          [2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)]])
            xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
            base = xyz @ R.T + np.array([tr.x, tr.y, tr.z])
            kept = filter_points(base, (tr.x, tr.y), self.footprint, min_height_m=self.min_h,
                                 max_height_m=self.max_h, self_margin_m=self.margin, max_range_m=self.max_range)
            self.pub.publish(point_cloud2.create_cloud_xyz32(Header(stamp=msg.header.stamp, frame_id=self.base_frame),
                                                             kept.astype(np.float32)))

    rclpy.init(args=args)
    node = DepthObstacleFilter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':  # pragma: no cover
    main()
