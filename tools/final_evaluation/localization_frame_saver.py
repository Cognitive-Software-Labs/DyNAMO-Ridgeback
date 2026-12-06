#!/usr/bin/env python3
"""Save the depth frames seen while the mission localizes G1, for offline localization analysis.

Recording full-rate depth in the bag would cost gigabytes per run, so this separate,
read-only subscriber stores depth frames only while the mission state is LOCALIZE_G1, in the
format of the 2026-11-19 depth_localizations files: one .npz per frame with depth_mm (uint16),
intrinsics (fx, fy, cx, cy), image_size, frame_id, stamp_ns (image header, simulation time),
translation and rotation_xyzw of the camera optical frame in the map frame at that stamp
(TF lookup; absent when unavailable, never guessed), the mission state and a localization
counter. It publishes nothing and the mission never reads its output.

Usage: localization_frame_saver.py OUT_DIR [--namespace r100_0001] [--max-frames 400]
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys

import numpy as np


def depth_to_mm(encoding, data, height, width):
    """Depth image bytes -> uint16 millimetres (pure; unit-tested)."""
    if encoding in ('16UC1', 'mono16'):
        return np.frombuffer(bytes(data), dtype=np.uint16).reshape(height, width).copy()
    if encoding == '32FC1':
        m = np.frombuffer(bytes(data), dtype=np.float32).reshape(height, width)
        mm = np.where(np.isfinite(m), np.clip(m * 1000.0, 0, 65535), 0)
        return mm.astype(np.uint16)
    raise ValueError(f'unsupported depth encoding {encoding}')


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--namespace', default='r100_0001')
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--max-frames', type=int, default=400)
    args = ap.parse_args(argv)
    import rclpy
    from rclpy.duration import Duration
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String
    import tf2_ros
    os.makedirs(args.out, exist_ok=True)
    rclpy.init()
    from rclpy.parameter import Parameter
    node = rclpy.create_node('final_eval_localization_frames', namespace=args.namespace,
                             parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    buffer = tf2_ros.Buffer(cache_time=Duration(seconds=60.0))
    # Namespaced TF (the stack remaps /tf -> tf): fill the buffer from the namespace's topics.
    from tf2_msgs.msg import TFMessage
    static_qos = QoSProfile(depth=100)
    static_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    node.create_subscription(TFMessage, 'tf', lambda m: [buffer.set_transform(t, 'eval') for t in m.transforms], 100)
    node.create_subscription(TFMessage, 'tf_static',
                             lambda m: [buffer.set_transform_static(t, 'eval') for t in m.transforms], static_qos)
    st = {'state': None, 'info': None, 'saved': 0, 'localization': 0}

    def on_state(msg):
        try:
            state = json.loads(msg.data).get('state')
        except Exception:
            return
        if state == 'LOCALIZE_G1' and st['state'] != 'LOCALIZE_G1':
            st['localization'] += 1
        st['state'] = state

    def on_info(msg):
        st['info'] = (msg.k[0], msg.k[4], msg.k[2], msg.k[5], msg.width, msg.height)

    def on_depth(msg):
        if st['state'] != 'LOCALIZE_G1' or st['info'] is None or st['saved'] >= args.max_frames:
            return
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        extra = {}
        try:
            t = buffer.lookup_transform(args.map_frame, msg.header.frame_id, Time(nanoseconds=stamp_ns),
                                        timeout=Duration(seconds=0.0)).transform
            extra = {'translation': np.array([t.translation.x, t.translation.y, t.translation.z]),
                     'rotation_xyzw': np.array([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])}
        except Exception as exc:   # stored without a pose: never guessed
            extra = {'tf_error': np.array(str(exc))}
        try:
            depth = depth_to_mm(msg.encoding, msg.data, msg.height, msg.width)
        except ValueError:
            return
        fx, fy, cx, cy, w, h = st['info']
        np.savez_compressed(os.path.join(args.out, f"loc{st['localization']:02d}_{stamp_ns}.npz"),
                            depth_mm=depth, intrinsics=np.array([fx, fy, cx, cy]), image_size=np.array([w, h]),
                            frame_id=np.array(msg.header.frame_id), stamp_ns=np.array(stamp_ns),
                            map_frame=np.array(args.map_frame), state=np.array(st['state']), **extra)
        st['saved'] += 1

    qos = QoSProfile(depth=1)
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    node.create_subscription(String, 'parking_mission/state', on_state, qos)
    node.create_subscription(CameraInfo, 'sensors/camera_0/color/camera_info', on_info, qos_profile_sensor_data)
    node.create_subscription(Image, 'sensors/camera_0/depth/image', on_depth, qos_profile_sensor_data)
    stop = {'v': False}
    signal.signal(signal.SIGTERM, lambda *_: stop.update(v=True))
    while not stop['v']:
        rclpy.spin_once(node, timeout_sec=0.2)
    print(f"localization_frame_saver: {st['saved']} frames in {st['localization']} localizations", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
