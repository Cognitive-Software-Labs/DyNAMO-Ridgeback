#!/usr/bin/env python3
"""Stage 1 of the evaluator: convert one run's bag into plain files (read only toward the bag).

    extract_run.py BAG_DIR OUT_DIR

OUT_DIR must be outside any existing recording (it is created, never overwritten). Each
row keeps the bag's receive time (host clock, recv_wall_ns) and, where the message has one,
its header stamp (stamp_ns, simulation time with use_sim_time). Topics missing from the
bag simply produce no file; extract_summary.json lists what was found.

Files: clock.csv, tf.csv, tf_static.csv, odom_raw.csv, odom_filtered.csv, cmd_nav.csv,
cmd_smoothed.csv, cmd_final.csv, collision_monitor_state.csv, state.jsonl, diagnostics.jsonl,
isaac_truth.csv, maps/<stamp_ns>.npz, planning_grids/<md5_int8>.npz, plan_count.csv.
"""
from __future__ import annotations

import csv
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

NS = '/r100_0001'
TOPICS = {
    '/clock': 'clock', f'{NS}/tf': 'tf', f'{NS}/tf_static': 'tf_static',
    f'{NS}/platform/odom': 'odom_raw', f'{NS}/platform/odom/filtered': 'odom_filtered',
    f'{NS}/cmd_vel_nav': 'cmd_nav', f'{NS}/cmd_vel_smoothed': 'cmd_smoothed', f'{NS}/cmd_vel': 'cmd_final',
    f'{NS}/collision_monitor_state': 'collision_monitor_state', f'{NS}/parking_mission/state': 'state',
    f'{NS}/parking_mission/diagnostics': 'diagnostics', f'{NS}/ground_truth/pose': 'isaac_truth',
    f'{NS}/map': 'map', f'{NS}/plan': 'plan', f'{NS}/parking_mission/planning_grid': 'planning_grid',
}


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp(h):
    return int(h.stamp.sec) * 1_000_000_000 + int(h.stamp.nanosec)


def main(argv=None):
    argv = argv or sys.argv[1:]
    bag, out = Path(argv[0]), Path(argv[1])
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f'output directory not empty, refusing to overwrite: {out}')
    out.mkdir(parents=True, exist_ok=True)
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in TOPICS if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    files, writers, counts = {}, {}, {}

    def w(name, header):
        if name not in writers:
            files[name] = open(out / f'{name}.csv', 'w', newline='')
            writers[name] = csv.writer(files[name])
            writers[name].writerow(header)
        return writers[name]

    jsonl = {}
    (out / 'maps').mkdir(exist_ok=True)
    (out / 'planning_grids').mkdir(exist_ok=True)
    cls = {t: get_message(types[t]) for t in wanted}
    while reader.has_next():
        topic, data, recv = reader.read_next()
        name = TOPICS[topic]
        counts[name] = counts.get(name, 0) + 1
        msg = deserialize_message(data, cls[topic])
        if name == 'clock':
            w('clock', ['recv_wall_ns', 'sim_ns']).writerow([recv, msg.clock.sec * 1_000_000_000 + msg.clock.nanosec])
        elif name in ('tf', 'tf_static'):
            ww = w(name, ['recv_wall_ns', 'stamp_ns', 'parent', 'child', 'x', 'y', 'z', 'yaw'])
            for t in msg.transforms:
                tr = t.transform.translation
                ww.writerow([recv, stamp(t.header), t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/'),
                             tr.x, tr.y, tr.z, yaw_of(t.transform.rotation)])
        elif name in ('odom_raw', 'odom_filtered'):
            p, v = msg.pose.pose, msg.twist.twist
            w(name, ['recv_wall_ns', 'stamp_ns', 'frame', 'x', 'y', 'yaw', 'vx', 'vy', 'wz']).writerow(
                [recv, stamp(msg.header), msg.header.frame_id, p.position.x, p.position.y, yaw_of(p.orientation),
                 v.linear.x, v.linear.y, v.angular.z])
        elif name.startswith('cmd_'):
            t = msg.twist if hasattr(msg, 'twist') else msg
            st = stamp(msg.header) if hasattr(msg, 'header') else ''
            w(name, ['recv_wall_ns', 'stamp_ns', 'vx', 'vy', 'wz']).writerow([recv, st, t.linear.x, t.linear.y, t.angular.z])
        elif name == 'collision_monitor_state':
            w(name, ['recv_wall_ns', 'action_type', 'polygon_name']).writerow([recv, msg.action_type, msg.polygon_name])
        elif name in ('state', 'diagnostics'):
            if name not in jsonl:
                jsonl[name] = open(out / f'{name}.jsonl', 'w')
            try:
                payload = json.loads(msg.data)
            except ValueError:
                payload = {'unparsed': msg.data}
            jsonl[name].write(json.dumps({'recv_wall_ns': recv, **payload}) + '\n')
        elif name == 'isaac_truth':
            p = msg.pose
            w(name, ['recv_wall_ns', 'stamp_ns', 'frame', 'x', 'y', 'yaw']).writerow(
                [recv, stamp(msg.header), msg.header.frame_id, p.position.x, p.position.y, yaw_of(p.orientation)])
        elif name == 'map':
            i = msg.info
            np.savez_compressed(out / 'maps' / f'{stamp(msg.header)}.npz',
                                data=np.asarray(msg.data, np.int16).reshape(i.height, i.width),
                                resolution=i.resolution, origin=[i.origin.position.x, i.origin.position.y,
                                                                 yaw_of(i.origin.orientation)],
                                frame_id=msg.header.frame_id, recv_wall_ns=recv)
        elif name == 'planning_grid':
            # stored under the MD5 of its int8 cell bytes: the identity the planning_round record carries
            import hashlib
            i = msg.info
            raw = np.asarray(msg.data, np.int8).tobytes()
            md5 = hashlib.md5(raw).hexdigest()
            np.savez_compressed(out / 'planning_grids' / f'{md5}.npz',
                                data=np.frombuffer(raw, np.int8).reshape(i.height, i.width).astype(np.int16),
                                resolution=i.resolution, origin=[i.origin.position.x, i.origin.position.y,
                                                                 yaw_of(i.origin.orientation)],
                                frame_id=msg.header.frame_id, stamp_ns=stamp(msg.header),
                                planning_stamp_ns=i.map_load_time.sec * 1_000_000_000 + i.map_load_time.nanosec,
                                recv_wall_ns=recv, md5_int8=md5)
        elif name == 'plan':
            w('plan_count', ['recv_wall_ns', 'stamp_ns', 'poses']).writerow([recv, stamp(msg.header), len(msg.poses)])
    for f in list(files.values()) + list(jsonl.values()):
        f.close()
    summary = {'bag': str(bag), 'topics_in_bag': types, 'extracted_counts': counts,
               'missing_expected': sorted(set(TOPICS.values()) - set(counts))}
    json.dump(summary, open(out / 'extract_summary.json', 'w'), indent=1)
    print(json.dumps({'extracted': counts, 'missing': summary['missing_expected']}))
    return 0


if __name__ == '__main__':
    sys.exit(main())
