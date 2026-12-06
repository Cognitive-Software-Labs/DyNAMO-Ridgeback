#!/usr/bin/env python3
"""Gazebo ground truth for EVALUATION ONLY: robot and G1 model poses in simulation time.

Subscribes over gz-transport (never ROS, so no robot node can receive it) to the scene
broadcaster's pose streams of the running world and appends every pose of the named
models to OUT_CSV with the message's simulation stamp and the host clock:

    source,sim_ns,wall_ns,name,entity_id,x,y,z,qx,qy,qz,qw,yaw

/world/<world>/dynamic_pose/info carries moving models at the scene broadcaster's rate;
/world/<world>/pose/info carries all poses, including static models such as G1. Both are
logged; the evaluator keeps them apart by ``source``. Model pose = model frame = the URDF
root link base_link (clearpath r100.urdf.xacro:31) for the robot.

The topic names, rates and the presence of static models in pose/info must be confirmed in
the pilot (``gz topic -l``, ``gz topic -i -t ...``): nothing here could be run without a
simulator. Run with the demo's GZ_PARTITION and GZ_IP (run_eval_mission.sh sets them).

Usage: gz_truth_logger.py OUT_CSV --world parking_demo [--models r100_0001/robot,bench_parking_demo_g1]
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import signal
import sys
import threading
import time

FIELDS = ['source', 'sim_ns', 'wall_ns', 'name', 'entity_id', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw', 'yaw']


def rows_from_pose_v(msg, source, models, wall_ns):
    """CSV rows for the poses of ``models`` in one gz.msgs.Pose_V (pure; unit-tested)."""
    sim_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nsec)
    out = []
    for p in msg.pose:
        if p.name not in models:
            continue
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        out.append([source, sim_ns, wall_ns, p.name, int(p.id), p.position.x, p.position.y, p.position.z,
                    q.x, q.y, q.z, q.w, yaw])
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--world', required=True, help='Gazebo world name (the <world name=...>)')
    ap.add_argument('--models', default='r100_0001/robot,bench_parking_demo_g1')
    ap.add_argument('--min-period-s', type=float, default=0.0,
                    help='optional per-source decimation in simulation time (0 = every message)')
    args = ap.parse_args(argv)
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node
    models = set(args.models.split(','))
    lock, last = threading.Lock(), {}
    f = open(args.out, 'a', newline='')
    writer = csv.writer(f)
    if f.tell() == 0:
        writer.writerow(FIELDS)
    counts = {}

    def make_cb(source):
        def cb(msg):
            rows = rows_from_pose_v(msg, source, models, time.time_ns())
            if not rows:
                return
            with lock:
                sim_ns = rows[0][1]
                if args.min_period_s and sim_ns - last.get(source, -10**18) < args.min_period_s * 1e9:
                    return
                last[source] = sim_ns
                writer.writerows(rows)
                counts[source] = counts.get(source, 0) + len(rows)
        return cb

    node = Node()
    for source in ('dynamic_pose', 'pose'):
        node.subscribe(Pose_V, f'/world/{args.world}/{source}/info', make_cb(source))
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    print(f'gz_truth_logger: world {args.world}, models {sorted(models)}, partition '
          f"{os.environ.get('GZ_PARTITION', '(unset)')}", flush=True)
    while not stop.wait(1.0):
        with lock:
            f.flush()
    with lock:
        f.flush(); f.close()
    print(f'gz_truth_logger: rows per source {counts}', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
