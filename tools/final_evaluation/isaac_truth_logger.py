#!/usr/bin/env python3
"""Isaac Sim entity poses for EVALUATION ONLY: G1, scenario objects and the robot, in simulation time.

The robot's exact base_link pose is already recorded from ``ground_truth/pose`` (40 Hz, in the
bag). This logger adds what that topic lacks: the poses of the spawned scene entities (G1 and
the scenario objects), read from the simulator through the standard ``simulation_interfaces``
service ``/isaac_sim/get_entities_states`` (scene_provider.py). The provider answers from the
simulation main loop with the stage transform of each spawned prim (usd_scene.UsdScene.pose)
and the robot's rig ground truth, stamped with that update's simulation time.

What the G1 value is: the world transform of the spawned G1 prim on the USD stage. G1 is a
fixed-base articulation (g1/NOTICE.md), so this is where the simulator holds it; it is not a
PhysX link read-back and does not show arm or link motion. It is independent of the robot's
perception (the stack never calls this service with these names, and this process publishes
nothing). The configured (requested) scenario pose is recorded separately (scenarios.yaml).

Rows (same columns as gz_truth.csv):

    source,sim_ns,wall_ns,name,entity_id,x,y,z,qx,qy,qz,qw,yaw

``source`` is ``stage_pose`` for spawned entities and ``rig`` for the robot. The service is
polled every --period-s of wall time (default 1 s) until SIGINT/SIGTERM; a failed or late call
is counted, never retried faster. Run in the demo's ROS environment (run_eval_mission.sh).

Usage: isaac_truth_logger.py OUT_CSV [--service /isaac_sim/get_entities_states] [--period-s 1.0]
"""
from __future__ import annotations

import argparse
import csv
import math
import signal
import sys
import threading
import time

FIELDS = ['source', 'sim_ns', 'wall_ns', 'name', 'entity_id', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw', 'yaw']
ROBOT_ENTITY = 'r100_0001/robot'   # scene_provider.robot_entity_name (same as Gazebo)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def rows_from_states(names, states, wall_ns, robot_entity=ROBOT_ENTITY):
    """CSV rows from one GetEntitiesStates response (pure; unit-tested)."""
    out = []
    for name, st in zip(names, states):
        sim_ns = int(st.header.stamp.sec) * 1_000_000_000 + int(st.header.stamp.nanosec)
        p, q = st.pose.position, st.pose.orientation
        source = 'rig' if name == robot_entity else 'stage_pose'
        out.append([source, sim_ns, wall_ns, name, '', p.x, p.y, p.z, q.x, q.y, q.z, q.w, yaw_of(q)])
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--service', default='/isaac_sim/get_entities_states')
    ap.add_argument('--period-s', type=float, default=1.0)
    ap.add_argument('--timeout-s', type=float, default=2.0)
    args = ap.parse_args(argv)
    import rclpy
    from simulation_interfaces.msg import Result
    from simulation_interfaces.srv import GetEntitiesStates

    rclpy.init(args=None)
    node = rclpy.create_node('eval_isaac_truth_logger')
    client = node.create_client(GetEntitiesStates, args.service)
    f = open(args.out, 'a', newline='')
    writer = csv.writer(f)
    if f.tell() == 0:
        writer.writerow(FIELDS)
        f.flush()
    stop = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    counts = {'responses': 0, 'rows': 0, 'failed': 0, 'unavailable': 0}
    print(f'isaac_truth_logger: service {args.service}, period {args.period_s} s', flush=True)
    try:
        while not stop.is_set():
            t0 = time.monotonic()
            if not client.service_is_ready():
                counts['unavailable'] += 1
                rclpy.spin_once(node, timeout_sec=0.1)
            else:
                future = client.call_async(GetEntitiesStates.Request())
                deadline = time.monotonic() + args.timeout_s
                while not future.done() and time.monotonic() < deadline and not stop.is_set():
                    rclpy.spin_once(node, timeout_sec=0.05)
                resp = future.result() if future.done() else None
                if resp is None or resp.result.result != Result.RESULT_OK:
                    counts['failed'] += 1
                else:
                    rows = rows_from_states(resp.entities, resp.states, time.time_ns())
                    writer.writerows(rows)
                    f.flush()
                    counts['responses'] += 1
                    counts['rows'] += len(rows)
            stop.wait(max(0.0, args.period_s - (time.monotonic() - t0)))
    finally:
        f.flush()
        f.close()
        print(f'isaac_truth_logger: {counts}', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
