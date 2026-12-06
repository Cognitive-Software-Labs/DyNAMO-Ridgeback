#!/usr/bin/env python3
"""Simulation-time mission limit and terminal-state watch for one evaluation run (read only).

Subscribes to /clock and to the mission state topic (transient local). Writes OUT_JSON every
second: first and last simulation time, the matching host times, the last mission state and
whether a terminal state was seen. Exit codes: 0 terminal state seen, 3 simulation-time limit
reached (SIM_LIMIT_S of simulation time since the first /clock message), 0 on SIGTERM.
It publishes nothing and is never read by the mission.

Usage: sim_watch.py OUT_JSON --sim-limit-s 900 [--namespace r100_0001]
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time

TERMINAL = {'MISSION_COMPLETE', 'MISSION_FAILED', 'PARKING_PLANNING_FAILED', 'PARKING_EXECUTION_FAILED',
            'MOTION_SETTLEMENT_FAILED', 'MISSION_CANCELED'}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--sim-limit-s', type=float, required=True)
    ap.add_argument('--namespace', default='r100_0001')
    args = ap.parse_args(argv)
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('final_eval_sim_watch', namespace=args.namespace)
    s = {'first_sim_ns': None, 'last_sim_ns': None, 'first_wall_ns': None, 'last_wall_ns': None,
         'last_state': None, 'terminal_state': None, 'sim_limit_s': args.sim_limit_s, 'sim_limit_reached': False,
         'state_messages': 0, 'clock_messages': 0}

    def on_clock(msg):
        ns = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        s['clock_messages'] += 1
        if s['first_sim_ns'] is None:
            s['first_sim_ns'], s['first_wall_ns'] = ns, time.time_ns()
        s['last_sim_ns'], s['last_wall_ns'] = ns, time.time_ns()
        if (ns - s['first_sim_ns']) * 1e-9 >= args.sim_limit_s:
            s['sim_limit_reached'] = True

    def on_state(msg):
        s['state_messages'] += 1
        try:
            state = json.loads(msg.data).get('state')
        except Exception:
            return
        s['last_state'] = state
        if state in TERMINAL and s['terminal_state'] is None:
            s['terminal_state'] = state

    qos = QoSProfile(depth=1)
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    node.create_subscription(Clock, '/clock', on_clock, 10)
    node.create_subscription(String, 'parking_mission/state', on_state, qos)
    stop = {'v': False}
    signal.signal(signal.SIGTERM, lambda *_: stop.update(v=True))
    last_write, code = 0.0, 0
    while not stop['v']:
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.monotonic() - last_write > 1.0:
            json.dump(s, open(args.out + '.tmp', 'w'), indent=1)
            os.replace(args.out + '.tmp', args.out)
            last_write = time.monotonic()
        if s['terminal_state'] is not None:
            code = 0
            break
        if s['sim_limit_reached']:
            code = 3
            break
    json.dump(s, open(args.out, 'w'), indent=1)
    node.destroy_node()
    rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
