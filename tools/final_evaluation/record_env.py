#!/usr/bin/env python3
"""Record the EFFECTIVE communication environment of one process of an execution.

    record_env.py OUT_JSON NAME --pid PID     the environment PID was started with (/proc/PID/environ)
    record_env.py OUT_JSON NAME --self        this process's own environment (a subshell's settings)

OUT_JSON (EXECUTION_DIR/effective_environment.json) maps NAME -> {key: value} for KEYS plus the
source and time. Entries are added under a file lock and never overwritten; a failure is printed
and returns nonzero, so integrity.py reports the missing entry instead of guessing.
"""
from __future__ import annotations

import argparse
import fcntl
import json
import os
import sys
import time
from pathlib import Path

KEYS = ('RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'CYCLONEDDS_URI', 'GZ_PARTITION', 'GZ_IP',
        'ROS_DISTRO')


def environ_of(pid):
    raw = Path(f'/proc/{pid}/environ').read_bytes()
    env = dict(item.split('=', 1) for item in raw.decode(errors='replace').split('\0') if '=' in item)
    return {k: env.get(k) for k in KEYS}


def record(out, name, values, source):
    out = Path(out)
    with open(out.with_suffix('.lock'), 'w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        data = json.loads(out.read_text()) if out.exists() else {}
        if name in data:
            raise SystemExit(f'{name} already recorded; entries are never overwritten')
        data[name] = {**values, '_source': source, '_recorded_wall_s': time.time()}
        tmp = out.with_suffix('.tmp')
        tmp.write_text(json.dumps(data, indent=1, sort_keys=True))
        os.replace(tmp, out)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('name')
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--pid', type=int)
    g.add_argument('--self', action='store_true')
    args = ap.parse_args(argv)
    try:
        if args.self:
            values, source = {k: os.environ.get(k) for k in KEYS}, f'own environment (pid {os.getpid()})'
        else:
            values, source = environ_of(args.pid), f'/proc/{args.pid}/environ'
        record(args.out, args.name, values, source)
    except (OSError, ValueError) as exc:
        print(f'{args.name}: effective environment not recorded: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
