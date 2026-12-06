#!/usr/bin/env python3
"""Configuration and revision manifest of one evaluation execution (read only toward the repository).

Embeds the reproducibility snapshot (resolved commit, relevant working-tree hashes, installed
program copies, installed config and launch hashes, protocol, start-pose and scenario identity,
tooling hash), the execution's identifiers and complete protocol entry (pilot flag, trial,
execution, scenario, simulator, block, start index, execution index), launch arguments, the
CALLER's environment (EVAL_CALLER_ENV, captured by run_eval_mission.sh before it changed anything)
and the EFFECTIVE environment this process runs in (the run script starts it through ros_env.sh,
like every recorder), and the host. Exits nonzero - recorded as an infrastructure failure, so
nothing is launched - if the manifest cannot be written completely, if the protocol entry
disagrees with the run script's identifiers, or if the effective ROS settings are missing.

Usage: write_manifest.py OUT_JSON --execution-id ID [--trial-id T] --simulator gz --scenario S
       [--protocol PROTOCOL.yaml] [--protocol-entry JSON] [--launch-args ...]
"""
from __future__ import annotations

import argparse
import json
import os
import platform
import shutil
import socket
import subprocess
import sys
import time

import yaml

import common  # noqa: F401
from common import REPO
import reproducibility as rp

ENV_KEYS = ('ROS_DISTRO', 'RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'GZ_PARTITION', 'GZ_IP',
            'RIDGEBACK_PERCEPTION_VENV', 'ISAAC_PYTHON', 'DISPLAY', 'CYCLONEDDS_URI')
COMM_KEYS = ('RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID', 'CYCLONEDDS_URI', 'GZ_PARTITION')
ENTRY_KEYS = ('pilot', 'trial_id', 'execution_id', 'scenario', 'simulator', 'block', 'start_index', 'execution_index')


def entry_disagreements(entry, args):
    """Identifier conflicts between the protocol entry and the run script's arguments (pure)."""
    out = []
    for key, value in (('execution_id', args.execution_id), ('trial_id', args.trial_id),
                       ('scenario', args.scenario), ('simulator', args.simulator)):
        if value and entry.get(key) is not None and str(entry[key]) != str(value):
            out.append(f'{key}: protocol entry {entry[key]!r} != run script {value!r}')
    return out


def dpkg(name):
    try:
        return subprocess.run(['dpkg-query', '-W', '-f=${Version}', name], capture_output=True, text=True, timeout=10).stdout
    except Exception:
        return None


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--execution-id', required=True)
    ap.add_argument('--trial-id')
    ap.add_argument('--simulator', required=True)
    ap.add_argument('--scenario', required=True)
    ap.add_argument('--protocol')
    ap.add_argument('--protocol-entry')
    ap.add_argument('--launch-args', nargs='*', default=[])
    args = ap.parse_args(argv)
    protocol = yaml.safe_load(open(args.protocol)) if args.protocol else None
    entry = json.loads(args.protocol_entry) if args.protocol_entry and args.protocol_entry != 'null' else None
    if protocol is not None and entry is None:
        print('manifest refused: a protocol is given but its protocol entry is missing', file=sys.stderr)
        return 4
    conflicts = entry_disagreements(entry or {}, args)
    if conflicts:
        print('manifest refused: metadata sources disagree: ' + '; '.join(conflicts), file=sys.stderr)
        return 4
    effective = {k: os.environ.get(k) for k in ENV_KEYS}
    missing = [k for k in COMM_KEYS if not effective.get(k)]
    if missing:
        print(f'manifest refused: effective environment lacks {missing} (not started through ros_env.sh)',
              file=sys.stderr)
        return 5
    try:
        caller = json.loads(os.environ['EVAL_CALLER_ENV'])
    except (KeyError, ValueError):
        caller = None
    manifest = {
        'schema': 'final_eval_manifest/3', 'written_wall_ns': time.time_ns(),
        'execution_id': args.execution_id, 'trial_id': args.trial_id or (entry or {}).get('trial_id'),
        'simulator': args.simulator, 'scenario': args.scenario,
        'pilot': bool((entry or {}).get('pilot')),
        'protocol_entry': entry,
        'protocol_entry_missing_keys': None if entry is None else [k for k in ENTRY_KEYS if k not in entry],
        'launch_args': args.launch_args,
        'reproducibility': rp.snapshot(protocol, args.protocol),
        'caller_environment': caller,
        'effective_environment': effective,
        'effective_environment_note': ('this process, started through ros_env.sh like every recorder; each '
                                       "process's own settings: effective_environment.json"),
        'host': {'name': socket.gethostname(), 'platform': platform.platform(), 'python': sys.version.split()[0],
                 'load_avg': os.getloadavg(), 'disk_free_gb': round(shutil.disk_usage(REPO).free / 1e9, 1)},
        'packages': {'nav2': dpkg('ros-jazzy-navigation2'), 'rosbag2': dpkg('ros-jazzy-rosbag2')},
    }
    if manifest['reproducibility']['head_commit'] is None:
        print('manifest incomplete: HEAD does not resolve', file=sys.stderr)
        return 3
    tmp = args.out + '.tmp'
    json.dump(manifest, open(tmp, 'w'), indent=1)
    os.replace(tmp, args.out)
    json.load(open(args.out))   # must parse back
    print(f"manifest: commit {manifest['reproducibility']['head_commit'][:12]}, programs match source: "
          f"{manifest['reproducibility']['installed_programs_match_source']}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
