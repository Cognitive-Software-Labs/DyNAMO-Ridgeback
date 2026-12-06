#!/usr/bin/env python3
"""Configuration and revision manifest of one evaluation execution (read only toward the repository).

Embeds the reproducibility snapshot (resolved commit, relevant working-tree hashes, installed
program copies, installed config and launch hashes, protocol, start-pose and scenario identity,
tooling hash), the execution's identifiers, launch arguments, environment and host. Exits
nonzero if the manifest cannot be written completely, so the run is recorded as an
infrastructure failure instead of proceeding without provenance.

Usage: write_manifest.py OUT_JSON --execution-id ID --simulator gz --scenario S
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


def dpkg(name):
    try:
        return subprocess.run(['dpkg-query', '-W', '-f=${Version}', name], capture_output=True, text=True, timeout=10).stdout
    except Exception:
        return None


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--execution-id', required=True)
    ap.add_argument('--simulator', required=True)
    ap.add_argument('--scenario', required=True)
    ap.add_argument('--protocol')
    ap.add_argument('--protocol-entry')
    ap.add_argument('--launch-args', nargs='*', default=[])
    args = ap.parse_args(argv)
    protocol = yaml.safe_load(open(args.protocol)) if args.protocol else None
    entry = json.loads(args.protocol_entry) if args.protocol_entry and args.protocol_entry != 'null' else None
    manifest = {
        'schema': 'final_eval_manifest/2', 'written_wall_ns': time.time_ns(),
        'execution_id': args.execution_id, 'simulator': args.simulator, 'scenario': args.scenario,
        'protocol_entry': entry, 'launch_args': args.launch_args,
        'reproducibility': rp.snapshot(protocol, args.protocol),
        'environment': {k: os.environ.get(k) for k in ENV_KEYS},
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
