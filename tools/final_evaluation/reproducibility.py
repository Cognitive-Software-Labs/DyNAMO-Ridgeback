"""Frozen-configuration identity for the evaluation campaign (read only toward the repository).

snapshot(protocol, protocol_path) collects everything that must stay identical across the
campaign; compare(frozen, current) lists every difference. The batch runner writes the frozen
snapshot once (``freeze``) and revalidates it before every execution; each run's manifest
embeds the snapshot. A protocol revision may be a tag, branch or commit: it is resolved to
its commit ID (``rev^{commit}``) before comparison with HEAD.
"""
from __future__ import annotations

import hashlib
import json
import os
import subprocess
from pathlib import Path

import common
from common import REPO, TOOL_DIR

# Paths whose working-tree state can change what the campaign runs.
RELEVANT_PATHS = ('src', 'clearpath/robot.yaml', 'dependencies', 'start_parking_demo.sh', 'colcon_defaults.yaml',
                  'tools/final_evaluation', 'tools/parking_scenarios')
INSTALL = REPO / 'install/ridgeback_autonomy'
PROGRAM_COPIES = {   # install(PROGRAMS ... RENAME) copies (src/ridgeback_autonomy/CMakeLists.txt)
    'mission_manager_node.py': 'src/ridgeback_autonomy/ridgeback_autonomy/mission/mission_manager_node.py',
    'frontier_explorer_node.py': 'src/ridgeback_autonomy/ridgeback_autonomy/frontier_explorer/frontier_explorer_node.py',
    'parking_simulation_startup': 'src/ridgeback_autonomy/ridgeback_autonomy/mission/simulation_startup.py',
    'stationary_mission_guard': 'src/ridgeback_autonomy/ridgeback_autonomy/mission/stationary_mission_guard_node.py',
}


def git(*args):
    r = subprocess.run(['git', *args], cwd=REPO, capture_output=True, text=True)
    return r.returncode, r.stdout.strip()


def resolve_commit(rev):
    """Commit ID of a tag, branch or commit (None if it does not resolve)."""
    code, out = git('rev-parse', '--verify', '--quiet', f'{rev}^{{commit}}')
    return out if code == 0 and out else None


def sha256_file(path):
    try:
        h = hashlib.sha256()
        with open(path, 'rb') as f:
            for chunk in iter(lambda: f.read(1 << 20), b''):
                h.update(chunk)
        return h.hexdigest()
    except OSError:
        return None


def tree_hashes(root, *, exclude=('__pycache__',)):
    """{relative path: sha256} of every file under root (symlinks resolved to their content)."""
    root = Path(root)
    out = {}
    if not root.exists():
        return out
    for p in sorted(root.rglob('*')):
        if any(part in exclude for part in p.parts) or not p.is_file():
            continue
        out[str(p.relative_to(root))] = sha256_file(p)
    return out


def digest(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True, default=str).encode()).hexdigest()


def working_tree():
    """Relevant `git status` entries with a content hash per changed or untracked file."""
    code, out = git('status', '--porcelain=v1', '--untracked-files=all', '--', *RELEVANT_PATHS)
    entries = {}
    for line in out.splitlines():
        status, path = line[:2], line[3:]
        if status.strip() == '??' or 'M' in status or 'A' in status:
            entries[path] = {'status': status, 'sha256': sha256_file(REPO / path)}
        else:
            entries[path] = {'status': status, 'sha256': None}
    return entries


def scenario_identity(scenario_names, scenario_file=None):
    """Hash of the installed scenario file and of each selected scenario's resolved definition."""
    from ridgeback_autonomy.mission import parking_scenarios as ps
    path = Path(scenario_file) if scenario_file else INSTALL / 'share/ridgeback_autonomy/config/parking_scenarios.yaml'
    out = {'file': str(path), 'file_sha256': sha256_file(path), 'scenarios': {}}
    try:
        data = ps.load(str(path))
    except Exception as exc:
        out['error'] = str(exc)
        return out
    for name in scenario_names:
        scene = data['scenarios'].get(name)
        out['scenarios'][name] = None if scene is None else digest({'scene': scene, 'workstations': data.get('workstations'),
                                                                     'robot_start': data.get('robot_start')})
    return out


def snapshot(protocol=None, protocol_path=None):
    head = resolve_commit('HEAD')
    programs = {n: {'installed': sha256_file(INSTALL / 'lib/ridgeback_autonomy' / n), 'source': sha256_file(REPO / s)}
                for n, s in PROGRAM_COPIES.items()}
    snap = {
        'head_commit': head,
        'working_tree': working_tree(),
        'installed_programs': programs,
        'installed_programs_match_source': all(v['installed'] and v['installed'] == v['source'] for v in programs.values()),
        'installed_config_sha256': digest(tree_hashes(INSTALL / 'share/ridgeback_autonomy/config')),
        'installed_launch_sha256': digest(tree_hashes(INSTALL / 'share/ridgeback_autonomy/launch')),
        'tooling_sha256': digest(tree_hashes(TOOL_DIR, exclude=('__pycache__', 'tests'))),
    }
    if protocol is not None:
        resolved = resolve_commit(protocol['revision'])
        snap['protocol_revision'] = protocol['revision']
        snap['protocol_revision_commit'] = resolved
        snap['protocol_sha256'] = sha256_file(protocol_path) if protocol_path else digest(protocol)
        snap['start_poses_sha256'] = sha256_file(TOOL_DIR / protocol['start_poses'])
        snap['scenario_identity'] = scenario_identity(sorted(set(protocol['scenarios'].values())))
    return snap


FROZEN_KEYS = ('head_commit', 'working_tree', 'installed_programs', 'installed_config_sha256', 'installed_launch_sha256',
               'tooling_sha256', 'protocol_revision_commit', 'protocol_sha256', 'start_poses_sha256', 'scenario_identity')


def compare(frozen, current):
    """Differences between a frozen snapshot and the current one (empty = identical)."""
    return [k for k in FROZEN_KEYS if frozen.get(k) != current.get(k)]


def preflight_checks(protocol, snap):
    """(name, ok, detail) checks shared by plan, dry-run and execution."""
    checks = []
    want = snap.get('protocol_revision_commit')
    checks.append(('protocol revision resolves to a commit', want is not None,
                   f"{protocol['revision']} -> {want or 'unresolved'}"))
    checks.append(('HEAD equals the protocol revision commit', want is not None and want == snap['head_commit'],
                   f"HEAD {snap['head_commit'][:12] if snap['head_commit'] else None}"))
    checks.append(('installed executables equal sources (colcon build done)', snap['installed_programs_match_source'],
                   ', '.join(n for n, v in snap['installed_programs'].items() if v['installed'] != v['source']) or 'all equal'))
    missing = [n for n, h in snap['scenario_identity']['scenarios'].items() if h is None]
    checks.append(('scenarios present in the installed scenario file', not missing, ', '.join(missing) or 'all present'))
    return checks
