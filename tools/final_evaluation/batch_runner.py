#!/usr/bin/env python3
"""Batch runner for the final evaluation (blocks of trials, e.g. rooms or simulators, and pilots).

    batch_runner.py PROTOCOL plan    [--pilot]                 trials, state and preflight (read only)
    batch_runner.py PROTOCOL dry-run [--pilot]                 every command (nothing launched)
    batch_runner.py PROTOCOL status  [--pilot]                 per-trial state and denominators
    batch_runner.py PROTOCOL freeze                            write <root>/freeze.json once
    batch_runner.py PROTOCOL execute [--pilot] --i-have-approval
    batch_runner.py PROTOCOL review EXECUTION_ID infrastructure|mission --reason TEXT

Identifiers: a PLANNED TRIAL (<block>_<S#>_<scenario>_s<start>_r<rep>, pilot_ prefix for pilots)
is run by one or more EXECUTIONS (<trial>__x01, __x02, ...); parking ATTEMPTS are numbered inside a
mission. Trial state is rebuilt from the execution folders on every invocation (the source of
truth), so limits hold across resumed sessions:

  done          a mission-outcome execution exists (a genuine mission outcome, success or failure).
                Selected: the first one. A genuine mission failure is final: never repeated. For a
                pilot protocol this completes the pilot trial; it does NOT make the execution
                benchmark-eligible (ledger column benchmark_eligible: mission outcome and not pilot).
  needs_review  an execution ended without a terminal mission state and was not reviewed yet
                (review EXECUTION_ID infrastructure|mission). Blocks the trial.
  exhausted     infrastructure_retries + 1 executions failed for infrastructure reasons or were
                interrupted: no further execution; the trial is reported unresolved.
  pending       otherwise; the next execution gets the next free __xNN directory.

A campaign stops gracefully before the next execution when <root>/STOP exists (never signal the batch
runner: its process group includes the running execution). infrastructure_retries_by_trial overrides the
replacement limit of named trials (an owner-approved extra execution).

Every execution is written to ledger.csv exactly once (keyed by execution ID). Execution is
refused unless the protocol is approved, --i-have-approval is given, freeze.json exists, and the
frozen configuration is revalidated before EVERY execution together with disk space for the
remaining executions.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import random
import shutil
import subprocess
import sys
import time
from pathlib import Path

import yaml

import common  # noqa: F401
from common import REPO, TOOL_DIR

LEDGER_FIELDS = ['recorded_wall_s', 'trial_id', 'execution_id', 'execution_index', 'block', 'simulator',
                 'scenario_key', 'scenario', 'start_index', 'noise_seed', 'pilot', 'status', 'termination',
                 'infrastructure_failure', 'mission_outcome', 'benchmark_eligible', 'execution_dir']
# Ledgers written before 2026-12-06 (pilot-01, pilot-02) have one column 'eligible' meaning
# mission_outcome; rows appended to such a ledger keep its header.


def load_protocol(path):
    p = yaml.safe_load(open(path))
    if p.get('schema') != 'final_eval_protocol/1':
        raise SystemExit('unsupported protocol schema')
    return p


def load_starts(protocol, block=None):
    path = (block or {}).get('start_poses') or protocol['start_poses']
    rows = [r for r in csv.DictReader(open(TOOL_DIR / path)) if r['accepted'] == '1']
    return {int(r['start_index']): (float(r['x']), float(r['y']), float(r['yaw_rad'])) for r in rows}


def block_scenarios(protocol, block):
    """{scenario key: scenario name} of a block: its own mapping (e.g. a room's S3) or the protocol's."""
    return block.get('scenarios') or protocol['scenarios']


def plan_trials(protocol, *, pilot=False):
    """The ordered list of planned trials (pure; unit-tested).

    Per block: a Latin-square rotation of the scenario keys per start index (keys shuffled once with
    order_seed). block_order 'interleaved' alternates the blocks trial by trial (round robin);
    otherwise blocks run one after the other."""
    keys = list(protocol['scenarios'])
    shuffled = keys[:]
    random.Random(protocol['order_seed']).shuffle(shuffled)
    blocks = {b['name']: b for b in protocol['blocks']}
    starts_by_block = {}

    def starts(block):
        if block not in starts_by_block:
            starts_by_block[block] = load_starts(protocol, blocks[block])
        return starts_by_block[block]

    def spec(block, key, index, rep, is_pilot):
        b = blocks[block]
        e = {'block': block, 'simulator': b['simulator'], 'world': b['world'], 'scenario_key': key,
             'scenario': block_scenarios(protocol, b)[key], 'repetition': rep, 'pilot': is_pilot,
             'start_index': None, 'noise_seed': None, 'start_pose': None}
        if b['start_variation'] == 'spawn_pose':
            e['start_index'], e['start_pose'] = index, starts(block)[index]
            tag = f's{index:02d}'
        else:
            e['noise_seed'] = b['noise_seeds'][index]
            e['start_index'] = index          # pairing index across scenarios
            tag = f'n{e["noise_seed"]:02d}'
        e['trial_id'] = f"{'pilot_' if is_pilot else ''}{block}_{key}_{e['scenario']}_{tag}_r{rep}"
        return e

    if any(b.get('start_variation') == 'trial_file' for b in protocol['blocks']) or protocol.get('pilot_trials_file'):
        trials = room_trials(protocol, pilot=pilot)
    elif pilot:
        trials = [spec(p['block'], p['scenario'], p['start'], 1, True) for p in protocol['pilot']]
    else:
        per_block = []
        for b in protocol['blocks']:
            if not b.get('enabled'):
                continue
            if set(block_scenarios(protocol, b)) != set(keys):
                raise ValueError(f"block {b['name']}: scenario keys differ from the protocol's {keys}")
            out = []
            n = len(starts(b['name'])) if b['start_variation'] == 'spawn_pose' else len(b['noise_seeds'])
            for rep in range(1, int(b.get('repetitions', 1)) + 1):
                for i in range(n):
                    k = i % len(shuffled)
                    for key in shuffled[k:] + shuffled[:k]:      # Latin-square rotation per start index
                        out.append(spec(b['name'], key, i, rep, False))
            per_block.append(out)
        if protocol.get('block_order') == 'interleaved':
            trials = [t for i in range(max(map(len, per_block), default=0)) for blk in per_block if i < len(blk)
                      for t in [blk[i]]]
        else:
            trials = [t for blk in per_block for t in blk]
    ids = [t['trial_id'] for t in trials]
    assert len(ids) == len(set(ids)), 'trial identifiers must be unique'
    return trials


def room_trials(protocol, *, pilot=False):
    """Trials of the single-room design (room/room_trials.py): every trial carries its own scene
    (room_<set>_<nnn> in parking_scenarios.yaml), start pose and odometry-noise seed, in the file's
    pre-randomized order (balanced categories, mirrors and boundary regions; never reordered here).
    Pilots come from protocol['pilot_trials_file'] (the development set), never from the final file."""
    out = []
    if pilot:
        sources = [({'name': 'pilot_room', 'simulator': 'isaac', 'world': 'parking_room', 'repetitions': 1},
                    protocol['pilot_trials_file'], protocol.get('pilot_limit'))]
    else:
        sources = [(b, b['trials_file'], None) for b in protocol['blocks']
                   if b.get('enabled') and b.get('start_variation') == 'trial_file']
    for b, path, limit in sources:
        doc = json.load(open(TOOL_DIR / path))
        if not pilot and doc['set'].startswith('dev'):
            raise ValueError(f'{path}: a development trial set cannot be a benchmark block')
        rows = doc['trials'][:limit] if limit else doc['trials']
        for rep in range(1, int(b.get('repetitions', 1)) + 1):
            for t in rows:
                r = t['robot_start']
                out.append({'block': b['name'], 'simulator': b['simulator'], 'world': b['world'],
                            'scenario_key': t['category'] + (t['mirror'] if t['mirror'] != '-' else ''),
                            'scenario': t['trial_id'], 'repetition': rep, 'pilot': pilot,
                            'start_index': t['index'], 'noise_seed': t['noise_seed'],
                            'start_pose': (r['x'], r['y'], r['yaw_rad']),
                            'trial_id': f"{'pilot_' if pilot else ''}{b['name']}_{t['trial_id']}_r{rep}"})
    return out


def executions(root, trial_id):
    """[(index, dir)] of the trial's executions, in order."""
    out = []
    for d in Path(root).glob(f'{trial_id}__x*'):
        try:
            out.append((int(d.name.rsplit('__x', 1)[1]), d))
        except ValueError:
            continue
    return sorted(out)


def execution_status(d):
    """(status, result) of one execution folder (pure; unit-tested)."""
    result = _load(d / 'result.json')
    review = _load(d / 'review.json')
    if result is None:
        return ('interrupted_unrecorded' if (d / 'execution.json').exists() else 'empty'), None
    if result.get('interrupted'):
        return 'interrupted', result
    if result.get('needs_review'):
        if review is None:
            return 'needs_review', result
        return ('mission_outcome_reviewed' if review.get('classification') == 'mission'
                else 'infrastructure_reviewed'), result
    if result.get('infrastructure_failure'):
        return 'infrastructure_failure', result
    # schema 3: mission_outcome; schema 2 called the same flag eligible_for_benchmark
    if result.get('mission_outcome', result.get('eligible_for_benchmark')):
        return 'mission_outcome', result
    return 'unclassified', result


MISSION_OUTCOME = ('mission_outcome', 'mission_outcome_reviewed')
REPLACEABLE = ('infrastructure_failure', 'infrastructure_reviewed', 'interrupted', 'interrupted_unrecorded', 'empty')


def trial_state(root, trial_id, retries):
    """(state, selected_dir, [(index, dir, status)]) - rebuilt from disk (pure; unit-tested)."""
    rows = [(i, d, execution_status(d)[0]) for i, d in executions(root, trial_id)]
    for i, d, s in rows:
        if s in MISSION_OUTCOME:
            return 'done', d, rows
    if any(s == 'needs_review' for _, _, s in rows):
        return 'needs_review', None, rows
    if any(s in ('unclassified',) for _, _, s in rows):
        return 'needs_review', None, rows
    if sum(s in REPLACEABLE for _, _, s in rows) > retries:
        return 'exhausted', None, rows
    return 'pending', None, rows


def _load(path):
    try:
        return json.load(open(path))
    except (OSError, ValueError):
        return None


def ledger_ids(path):
    return {r['execution_id'] for r in csv.DictReader(open(path))} if Path(path).exists() else set()


def ledger_record(path, trial, d, status, result):
    """Append one row per execution, never twice. An existing ledger keeps its own header."""
    if d.name in ledger_ids(path):
        return False
    new = not Path(path).exists()
    fields = LEDGER_FIELDS if new else next(csv.reader(open(path)))
    outcome = status in MISSION_OUTCOME
    row = {'recorded_wall_s': time.time(), 'trial_id': trial['trial_id'], 'execution_id': d.name,
           'execution_index': d.name.rsplit('__x', 1)[1], 'status': status,
           'termination': (result or {}).get('termination'),
           'infrastructure_failure': (result or {}).get('infrastructure_failure'),
           'mission_outcome': outcome, 'benchmark_eligible': outcome and not trial['pilot'],
           'eligible': outcome, 'execution_dir': str(d),
           **{k: trial[k] for k in ('block', 'simulator', 'scenario_key', 'scenario', 'start_index',
                                    'noise_seed', 'pilot')}}
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction='ignore')
        if new:
            w.writeheader()
        w.writerow(row)
    return True


def command(protocol, protocol_path, trial, d):
    env = {'EXECUTION_ID': d.name, 'TRIAL_ID': trial['trial_id'], 'WORLD': trial['world'],
           'PROTOCOL': str(protocol_path),
           'SIM_LIMIT_S': str(protocol['limits']['sim_limit_s']), 'WALL_LIMIT_S': str(protocol['limits']['wall_limit_s']),
           'WAIT_FREE_S': str(protocol['limits']['wait_free_s']),
           'PROTOCOL_ENTRY': json.dumps({**{k: trial[k] for k in ('trial_id', 'block', 'simulator', 'world', 'scenario_key', 'scenario',
                                                                   'start_index', 'noise_seed', 'repetition', 'pilot',
                                                                   'start_pose')},
                                         'execution_id': d.name, 'execution_index': int(d.name.rsplit('__x', 1)[1])})}
    if trial['start_pose'] is not None:
        env.update(START_X=f"{trial['start_pose'][0]:.4f}", START_Y=f"{trial['start_pose'][1]:.4f}",
                   START_YAW=f"{trial['start_pose'][2]:.4f}")
    if trial['noise_seed'] is not None:
        env['NOISE_SEED'] = str(trial['noise_seed'])
    script = os.environ.get('EVAL_RUN_SCRIPT', str(TOOL_DIR / 'run_eval_mission.sh'))
    return env, ['bash', script, trial['simulator'], trial['scenario'], str(d)]


def retries_for(protocol, trial_id):
    return int((protocol.get('infrastructure_retries_by_trial') or {}).get(trial_id, protocol.get('infrastructure_retries', 1)))


def run_trials(protocol, protocol_path, trials, root, *, revalidate, run=subprocess.run, log=print):
    """Execute pending trials (the execution loop; unit-tested with a fake run script).

    revalidate(remaining_executions) -> list of problems; any problem stops the campaign before
    the next execution."""
    root.mkdir(parents=True, exist_ok=True)
    ledger = root / 'ledger.csv'
    for trial in trials:
        while True:
            state, selected, rows = trial_state(root, trial['trial_id'], retries_for(protocol, trial['trial_id']))
            for _, d, s in rows:                       # every execution is recorded exactly once
                ledger_record(ledger, trial, d, s, execution_status(d)[1])
            if state != 'pending':
                break
            remaining = sum(trial_state(root, t['trial_id'], retries_for(protocol, t['trial_id']))[0] == 'pending' for t in trials)
            problems = revalidate(remaining)
            if (root / 'STOP').exists():
                # graceful stop between executions (touch <root>/STOP); never interrupts a running one
                problems.append(f'stop requested ({root / "STOP"})')
            if problems:
                log('campaign stopped before the next execution: ' + '; '.join(problems))
                return 2
            index = max((i for i, _, _ in rows), default=0) + 1
            d = root / f"{trial['trial_id']}__x{index:02d}"
            env, cmd = command(protocol, protocol_path, trial, d)
            log(f'execute {d.name}')
            run(cmd, cwd=REPO, env={**os.environ, **env})
            if not (d / 'result.json').exists() and not (d / 'execution.json').exists():
                log(f'{d.name}: the run script created nothing; campaign stopped')
                return 3
    return 0


def summary(trials, root, retries, protocol=None):
    counts, lines = {}, []
    for t in trials:
        state, sel, rows = trial_state(root, t['trial_id'], retries_for(protocol, t['trial_id']) if protocol else retries)
        counts[state] = counts.get(state, 0) + 1
        lines.append(f"{t['trial_id']:<58s} {state:<12s} executions {len(rows)}"
                     + (f' selected {sel.name}' if sel else ''))
    return counts, lines


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('protocol')
    ap.add_argument('mode', choices=('plan', 'dry-run', 'status', 'freeze', 'execute', 'review'))
    ap.add_argument('target', nargs='*')
    ap.add_argument('--pilot', action='store_true')
    ap.add_argument('--i-have-approval', action='store_true')
    ap.add_argument('--reason', default='')
    args = ap.parse_args(argv)
    import reproducibility as rp
    protocol_path = Path(args.protocol).resolve()
    protocol = load_protocol(protocol_path)
    trials = plan_trials(protocol, pilot=args.pilot)
    root = (REPO / protocol['output_root'] / protocol['tag']).resolve()
    retries = int(protocol.get('infrastructure_retries', 1))
    if args.mode == 'review':
        if len(args.target) != 2 or args.target[1] not in ('infrastructure', 'mission') or not args.reason:
            raise SystemExit('review EXECUTION_ID infrastructure|mission --reason TEXT')
        d = root / args.target[0]
        if (d / 'review.json').exists():
            raise SystemExit('already reviewed; reviews are never overwritten')
        json.dump({'classification': args.target[1], 'reason': args.reason, 'reviewed_wall_s': time.time()},
                  open(d / 'review.json', 'w'), indent=1)
        return 0
    snap = rp.snapshot(protocol, protocol_path)
    checks = rp.preflight_checks(protocol, snap)
    checks.append(('protocol approved', bool(protocol.get('approved')), str(protocol.get('approved'))))
    freeze_path = root / 'freeze.json'
    print(f'protocol {args.protocol} tag {protocol["tag"]}: {len(trials)} planned trials, output {root}')
    for name, ok, detail in checks:
        print(f"  preflight {'OK  ' if ok else 'FAIL'} {name}: {detail}")
    if args.mode == 'freeze':
        if freeze_path.exists():
            raise SystemExit(f'freeze exists and is never overwritten: {freeze_path}')
        if not all(ok for _, ok, _ in checks):
            raise SystemExit('freeze refused: preflight checks failed')
        root.mkdir(parents=True, exist_ok=True)
        json.dump(snap, open(freeze_path, 'w'), indent=1)
        print(f'frozen: {freeze_path}')
        return 0
    if args.mode in ('plan', 'dry-run', 'status'):
        counts, lines = summary(trials, root, retries, protocol)
        for i, (t, line) in enumerate(zip(trials, lines)):
            print(f'{i + 1:3d} {line}')
            if args.mode == 'dry-run':
                _, _, rows = trial_state(root, t['trial_id'], retries_for(protocol, t['trial_id']))
                d = root / f"{t['trial_id']}__x{max((i for i, _, _ in rows), default=0) + 1:02d}"
                env, cmd = command(protocol, protocol_path, t, d)
                print('      ' + ' '.join(f'{k}={json.dumps(v) if k == "PROTOCOL_ENTRY" else v}' for k, v in env.items())
                      + ' ' + ' '.join(cmd))
        print(f'trial states (denominator {len(trials)} planned): {counts}')
        print('nothing was launched')
        return 0
    if not args.i_have_approval or not all(ok for _, ok, _ in checks):
        print('execution refused: approval flag and every preflight check are required', file=sys.stderr)
        return 2
    frozen = _load(freeze_path)
    if frozen is None:
        print('execution refused: no freeze.json (run freeze first)', file=sys.stderr)
        return 2
    per_exec = float(protocol.get('disk_per_execution_gb', 0.6))

    def revalidate(remaining):
        problems = [f'frozen configuration changed: {k}' for k in rp.compare(frozen, rp.snapshot(protocol, protocol_path))]
        need = remaining * per_exec + 10.0
        free = shutil.disk_usage(REPO).free / 1e9
        if free < need:
            problems.append(f'disk: {free:.0f} GB free < {need:.0f} GB for {remaining} remaining executions')
        return problems
    return run_trials(protocol, protocol_path, trials, root, revalidate=revalidate)


if __name__ == '__main__':
    sys.exit(main())
