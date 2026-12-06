#!/usr/bin/env python3
"""Recording integrity of one execution (pure Python, read only; writes RUN_DIR/integrity.json
unless --out is given; exit code 0 = ok, 1 = problems).

Checks are RELATIVE TO THE STAGES THAT OCCURRED: a mission that failed before parking is not
penalised for missing wait or departure records. A problem means the recording, not the
mission, is incomplete (an infrastructure failure); warnings do not invalidate a run.

  * files: manifest (parses, has a commit), scenario snapshot, sim_watch.json, extraction summary
  * streams: /clock, TF map->odom and odom->base_link, filtered odometry, mission state and
    diagnostics present, covering the recorded simulation interval, with bounded gaps
  * diagnostics: sequence numbers contiguous from 1 (dropped or late-started records)
  * ground truth: rate, maximum gap, no timestamp resets, finite values; coverage before motion
    so that the fixed initial map->world alignment exists
  * stages: every navigation goal has a terminal record (unless the run ended during it), every
    route request a result, every planning round its grid snapshot, every parked attempt its
    wait records, velocity commands present while legs were driven

Usage: integrity.py RUN_DIR [--extracted DIR] [--out JSON]
"""
from __future__ import annotations

import argparse
import json
import math
import re
import statistics
import sys
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import frames as fr  # noqa: E402
import loaders as ld  # noqa: E402

MAX_GAP_S = {'clock': 0.5, 'odom->base_link': 0.5, 'map->odom': 1.0, 'odom_filtered': 0.5}
TRUTH_MIN_RATE_HZ, TRUTH_MAX_GAP_S = 20.0, 0.2
G1_MAX_SPREAD_M, G1_MAX_SPREAD_RAD = 0.01, 0.01   # a fixed G1 must not move during an execution
COVERAGE_EDGE_S = 5.0


def _gaps(stamps):
    s = sorted(stamps)
    return max(((b - a) * 1e-9 for a, b in zip(s, s[1:])), default=math.inf)


ROS_COMM = ('RMW_IMPLEMENTATION', 'ROS_DOMAIN_ID', 'CYCLONEDDS_URI')


def environment_problems(d, manifest):
    """Effective communication settings (effective_environment.json, written by record_env.py from
    /proc/PID/environ): every ROS process must share RMW, domain and Cyclone profile, and the
    Gazebo truth logger must share the stack's GZ_PARTITION. (problems, warnings); pure on files."""
    problems, warnings = [], []
    if not str((manifest or {}).get('schema', '')).endswith(('/3',)):
        return problems, ['effective environment not recorded (execution predates final_eval_manifest/3)']
    if not (manifest.get('protocol_entry') or {}):
        problems.append('manifest has no protocol entry')
    env = ld.load_json(d / 'effective_environment.json')
    if env is None:
        return problems + ['effective_environment.json missing'], warnings
    launched = (d / 'console.log').exists()
    required = ['recorder', 'sim_watch'] + (['stack_ros2_launch', 'parameter_dump'] if launched else [])
    if (d / 'gz_truth.log').exists():
        required.append('truth_logger')
    problems += [f'effective environment of {n} not recorded' for n in required if n not in env]
    ros = {n: e for n, e in env.items() if n != 'truth_logger'}
    ros['manifest'] = manifest.get('effective_environment') or {}
    for k in ROS_COMM:
        vals = {n: e.get(k) for n, e in ros.items()}
        if None in vals.values() or len(set(vals.values())) > 1:
            problems.append(f'{k} differs or is missing across processes: {vals}')
    gz = {n: e.get('GZ_PARTITION') for n, e in env.items() if n == 'truth_logger' or n.startswith('stack_')}
    if len(gz) > 1 and len(set(gz.values())) > 1:
        problems.append(f'GZ_PARTITION differs between the truth logger and the stack: {gz}')
    return problems, warnings


def process_problems(d, manifest):
    """Process hygiene after teardown (process_check.json, written by process_check.py): a process
    left in the execution directory or the stack session is a problem (a recorder or stack part
    outlived the execution); a new ROS 2 daemon of this user is a warning (recorded, never
    attributed with certainty, never stopped). (problems, warnings); pure on files."""
    if not str((manifest or {}).get('schema', '')).endswith('/3'):
        return [], []
    pc = ld.load_json(d / 'process_check.json')
    if pc is None:
        return ['process_check.json missing (process hygiene after teardown not recorded)'], []
    problems, warnings = [], []
    if not pc.get('before_recorded'):
        problems.append('process_before.json missing: new ROS 2 daemons cannot be identified')
    for key, label in (('leftover_in_execution_dir', 'execution directory'),
                       ('leftover_in_stack_session', 'stack session')):
        if pc.get(key):
            problems.append(f'processes left in the {label} after teardown: {pc[key]}')
    if pc.get('new_ros2_daemons'):
        warnings.append(f'new ROS 2 daemon(s) of this user appeared during the execution (not stopped): '
                        f'{pc["new_ros2_daemons"]}')
    return problems, warnings


def parameter_dump_warnings(d):
    """Parameter dumps (params/NODE.yaml, exit code in NODE.rc) that did not capture a node's
    parameters. The ROS 2 CLI parameter dump exits 0 and writes `ros__parameters: {}` when the node's
    GetParameters service fails as a whole, as Nav2's collision_monitor does while it holds a
    declared-but-uninitialized parameter (pilot-02: 'FootprintApproach.max_points' is not
    initialized). The dumps are provenance only (the installed configuration files are
    fingerprinted in the manifest), so these are warnings. Pure on files."""
    pdir = d / 'params'
    if not pdir.is_dir():
        return []
    warnings = []
    for f in sorted(pdir.glob('*.yaml')):
        rc_file = f.with_suffix('.rc')
        rc = rc_file.read_text().strip() if rc_file.exists() else None
        text = f.read_text(errors='replace')
        if rc not in (None, '0'):
            warnings.append(f'parameter dump {f.stem}: exit code {rc}')
        elif 'ros__parameters:' not in text:
            warnings.append(f'parameter dump {f.stem}: no parameters captured (node not reached?)')
        elif re.search(r'ros__parameters:\s*\{\s*\}', text):
            warnings.append(f'parameter dump {f.stem}: node returned no parameters (empty dump; '
                            'see the node log for a GetParameters failure)')
    return warnings


def check(run_dir, extracted=None):
    d = Path(run_dir)
    x = Path(extracted) if extracted else d / 'extracted'
    res = {'run_dir': str(d), 'extracted': str(x), 'problems': [], 'warnings': [], 'streams': {}}
    P, Wn = res['problems'].append, res['warnings'].append
    result = ld.load_json(d / 'result.json') or {}
    manifest = ld.load_json(d / 'manifest.json')
    sim = result.get('simulator') or (manifest or {}).get('simulator')
    if manifest is None:
        P('manifest.json missing or unreadable')
    elif not (manifest.get('reproducibility') or {}).get('head_commit'):
        P('manifest has no resolved commit')
    if not (d / 'scenarios.yaml').exists():
        P('scenario snapshot (scenarios.yaml) missing')
    env_p, env_w = environment_problems(d, manifest)
    for m in env_p:
        P(m)
    for m in env_w:
        Wn(m)
    res['effective_environment'] = ld.load_json(d / 'effective_environment.json')
    proc_p, proc_w = process_problems(d, manifest)
    for m in proc_p:
        P(m)
    for m in proc_w:
        Wn(m)
    res['process_check'] = ld.load_json(d / 'process_check.json')
    res['parameter_dump_warnings'] = parameter_dump_warnings(d)
    for m in res['parameter_dump_warnings']:
        Wn(m)
    if ld.load_json(d / 'sim_watch.json') is None:
        P('sim_watch.json missing or unreadable')
    summary = ld.load_json(x / 'extract_summary.json')
    if summary is None:
        P('bag not extracted (no extract_summary.json)')
        res['ok'] = False
        return res
    clock = [int(r['sim_ns']) for r in ld.read_csv(x / 'clock.csv')]
    if not clock:
        P('no /clock messages')
        res['ok'] = False
        return res
    t0, t1 = min(clock), max(clock)
    res['sim_interval_s'] = (t1 - t0) * 1e-9
    streams = {'clock': clock}
    tf = ld.tf_rows(x)
    strip = lambda f: f.split('/')[-1]
    streams['map->odom'] = [t for t, p, c, *_ in tf if strip(p) == 'map' and strip(c) == 'odom']
    streams['odom->base_link'] = [t for t, p, c, *_ in tf if strip(p) == 'odom' and strip(c) == 'base_link']
    streams['odom_filtered'] = [int(r['stamp_ns']) for r in ld.read_csv(x / 'odom_filtered.csv')]
    for name, stamps in streams.items():
        info = {'count': len(stamps)}
        if not stamps:
            P(f'no {name} data')
        else:
            info.update(first_s=(min(stamps) - t0) * 1e-9, last_s=(t1 - max(stamps)) * 1e-9, max_gap_s=_gaps(stamps))
            if name != 'map->odom' and info['first_s'] > COVERAGE_EDGE_S:
                P(f'{name} starts {info["first_s"]:.1f} s after the first /clock')
            if info['last_s'] > COVERAGE_EDGE_S:
                P(f'{name} ends {info["last_s"]:.1f} s before the last /clock')
            if info['max_gap_s'] > MAX_GAP_S[name]:
                P(f'{name} gap of {info["max_gap_s"]:.2f} s (> {MAX_GAP_S[name]} s)')
        res['streams'][name] = info
    states = ld.read_jsonl(x / 'state.jsonl')
    if not states:
        P('no mission state messages')
    diag = ld.diagnostics(x)
    seqs = [r.get('seq') for r in diag if isinstance(r.get('seq'), int)]
    res['diagnostics'] = {'records': len(diag), 'unparsed': sum(1 for r in diag if r.get('unparsed'))}
    if not seqs:
        P('no diagnostic records')
    else:
        missing = sorted(set(range(1, max(seqs) + 1)) - set(seqs))
        res['diagnostics'].update(first_seq=min(seqs), last_seq=max(seqs), missing=len(missing),
                                  duplicates=len(seqs) - len(set(seqs)))
        if min(seqs) != 1:
            P(f'diagnostic records start at seq {min(seqs)} (recorder started late or records lost)')
        if missing:
            P(f'{len(missing)} diagnostic records missing (dropped), e.g. seq {missing[:5]}')
        if res['diagnostics']['unparsed']:
            P(f"{res['diagnostics']['unparsed']} unparsable diagnostic records")
    # ground truth
    truth, g1, src, base, notes, origin = ld.truth(d, x, sim)
    tinfo = {'source': src, 'samples': len(truth), 'resets': truth.resets, 'nonfinite_dropped': truth.dropped_nonfinite}
    if not len(truth):
        P('no robot ground truth')
    else:
        span = (truth.t[-1] - truth.t[0]) * 1e-9
        tinfo.update(rate_hz=(len(truth) - 1) / span if span > 0 else 0.0, max_gap_s=_gaps(truth.t),
                     first_s=(truth.t[0] - t0) * 1e-9, last_s=(t1 - truth.t[-1]) * 1e-9)
        if truth.resets:
            P(f'{truth.resets} ground-truth timestamp resets')
        if truth.dropped_nonfinite:
            P(f'{truth.dropped_nonfinite} nonfinite ground-truth samples')
        if tinfo['rate_hz'] < TRUTH_MIN_RATE_HZ:
            P(f"ground-truth rate {tinfo['rate_hz']:.1f} Hz (< {TRUTH_MIN_RATE_HZ})")
        if tinfo['max_gap_s'] > TRUTH_MAX_GAP_S:
            P(f"ground-truth gap {tinfo['max_gap_s']:.2f} s (> {TRUTH_MAX_GAP_S})")
        if tinfo['first_s'] > COVERAGE_EDGE_S or tinfo['last_s'] > COVERAGE_EDGE_S:
            P('ground truth does not cover the recorded interval')
    if sim == 'gz' and (g1 is None or not g1[3].startswith('measured')):
        P('no Gazebo G1 ground truth')
    if sim == 'isaac':
        ent = ld.read_csv(d / 'isaac_entities.csv')
        names = {r.get('name') for r in ent}
        tinfo['isaac_entities'] = {'rows': len(ent), 'names': sorted(n for n in names if n)}
        if not ent:
            P('no Isaac entity poses (isaac_entities.csv missing or empty)')
        if g1 is None or not g1[3].startswith('measured'):
            P('no Isaac G1 stage pose')
        if ld.GZ_ROBOT_MODEL not in names:
            Wn('Isaac entity log has no robot rows (the robot truth comes from ground_truth/pose)')
    spread = ld.g1_spread(d, sim) if sim in ('gz', 'isaac') else None
    tinfo['g1_spread'] = spread
    if spread and (spread['max_xy_m'] > G1_MAX_SPREAD_M or spread['max_yaw_rad'] > G1_MAX_SPREAD_RAD):
        P(f"G1 pose not constant during the execution ({spread['max_xy_m']:.4f} m, {spread['max_yaw_rad']:.4f} rad)")
    res['truth'] = tinfo
    mp = fr.map_pose_series(tf)
    spawn = ld.commanded_spawn(manifest)
    al = (fr.initial_alignment(truth, mp, model_origin=origin, expected_spawn=spawn,
                               expected_T=fr.expected_T_world_map(sim, spawn))
          if base == 'sim' else fr.Alignment('unavailable: no simulation-time truth'))
    res['initial_alignment'] = al.summary()
    if spawn is None:
        Wn('no commanded start pose in the manifest: spawn and transform cross-checks skipped')
    if al.status != 'ok':
        P(f'initial map->world alignment {al.status}')
    # stage-relative completeness
    ev = lambda n: [r for r in diag if r.get('event') == n]
    reached = {r.get('current') for r in ev('transition')}
    goals, terms = ev('navigation_goal'), {r.get('generation') for r in ev('navigation_terminal')}
    last_goal = max((g.get('seq', 0) for g in goals), default=None)
    for g in goals:
        if g.get('generation') not in terms:
            (Wn if g.get('seq') == last_goal else P)(f"navigation goal {g.get('generation')} ({g.get('purpose')}) has no terminal record")
    req = {(r.get('planning_round'), r.get('candidate_id'), r.get('check_index')) for r in ev('route_check_request')}
    n_res = len(ev('route_check_result'))
    if n_res < len(req):
        P(f'{len(req) - n_res} route requests without a result record')
    grids = ld.planning_grids(x)
    for r in ev('planning_round'):
        snap = (r.get('map') or {}).get('snapshot') or {}
        if not snap.get('published'):
            P(f"planning round {r.get('planning_round')}: grid snapshot not published ({snap.get('error')})")
        elif snap.get('md5_int8') not in grids:
            P(f"planning round {r.get('planning_round')}: grid snapshot {snap.get('md5_int8', '')[:8]} not in the bag")
    ws, we = ev('wait_start'), ev('wait_end')
    if 'PARKED' in reached and not ws:
        P('PARKED reached but no wait_start record')
    left_parked = any(r.get('previous') == 'PARKED' for r in ev('transition'))
    if ws and left_parked and len(we) < len(ws):
        P('wait_start without wait_end although PARKED was left')
    driven = any(s in reached for s in ('NAVIGATING_TO_PREPARKING', 'NAVIGATING_TO_PARKING', 'RETURNING_TO_START'))
    if driven:
        for n in ('nav', 'smoothed', 'final'):
            if not ld.read_csv(x / f'cmd_{n}.csv'):
                P(f'legs were driven but no cmd_vel_{n} messages')
    res['ok'] = not res['problems']
    return res


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('--extracted')
    ap.add_argument('--out')
    args = ap.parse_args(argv)
    res = check(args.run_dir, args.extracted)
    json.dump(res, open(args.out or Path(args.run_dir) / 'integrity.json', 'w'), indent=1, default=str)
    print('OK' if res['ok'] else 'PROBLEMS: ' + '; '.join(res['problems']))
    return 0 if res['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
