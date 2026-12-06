#!/usr/bin/env python3
"""Statistics, tables and figures of the Isaac thesis evaluation from evaluator outputs (pure, read only).

    analyze_isaac_eval.py EVAL_DIR OUT_DIR --protocol PROTOCOL.yaml --exec-root EXEC_ROOT [--pilots]

EVAL_DIR is an evaluator/evaluate.py output (runs, stages, parking_attempts, localization, planning,
stops, fr_assessment, trials, trajectories/). EXEC_ROOT holds the execution folders (sim_watch.json,
integrity.json, isaac_entities.csv). Benchmark mode uses only the selected execution of each planned
trial (evaluate.select_trials); --pilots describes every pilot execution instead and never computes
rates as benchmark results.

Rules: missing measurements are counted as missing, never as success; observed values only;
rates carry Wilson 95 % intervals; continuous values: n, missing, median, IQR, min, max, mean, SD;
paired comparisons are within a room by start index (the design pairing), descriptive only.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path

import os
HERE = Path(__file__).resolve().parent
# The repository's evaluation tooling (read only): FINAL_EVAL_TOOL_DIR, else this script's own folder when it is
# the committed copy in tools/final_evaluation, else the worktree used for the evaluation (export copy).
TOOL = Path(os.environ.get('FINAL_EVAL_TOOL_DIR') or (
    HERE if (HERE / 'batch_runner.py').exists() else '/home/samer/DyNAMO-Ridgeback-merge-test/tools/final_evaluation'))
sys.path[:0] = [str(TOOL), str(TOOL / 'evaluator'), str(TOOL.parents[1] / 'src/ridgeback_autonomy')]
import common  # noqa: E402,F401
from common import FR, TASK_POINT_BASE  # noqa: E402

U = 'unavailable'
ROOMS = {'roomA': 'Room A', 'roomB': 'Room B'}
KEYS = ['S1', 'S2', 'S3', 'S4']
KEY_NAMES = {'S1': 'S1 open space', 'S2': 'S2 table', 'S3': 'S3 wall', 'S4': 'S4 right blocked + clutter'}
# Palette: reference categorical slots 1-2 (rooms), status colours with labels, neutral text/grid.
C_ROOM = {'roomA': '#257de0', 'roomB': '#f47230'}
C_GOOD, C_BAD, C_WARN, C_NEUTRAL = '#0aac23', '#dc3c3d', '#fbb315', '#9c9c9c'
C_TEXT, C_TEXT2, C_GRID = '#191919', '#666666', '#e5e5e5'


# ---- reading ------------------------------------------------------------------------------------

def rcsv(path):
    path = Path(path)
    return list(csv.DictReader(open(path))) if path.exists() and path.stat().st_size else []


def num(v):
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def js(v):
    try:
        return json.loads(v)
    except (TypeError, ValueError):
        return None


def wilson(k, n, z=1.959964):
    if not n:
        return (None, None)
    p, d = k / n, 1 + z * z / n
    c, h = (p + z * z / (2 * n)) / d, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def describe(values):
    v = [x for x in values if x is not None]
    miss = len(values) - len(v)
    if not v:
        return {'n': 0, 'missing': miss}
    v.sort()
    q = statistics.quantiles(v, n=4, method='inclusive') if len(v) > 1 else [v[0]] * 3
    return {'n': len(v), 'missing': miss, 'median': statistics.median(v), 'q1': q[0], 'q3': q[2], 'min': v[0],
            'max': v[-1], 'mean': statistics.fmean(v), 'sd': statistics.stdev(v) if len(v) > 1 else None}


def rate(flags):
    """flags: list of True/False/None (None = not measurable). Rate over the measurable ones."""
    m = [f for f in flags if f is not None]
    k = sum(1 for f in m if f)
    lo, hi = wilson(k, len(m))
    return {'k': k, 'n': len(m), 'not_measurable': len(flags) - len(m), 'rate': (k / len(m)) if m else None,
            'ci_low': lo, 'ci_high': hi}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---- per-execution records ----------------------------------------------------------------------

def g1_measured(exec_dir):
    rows = [r for r in rcsv(Path(exec_dir) / 'isaac_entities.csv') if r.get('name') == 'bench_parking_demo_g1']
    if not rows:
        return None
    xs, ys, yaws = [float(r['x']) for r in rows], [float(r['y']) for r in rows], [float(r['yaw']) for r in rows]
    return statistics.median(xs), statistics.median(ys), statistics.median(yaws)


def basket_world(pose):
    x, y, yaw = pose
    return (x + math.cos(yaw) * TASK_POINT_BASE[0] - math.sin(yaw) * TASK_POINT_BASE[1],
            y + math.sin(yaw) * TASK_POINT_BASE[0] + math.cos(yaw) * TASK_POINT_BASE[1])


def truth_at(traj, t):
    if not traj or t is None:
        return None
    import bisect
    ts = [r[0] for r in traj]
    i = bisect.bisect_left(ts, t)
    i = min(max(i, 0), len(ts) - 1)
    if abs(ts[i] - t) > 100_000_000 and (i == 0 or abs(ts[i - 1] - t) > 100_000_000):
        return None
    j = i if i == 0 or abs(ts[i] - t) <= abs(ts[i - 1] - t) else i - 1
    return traj[j][1:]


def load_est(path):
    """The robot's own pose estimate (SLAM map pose mapped into the world with the initial alignment)."""
    out = []
    for r in rcsv(path):
        try:
            out.append((int(r['stamp_ns']), float(r['mission_world_x']), float(r['mission_world_y']),
                        float(r['mission_world_yaw'])))
        except (TypeError, ValueError, KeyError):
            continue
    return out


def load_traj(path):
    out = []
    for r in rcsv(path):
        try:
            out.append((int(r['stamp_ns']), float(r['truth_x']), float(r['truth_y']), float(r['truth_yaw'])))
        except (TypeError, ValueError):
            continue
    return out


def execution_records(ev, exec_root, selected):
    runs = {r['execution_id']: r for r in rcsv(ev / 'runs.csv')}
    stages, attempts, loc, plan, stops = (defaultdict(list) for _ in range(5))
    for name, store in (('stages', stages), ('parking_attempts', attempts), ('localization', loc),
                        ('planning', plan), ('stops', stops)):
        for r in rcsv(ev / f'{name}.csv'):
            store[r['execution_id']].append(r)
    frs = defaultdict(list)
    for r in rcsv(ev / 'fr_assessment.csv'):
        frs[r['execution_id']].append(r)
    recs = []
    for eid in selected:
        r = runs[eid]
        d = Path(exec_root) / eid
        sw = js(open(d / 'sim_watch.json').read()) if (d / 'sim_watch.json').exists() else {}
        integ = js(open(d / 'integrity.json').read()) if (d / 'integrity.json').exists() else {}
        traj = load_traj(ev / 'trajectories' / f'{eid}.csv')
        st = stages[eid]
        rec = {'execution_id': eid, 'trial_id': r['trial_id'], 'room': r['block'], 'scenario_key': r['scenario_key'],
               'scenario': r['scenario'], 'start_index': int(r['start_index']) if r['start_index'] not in ('', U) else None,
               'world': r['world'], 'termination': r['termination'], 'reported_terminal_state': r['reported_terminal_state'],
               'reported_complete': r['reported_complete'] == 'True', 'verified_parking': r['verified_parking'],
               'verified_mission': r['verified_mission'], 'verification_status': r['verification_status'],
               'outcome_category': r['outcome_category'], 'failure_reason': r['failure_reason'],
               'infrastructure_failure': r['infrastructure_failure'], 'attempts': num(r['attempts']),
               'contradictions': r['contradictions'], 'alignment_status': r['alignment_status'],
               'alignment_method': r['alignment_method'], 'alignment_spread_xy_m': num(r['alignment_spread_xy_m']),
               'alignment_spread_yaw_rad': num(r['alignment_spread_yaw_rad']),
               'max_drift_xy_m': num(r['max_drift_xy_m']), 'max_drift_yaw_rad': num(r['max_drift_yaw_rad']),
               'g1_reference': r['g1_reference'], 'integrity_ok': (integ or {}).get('ok'),
               'integrity_problems': '; '.join((integ or {}).get('problems', [])),
               'approx_min_clearance_whole_run_m': num(r['approx_min_clearance_whole_run_m']),
               'contact_events': r['contact_events'], 'mission_checks': js(r['mission_checks']) or {},
               'sim_end_s': (sw.get('last_sim_ns') or 0) * 1e-9 if sw else None, 'sim_terminal_state': (sw or {}).get('terminal_state'),
               'wall_s': ((sw.get('last_wall_ns') - sw.get('first_wall_ns')) * 1e-9) if sw and sw.get('last_wall_ns') else None}
        rec['rtf'] = (rec['sim_end_s'] / rec['wall_s']) if rec['sim_end_s'] and rec['wall_s'] else None
        # alignment uncertainty
        ar, sens = js(r['alignment_robust']) or {}, js(r['alignment_sensitivity']) or {}
        cc = js(r['alignment_cross_check']) or {}
        rec.update(alignment_p95_xy_m=ar.get('p95_xy_m'), alignment_window_s=ar.get('window_s'),
                   alignment_shift_all_pairs_m=sens.get('shift_xy_m'), alignment_vs_expected_m=cc.get('delta_xy_m'),
                   spawn_delta_m=cc.get('spawn_delta_xy_m'))
        # G1
        g1 = g1_measured(d)
        rec['g1_measured'] = g1
        # localization (RQ1)
        L = sorted(loc[eid], key=lambda x: int(x['stamp_ns']))
        L = [x for x in L if num(x['position_error_m']) is not None or num(x['heading_error_rad']) is not None]
        rec['estimates'] = len(L)
        rec['g1_position_error_initial_m'] = num(L[0]['position_error_m']) if L else None
        rec['g1_position_error_final_m'] = num(L[-1]['position_error_m']) if L else None
        rec['g1_heading_error_initial_rad'] = num(L[0]['heading_error_rad']) if L else None
        rec['g1_heading_error_final_rad'] = num(L[-1]['heading_error_rad']) if L else None
        rec['g1_heading_status_final'] = L[-1]['heading_status'] if L else None
        rec['camera_range_final_m'] = num(L[-1]['camera_range_m']) if L else None
        fr1 = next((x for x in frs[eid] if x['fr'] == 'FR-01'), None)
        rec['time_to_detection_s'] = num(fr1['value']) if fr1 else None
        # planning (RQ2)
        P = sorted(plan[eid], key=lambda x: int(x['planning_round']))
        rec['planning_rounds'] = len(P)
        sel = [x for x in P if x['selected_sector'] not in ('', U)]
        rec['selected_sector'] = sel[-1]['selected_sector'] if sel else None
        rec['selected_planned_reach_m'] = num(sel[-1]['selected_planned_reach_m']) if sel else None
        rec['candidates_last_round'] = num(P[-1]['candidates']) if P else None
        rec['valid_last_round'] = num(P[-1]['valid']) if P else None
        rec['valid_by_class_last_round'] = js(P[-1]['valid_by_class']) if P else None
        rec['route_requests_total'] = sum(num(x['route_requests']) or 0 for x in P) if P else None
        rec['route_requests_max_round'] = max((num(x['route_requests']) or 0 for x in P), default=None)
        rec['planning_round_s_max'] = max((num(x['planning_round_s']) or 0 for x in P), default=None)
        rec['route_window_used_s_max'] = max((num(x['route_window_used_s']) for x in P if num(x['route_window_used_s']) is not None), default=None)
        rec['planning_failure_codes'] = ','.join(x['failure_code'] for x in P if x['failure_code'] not in ('', U))
        rec['route_deadline_renewed_any'] = any(x['route_deadline_renewed'] == 'True' for x in P)
        for f in ('fr06_route_checks_le_16', 'fr06_batch_le_6', 'fr06_request_timeout', 'fr06_route_evaluation_deadline'):
            vals = [x[f] for x in P]
            rec[f] = 'fail' if 'fail' in vals else 'pass' if 'pass' in vals else 'not applicable'
        # execution (RQ3)
        by = defaultdict(list)
        for s in st:
            by[s['purpose']].append(s)
        def last(p):
            arr = [s for s in by.get(p, []) if s['arrived'] == 'True']
            return arr[-1] if arr else (by[p][-1] if by.get(p) else None)
        pre, fin, dep, ret = last('preparking'), last('final'), last('departure_after_parking'), last('return_after_interaction')
        for tag, s, keys in (('preparking', pre, ('independent_error_xy_m', 'independent_error_yaw_rad', 'logged_error_xy_m',
                                                   'logged_error_yaw_rad', 'rest_error_xy_m', 'rest_error_yaw_rad', 'max_cross_track_m')),
                             ('final', fin, ('independent_error_xy_m', 'independent_error_yaw_rad', 'logged_error_xy_m',
                                             'logged_error_yaw_rad', 'rest_error_xy_m', 'rest_error_yaw_rad', 'settled_error_xy_m',
                                             'settled_error_yaw_rad', 'max_cross_track_m', 'max_heading_deviation_rad')),
                             ('departure', dep, ('independent_error_xy_m', 'independent_error_yaw_rad', 'logged_error_xy_m',
                                                 'rest_error_xy_m', 'rest_error_yaw_rad', 'max_cross_track_m')),
                             ('return', ret, ('return_error_to_true_start_m', 'rest_error_to_true_start_m', 'logged_error_xy_m'))):
            rec[f'{tag}_arrived'] = None if s is None else s['arrived'] == 'True'
            for k in keys:
                rec[f'{tag}_{k}'] = num(s[k]) if s else None
            rec[f'{tag}_xy_verdict'] = s['xy_verdict'] if s else None
            rec[f'{tag}_yaw_verdict'] = s['yaw_verdict'] if s else None
            rec[f'{tag}_vetoes'] = num(s['vetoes']) if s else None
            rec[f'{tag}_duration_s'] = ((int(s['terminal_ns']) - int(s['goal_sent_ns'])) * 1e-9
                                        if s and s['terminal_ns'] not in ('', U) else None)
        rec['vetoes_total'] = sum(num(s['vetoes']) or 0 for s in st)
        A = attempts[eid]
        good = [a for a in A if a['verdict'] == 'pass']
        pick = good[0] if good else (A[-1] if A else None)
        rec['actual_basket_distance_m'] = num(pick['actual_basket_distance_m']) if pick else None
        rec['waited_s'] = num(pick['waited_s']) if pick else None
        rec['wait_max_translation_m'] = num(pick['wait_max_translation_m']) if pick else None
        rec['parking_approx_min_clearance_m'] = num(pick['approx_min_clearance_m']) if pick else None
        rec['parking_clearance_pair'] = pick['approx_clearance_pair'] if pick else None
        # relative placement of the basket in the measured G1 frame (at the parked rest pose, else arrival)
        rec['basket_bearing_deg'] = rec['basket_forward_m'] = rec['basket_left_m'] = None
        if g1 and fin and fin['arrived'] == 'True':
            t = int(fin['rest_ns']) if fin['rest_ns'] not in ('', U) else None
            arr_t = None
            p = truth_at(traj, t) if t else None
            if p is None:
                # arrival stamp: the evaluator has the arrival time only through the stage; use terminal
                arr_t = int(fin['terminal_ns']) if fin['terminal_ns'] not in ('', U) else None
                p = truth_at(traj, arr_t)
            if p:
                bx, by_ = basket_world(p)
                dx, dy = bx - g1[0], by_ - g1[1]
                c, s_ = math.cos(-g1[2]), math.sin(-g1[2])
                fwd, left = c * dx - s_ * dy, s_ * dx + c * dy
                rec['basket_forward_m'], rec['basket_left_m'] = fwd, left
                rec['basket_bearing_deg'] = math.degrees(math.atan2(left, fwd))
                rec['basket_relative_heading_deg'] = math.degrees(wrap(p[2] - g1[2]))
        # SUPPLEMENTARY decomposition of the final position error (descriptive only, never a criterion):
        # absolute error = |truth - goal|; self-localization = |truth - own estimate|; controller residual =
        # |own estimate - goal|; G1-relative = |(truth - G1 true) - (goal - G1 estimate used for the goal)|.
        rec['final_self_localization_error_m'] = rec['final_controller_residual_m'] = None
        rec['final_g1_relative_error_m'] = rec['final_g1_estimate_error_at_goal_m'] = None
        rec['final_decomposition_time'] = None
        if fin and fin['arrived'] == 'True' and fin['goal_world'] not in ('', U):
            goal = js(fin['goal_world'])
            t = int(fin['rest_ns']) if fin['rest_ns'] not in ('', U) else (
                int(fin['terminal_ns']) if fin['terminal_ns'] not in ('', U) else None)
            est = load_est(ev / 'trajectories' / f'{eid}.csv')
            p, q = truth_at(traj, t), truth_at(est, t)
            if goal and p:
                rec['final_decomposition_time'] = 'rest' if fin['rest_ns'] not in ('', U) else 'arrival'
                if q:
                    rec['final_self_localization_error_m'] = math.hypot(p[0] - q[0], p[1] - q[1])
                    rec['final_controller_residual_m'] = math.hypot(q[0] - goal[0], q[1] - goal[1])
                sent = int(fin['goal_sent_ns']) if fin['goal_sent_ns'] not in ('', U) else None
                prior = [x for x in L if sent is not None and int(x['stamp_ns']) <= sent and x['estimate_world'] not in ('', U)]
                g1e = js(prior[-1]['estimate_world']) if prior else None
                if g1 and g1e:
                    rel_true = (p[0] - g1[0], p[1] - g1[1])
                    rel_plan = (goal[0] - g1e[0], goal[1] - g1e[1])
                    rec['final_g1_relative_error_m'] = math.hypot(rel_true[0] - rel_plan[0], rel_true[1] - rel_plan[1])
                    rec['final_g1_estimate_error_at_goal_m'] = math.hypot(g1e[0] - g1[0], g1e[1] - g1[1])
        # mission-level indicators
        mc = rec['mission_checks']
        rec['departure_ok'] = {'pass': True, 'fail': False}.get(mc.get('departure_xy'))
        rec['return_ok'] = {'pass': True, 'fail': False}.get(mc.get('return_to_true_start'))
        rec['independent_parking'] = {'pass': True, 'fail': False, 'not_parked': False}.get(rec['verified_parking'])
        rec['independent_mission'] = {'pass': True, 'fail': False}.get(rec['verified_mission'])
        rec['parked_reached'] = rec['outcome_category'] == 'parked'
        rec['traj'] = traj
        recs.append(rec)
    return recs


# ---- statistics ---------------------------------------------------------------------------------

BINARY = [
    ('reported_complete', 'Reported complete (MISSION_COMPLETE)'),
    ('parked_reached', 'Reached PARKED (mission log)'),
    ('independent_parking', 'Independently verified parking (all FR-07/08 parking checks)'),
    ('independent_mission', 'Independently verified complete mission'),
    ('departure_ok', 'Departure within 0.08 m / 0.12 rad (if parked)'),
    ('return_ok', 'Return within 0.40 m of the true start (if parked)'),
]
CONTINUOUS = [
    ('time_to_detection_s', 'Time to G1 detection [s]'),
    ('g1_position_error_initial_m', 'G1 position error, first estimate [m]'),
    ('g1_position_error_final_m', 'G1 position error, final estimate [m]'),
    ('g1_heading_error_final_rad', 'G1 heading error, final estimate [rad]'),
    ('candidates_last_round', 'Candidates (last planning round)'),
    ('valid_last_round', 'Valid candidates (last planning round)'),
    ('route_requests_max_round', 'Route checks per round (max)'),
    ('planning_round_s_max', 'Planning round duration (max) [s]'),
    ('selected_planned_reach_m', 'Planned basket distance [m]'),
    ('preparking_independent_error_xy_m', 'Pre-parking error at arrival [m]'),
    ('final_independent_error_xy_m', 'Final error at arrival [m]'),
    ('final_independent_error_yaw_rad', 'Final heading error at arrival [rad]'),
    ('final_rest_error_xy_m', 'Final error at rest [m]'),
    ('final_logged_error_xy_m', 'Final error reported by the mission [m]'),
    ('actual_basket_distance_m', 'Actual basket-G1 distance [m]'),
    ('departure_independent_error_xy_m', 'Departure error at arrival [m]'),
    ('return_return_error_to_true_start_m', 'Return distance to the true start at arrival [m]'),
    ('return_rest_error_to_true_start_m', 'Return distance to the true start at rest [m]'),
    ('attempts', 'Parking attempts'),
    ('vetoes_total', 'Motion vetoes'),
    ('approx_min_clearance_whole_run_m', 'Approximate minimum clearance, whole mission [m]'),
    ('sim_end_s', 'Mission duration (simulation time) [s]'),
    ('max_drift_xy_m', 'Map drift at later stationary intervals (max) [m]'),
]


def groups(recs):
    out = {'overall': recs}
    for room in ROOMS:
        out[room] = [r for r in recs if r['room'] == room]
    for k in KEYS:
        out[k] = [r for r in recs if r['scenario_key'] == k]
        for room in ROOMS:
            out[f'{room}/{k}'] = [r for r in recs if r['scenario_key'] == k and r['room'] == room]
    return out


def stats_tables(recs):
    G = groups(recs)
    rows_b, rows_c = [], []
    for g, rr in G.items():
        for key, label in BINARY:
            s = rate([r[key] for r in rr])
            rows_b.append({'group': g, 'indicator': key, 'label': label, 'trials': len(rr), **s})
        for key, label in CONTINUOUS:
            s = describe([r[key] for r in rr])
            rows_c.append({'group': g, 'metric': key, 'label': label, **s})
    cats = []
    for g, rr in G.items():
        cnt = defaultdict(int)
        for r in rr:
            cnt[r['outcome_category']] += 1
        for c, n in sorted(cnt.items()):
            cats.append({'group': g, 'outcome_category': c, 'count': n, 'trials': len(rr)})
    return rows_b, rows_c, cats


def paired(recs):
    """Within each room, start index i: scenario Sk minus S1 for key metrics (descriptive)."""
    out = []
    metrics = ['final_independent_error_xy_m', 'final_rest_error_xy_m', 'g1_position_error_final_m',
               'actual_basket_distance_m', 'sim_end_s', 'return_return_error_to_true_start_m']
    for room in ROOMS:
        for k in KEYS[1:]:
            for m in metrics:
                diffs = []
                for i in range(5):
                    a = next((r for r in recs if r['room'] == room and r['scenario_key'] == 'S1' and r['start_index'] == i), None)
                    b = next((r for r in recs if r['room'] == room and r['scenario_key'] == k and r['start_index'] == i), None)
                    if a and b and a[m] is not None and b[m] is not None:
                        diffs.append(b[m] - a[m])
                s = describe(diffs)
                out.append({'room': room, 'comparison': f'{k} - S1', 'metric': m, 'pairs': s['n'],
                            **{x: s.get(x) for x in ('median', 'min', 'max', 'mean')},
                            'positive': sum(d > 0 for d in diffs), 'negative': sum(d < 0 for d in diffs)})
    return out


# ---- figures ------------------------------------------------------------------------------------

def _style():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 9, 'axes.edgecolor': C_TEXT2, 'axes.labelcolor': C_TEXT, 'xtick.color': C_TEXT2,
                         'ytick.color': C_TEXT2, 'axes.grid': True, 'grid.color': C_GRID, 'grid.linewidth': 0.6,
                         'axes.spines.top': False, 'axes.spines.right': False, 'legend.frameon': False,
                         'savefig.dpi': 200, 'pdf.fonttype': 42})
    return plt


def save(fig, out, name, data_rows=None):
    (out / 'figures').mkdir(parents=True, exist_ok=True)
    fig.savefig(out / 'figures' / f'{name}.pdf', bbox_inches='tight')
    fig.savefig(out / 'figures' / f'{name}.png', bbox_inches='tight')
    if data_rows is not None:
        write_csv(out / 'figures' / f'{name}.csv', data_rows)
    import matplotlib.pyplot as plt
    plt.close(fig)


def strip(ax, recs, key, *, threshold=None, band=None, ylabel='', title=''):
    """Individual observations per scenario, rooms side by side; missing values per room ("n/a A1 B2") below the axis."""
    rows = []
    for j, k in enumerate(KEYS):
        miss = {}
        for dx, room in ((-0.15, 'roomA'), (0.15, 'roomB')):
            vals = [(r[key], r['start_index']) for r in recs if r['scenario_key'] == k and r['room'] == room]
            ok = [v for v, _ in vals if v is not None]
            xs = [j + dx + (i - 2) * 0.03 for (v, i) in vals if v is not None]
            ax.scatter(xs, ok, s=22, color=C_ROOM[room], edgecolor='white', linewidth=0.6, zorder=3,
                       label=ROOMS[room] if j == 0 else None)
            if ok:
                ax.hlines(statistics.median(ok), j + dx - 0.1, j + dx + 0.1, color=C_TEXT, linewidth=1.2, zorder=4)
            miss[room] = sum(v is None for v, _ in vals)
            rows += [{'scenario_key': k, 'room': room, 'start_index': i, key: v} for v, i in vals]
        if any(miss.values()):   # one label per scenario, so narrow panels do not collide
            ax.annotate('n/a ' + ' '.join(f"{'AB'[n]}{miss[rm]}" for n, rm in enumerate(('roomA', 'roomB'))),
                        (j, 0), xycoords=('data', 'axes fraction'), xytext=(0, -40),
                        textcoords='offset points', ha='center', fontsize=7, color=C_TEXT2)
    if threshold is not None:
        ax.axhline(threshold, color=C_BAD, linestyle='--', linewidth=1)
        ax.annotate(f'limit {threshold:g}', (1.0, threshold), xycoords=('axes fraction', 'data'), xytext=(2, 2),
                    textcoords='offset points', fontsize=7, color=C_BAD, ha='right')
    if band is not None:
        ax.axhspan(band[0], band[1], color=C_GOOD, alpha=0.08, zorder=0)
        for b in band:
            ax.axhline(b, color=C_GOOD, linestyle=':', linewidth=1)
    ax.set_xticks(range(4), [KEY_NAMES[k].replace(' + ', '\n+ ') for k in KEYS], fontsize=8)
    ax.set_xlim(-0.6, 3.6)   # all four scenarios, whatever data are present
    ax.set_ylabel(ylabel)
    ax.set_title(title, loc='left', fontsize=10, color=C_TEXT)
    ax.legend(loc='best', fontsize=8, framealpha=0.9, edgecolor='none')   # placed where it covers the fewest points
    return rows


def figures(recs, out, *, setup=None, screenshots=None, world_boxes=None, layouts=None):
    plt = _style()
    import numpy as np
    made = []

    def F(name, fig, rows=None):
        save(fig, out, name, rows)
        made.append(name)

    # 01 matrix
    fig, ax = plt.subplots(figsize=(7, 2.6))
    ax.axis('off')
    cells = [[ROOMS[room]] + [f"{sum(1 for r in recs if r['room'] == room and r['scenario_key'] == k)} / 5" for k in KEYS]
             for room in ROOMS]
    t = ax.table(cellText=cells, colLabels=['Room'] + [KEY_NAMES[k] for k in KEYS], loc='center', cellLoc='center')
    t.scale(1, 1.6)
    ax.set_title('Evaluation matrix: evaluated trials / planned trials per room and scenario', loc='left', fontsize=10)
    F('fig01_matrix', fig, [{'room': c[0], **{k: v for k, v in zip(KEYS, c[1:])}} for c in cells])

    # 02 screenshots montage (actual Isaac renders, unchanged pixels; tiled only)
    if screenshots:
        import matplotlib.image as mpimg
        fig, axs = plt.subplots(2, 4, figsize=(14, 5.6))
        for i, room in enumerate(('parking_demo', 'parking_demo_s2')):
            for j, (k, sc) in enumerate(zip(KEYS, layouts['scenarios'][room])):
                p = Path(screenshots) / f'isaac_{room}_{sc}_g1_topdown.png'
                ax = axs[i][j]
                ax.axis('off')
                if p.exists():
                    ax.imshow(mpimg.imread(str(p)))
                ax.set_title(f"{'Room A' if i == 0 else 'Room B'} {KEY_NAMES[k]}", fontsize=8, loc='left')
        fig.suptitle('Isaac Sim renders (top-down, G1 forward = image up), plan-only sessions', x=0.01, ha='left', fontsize=10)
        F('fig02_scenes_isaac_screenshots', fig)

    # 03 outcomes per scenario and room (counts by category)
    cats = sorted({r['outcome_category'] for r in recs})
    pal = {'parked': C_GOOD, 'conservative_refusal': C_WARN, 'bounded_search_exhaustion': '#f18a59',
           'verified_infeasible_ideal_model': C_NEUTRAL, 'timeout': C_BAD, 'execution_failure': '#8b1a1a',
           'unverifiable': '#bbbbbb'}
    fig, ax = plt.subplots(figsize=(8, 3.4))
    xs, labels, rows = [], [], []
    bottom = defaultdict(float)
    order = [(room, k) for k in KEYS for room in ROOMS]
    for c in cats:
        vals = [sum(1 for r in recs if r['room'] == room and r['scenario_key'] == k and r['outcome_category'] == c)
                for room, k in order]
        ax.bar(range(len(order)), vals, bottom=[bottom[i] for i in range(len(order))], color=pal.get(c, C_NEUTRAL),
               edgecolor='white', linewidth=1.5, label=c.replace('_', ' '))
        for i, v in enumerate(vals):
            bottom[i] += v
        rows += [{'room': o[0], 'scenario_key': o[1], 'category': c, 'count': v} for o, v in zip(order, vals)]
    ax.set_xticks(range(len(order)), [f"{k}\n{'A' if room == 'roomA' else 'B'}" for room, k in order])
    ax.set_ylabel('Trials')
    ax.set_ylim(0, 5.5)
    ax.legend(fontsize=7, ncol=len(cats), loc='upper center', bbox_to_anchor=(0.5, -0.2), frameon=False)
    ax.set_title('Outcome category per scenario and room (selected executions)', loc='left', fontsize=10)
    F('fig03_outcomes', fig, rows)

    # 04 verified indicators by room
    fig, ax = plt.subplots(figsize=(8, 3.2))
    rows = []
    for i, (key, label) in enumerate(BINARY):
        for dx, room in ((-0.18, 'roomA'), (0.18, 'roomB')):
            s = rate([r[key] for r in recs if r['room'] == room])
            if s['rate'] is not None:
                ax.bar(i + dx, s['rate'], width=0.34, color=C_ROOM[room], label=ROOMS[room] if i == 0 else None)
                ax.errorbar(i + dx, s['rate'], yerr=[[max(0.0, s['rate'] - s['ci_low'])], [max(0.0, s['ci_high'] - s['rate'])]], color=C_TEXT,
                            capsize=2, linewidth=0.8)
                ax.annotate(f"{s['k']}/{s['n']}", (i + dx, s['rate']), xytext=(0, 3), textcoords='offset points',
                            ha='center', fontsize=6.5)
            rows.append({'indicator': key, 'room': room, **s})
    ax.set_xticks(range(len(BINARY)), [b[0].replace('_', '\n') for b in BINARY], fontsize=7)
    ax.set_ylim(0, 1.15)
    ax.set_ylabel('Rate (Wilson 95 % CI)')
    ax.legend(fontsize=8)
    ax.set_title('Reported and independently verified indicators by room', loc='left', fontsize=10)
    F('fig04_indicators_by_room', fig, rows)

    # 05 G1 position/heading errors
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
    r1 = strip(axs[0], recs, 'g1_position_error_final_m', ylabel='m', title='G1 position error (final estimate)')
    recs_deg = [dict(r, g1_heading_error_final_deg=None if r['g1_heading_error_final_rad'] is None
                     else math.degrees(abs(r['g1_heading_error_final_rad']))) for r in recs]
    r2 = strip(axs[1], recs_deg, 'g1_heading_error_final_deg', ylabel='deg', title='G1 heading error (final estimate)')
    F('fig05_g1_estimation_errors', fig, r1 + r2)

    # 06 initial vs refined
    fig, ax = plt.subplots(figsize=(4.6, 4.2))
    rows = []
    for room in ROOMS:
        pts = [(r['g1_position_error_initial_m'], r['g1_position_error_final_m']) for r in recs if r['room'] == room
               and r['g1_position_error_initial_m'] is not None and r['g1_position_error_final_m'] is not None]
        if pts:
            ax.scatter(*zip(*pts), color=C_ROOM[room], s=24, label=ROOMS[room], edgecolor='white')
        rows += [{'room': room, 'initial_m': a, 'final_m': b} for a, b in pts]
    lim = max([max(p['initial_m'], p['final_m']) for p in rows] + [0.1]) * 1.1
    ax.plot([0, lim], [0, lim], color=C_NEUTRAL, linewidth=0.8, linestyle='--')
    ax.set_xlim(0, lim); ax.set_ylim(0, lim)
    ax.set_xlabel('First estimate error [m]'); ax.set_ylabel('Final estimate error [m]')
    ax.legend(fontsize=8)
    ax.set_title('G1 position error: initial vs refined', loc='left', fontsize=10)
    F('fig06_g1_initial_vs_refined', fig, rows)

    # 07 final errors against 0.03
    fig, ax = plt.subplots(figsize=(7, 3.4))
    rows = strip(ax, recs, 'final_independent_error_xy_m', threshold=FR['final_xy_m'], ylabel='m',
                 title='Final position error at arrival (independent) vs 0.03 m')
    F('fig07_final_error_vs_limit', fig, rows)

    # 08 arrival vs settled
    fig, ax = plt.subplots(figsize=(4.6, 4.2))
    rows = []
    for room in ROOMS:
        pts = [(r['final_independent_error_xy_m'], r['final_rest_error_xy_m']) for r in recs if r['room'] == room
               and r['final_independent_error_xy_m'] is not None and r['final_rest_error_xy_m'] is not None]
        if pts:
            ax.scatter(*zip(*pts), color=C_ROOM[room], s=24, label=ROOMS[room], edgecolor='white')
        rows += [{'room': room, 'arrival_m': a, 'rest_m': b} for a, b in pts]
    lim = max([max(p['arrival_m'], p['rest_m']) for p in rows] + [0.05]) * 1.1
    ax.plot([0, lim], [0, lim], color=C_NEUTRAL, linewidth=0.8, linestyle='--')
    ax.axvline(FR['final_xy_m'], color=C_BAD, linestyle=':', linewidth=1); ax.axhline(FR['final_xy_m'], color=C_BAD, linestyle=':', linewidth=1)
    ax.set_xlim(0, lim); ax.set_ylim(0, lim)
    ax.set_xlabel('At arrival [m]'); ax.set_ylabel('At rest [m]'); ax.legend(fontsize=8)
    ax.set_title('Final position error: arrival vs rest', loc='left', fontsize=10)
    F('fig08_final_arrival_vs_rest', fig, rows)

    # 09 reported vs independent
    fig, ax = plt.subplots(figsize=(4.6, 4.2))
    rows = []
    for room in ROOMS:
        pts = [(r['final_logged_error_xy_m'], r['final_independent_error_xy_m']) for r in recs if r['room'] == room
               and r['final_logged_error_xy_m'] is not None and r['final_independent_error_xy_m'] is not None]
        if pts:
            ax.scatter(*zip(*pts), color=C_ROOM[room], s=24, label=ROOMS[room], edgecolor='white')
        rows += [{'room': room, 'reported_m': a, 'independent_m': b} for a, b in pts]
    lim = max([max(p['reported_m'], p['independent_m']) for p in rows] + [0.05]) * 1.1
    ax.plot([0, lim], [0, lim], color=C_NEUTRAL, linewidth=0.8, linestyle='--')
    ax.set_xlim(0, lim); ax.set_ylim(0, lim)
    ax.set_xlabel('Reported by the mission (map frame) [m]'); ax.set_ylabel('Independent (ground truth) [m]')
    ax.legend(fontsize=8)
    ax.set_title('Final error: reported vs independent', loc='left', fontsize=10)
    F('fig09_reported_vs_independent', fig, rows)

    # 10 basket distances against bands
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
    r1 = strip(axs[0], recs, 'selected_planned_reach_m', band=FR['effective_reach_m'], ylabel='m',
               title='Planned basket distance vs 0.4951-0.54 m')
    r2 = strip(axs[1], recs, 'actual_basket_distance_m', band=FR['actual_reach_m'], ylabel='m',
               title='Actual basket-G1 distance vs 0.30-0.60 m')
    F('fig10_basket_distances', fig, r1 + r2)

    # 11 relative placement (basket in measured G1 frame)
    fig, ax = plt.subplots(figsize=(4.8, 4.8))
    rows = []
    for room in ROOMS:
        pts = [(r['basket_left_m'], r['basket_forward_m'], r['scenario_key']) for r in recs if r['room'] == room
               and r['basket_left_m'] is not None]
        for x, y, k in pts:
            ax.scatter(-x, y, color=C_ROOM[room], s=24, edgecolor='white')
            ax.annotate(k, (-x, y), xytext=(3, 3), textcoords='offset points', fontsize=6, color=C_TEXT2)
        rows += [{'room': room, 'scenario_key': k, 'basket_right_m': -x, 'basket_forward_m': y} for x, y, k in pts]
    th = np.linspace(0, 2 * np.pi, 200)
    for rad, col in ((FR['actual_reach_m'][0], C_GOOD), (FR['actual_reach_m'][1], C_GOOD)):
        ax.plot(rad * np.cos(th), rad * np.sin(th), color=col, linestyle=':', linewidth=1)
    ax.scatter([0], [0], marker='^', color=C_TEXT, s=40)
    ax.annotate('G1 (facing up)', (0, 0), xytext=(4, -10), textcoords='offset points', fontsize=7)
    ax.set_aspect('equal'); ax.set_xlim(-0.8, 0.8); ax.set_ylim(-0.8, 0.8)
    ax.set_xlabel("to G1's right [m]"); ax.set_ylabel("ahead of G1 [m]")
    for room in ROOMS:
        ax.scatter([], [], color=C_ROOM[room], label=ROOMS[room])
    ax.legend(fontsize=8, loc='lower left')
    ax.set_title('Basket position in the measured G1 frame (parked)', loc='left', fontsize=10)
    F('fig11_relative_placement', fig, rows)

    # 12 directions (selected sector)
    fig, ax = plt.subplots(figsize=(7, 3.2))
    sectors = ['g1_right', 'g1_left', 'g1_rear', 'g1_front', 'g1_other', None]
    rows = []
    for j, k in enumerate(KEYS):
        for dx, room in ((-0.18, 'roomA'), (0.18, 'roomB')):
            rr = [r for r in recs if r['scenario_key'] == k and r['room'] == room]
            b = 0
            for si, s in enumerate(sectors):
                n = sum(1 for r in rr if r['selected_sector'] == s)
                if n:
                    col = ['#257de0', '#f47230', '#00b894', '#6a4ce2', '#ee7fac', '#cccccc'][si]
                    ax.bar(j + dx, n, bottom=b, width=0.34, color=col, edgecolor='white', linewidth=1.5)
                    ax.annotate(str(s or 'none').replace('g1_', ''), (j + dx, b + n / 2), ha='center', va='center',
                                fontsize=6.5, color='white' if s else C_TEXT)
                    b += n
                rows.append({'scenario_key': k, 'room': room, 'sector': s or 'none', 'count': n})
    ax.set_xticks(range(4), [f'{KEY_NAMES[k]}\n(A | B)' for k in KEYS], fontsize=7.5)
    ax.set_ylabel('Trials'); ax.set_ylim(0, 5.5)
    ax.set_title('Selected parking direction (relative to G1)', loc='left', fontsize=10)
    F('fig12_selected_directions', fig, rows)

    # 13 candidates
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
    r1 = strip(axs[0], recs, 'candidates_last_round', ylabel='count', title='Candidates (last planning round)')
    r2 = strip(axs[1], recs, 'valid_last_round', ylabel='count', title='Valid candidates (last planning round)')
    F('fig13_candidates', fig, r1 + r2)

    # 14 route checks and durations
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
    r1 = strip(axs[0], recs, 'route_requests_max_round', threshold=FR['max_route_checks'], ylabel='count',
               title='Route checks per round (max) vs 16')
    r2 = strip(axs[1], recs, 'planning_round_s_max', threshold=10.0, ylabel='s', title='Planning round duration (max) vs 10 s')
    F('fig14_route_checks_and_durations', fig, r1 + r2)

    # 15 trajectories (ground truth) with walls
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.6))
    rows = []
    for ax, room, world in ((axs[0], 'roomA', 'parking_demo'), (axs[1], 'roomB', 'parking_demo_s2')):
        for b in (world_boxes or []):
            if b.z1 < 0.3:
                continue
            poly = b.polygon()
            ax.fill(*zip(*poly), color='#d0d0d0' if b.z1 > 1.5 else '#e8e8e8', linewidth=0)
        cols = {'S1': '#257de0', 'S2': '#f47230', 'S3': '#00b894', 'S4': '#6a4ce2'}
        for r in recs:
            if r['room'] != room or not r['traj']:
                continue
            xs, ys = [p[1] for p in r['traj'][::10]], [p[2] for p in r['traj'][::10]]
            ax.plot(xs, ys, color=cols[r['scenario_key']], linewidth=0.8, alpha=0.8)
        for k, c in cols.items():
            ax.plot([], [], color=c, label=KEY_NAMES[k])
        for k, sc in zip(KEYS, layouts['scenarios'][world]):
            g = layouts['g1'][(world, sc)]
            ax.scatter([g[0]], [g[1]], marker='^', color=C_TEXT, s=30, zorder=5)
        ax.set_aspect('equal'); ax.set_xlim(-6.5, 16.5); ax.set_ylim(-8.5, 2.5)
        ax.set_title(f'{ROOMS[room]}: true robot trajectories (G1 = triangles)', loc='left', fontsize=10)
    axs[0].legend(fontsize=8, ncol=4, loc='upper left', bbox_to_anchor=(0, -0.12), frameon=False)   # below, off the paths
    F('fig15_trajectories', fig)

    # 16 drift and alignment
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
    recs_mm = [dict(r, align_spread_mm=None if r['alignment_spread_xy_m'] is None else r['alignment_spread_xy_m'] * 1000,
                    drift_mm=None if r['max_drift_xy_m'] is None else r['max_drift_xy_m'] * 1000) for r in recs]
    r1 = strip(axs[0], recs_mm, 'align_spread_mm', threshold=10.0, ylabel='mm', title='Initial alignment spread vs 10 mm')
    r2 = strip(axs[1], recs_mm, 'drift_mm', ylabel='mm', title='Map-to-world drift, later stationary intervals (max)')
    F('fig16_alignment_and_drift', fig, r1 + r2)

    # 17 departure and return
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
    r1 = strip(axs[0], recs, 'departure_independent_error_xy_m', threshold=FR.get('departure_xy_m', 0.08), ylabel='m',
               title='Departure error at arrival vs 0.08 m')
    r2 = strip(axs[1], recs, 'return_return_error_to_true_start_m', threshold=FR.get('return_xy_m', 0.40), ylabel='m',
               title='Return: distance to the true start at arrival vs 0.40 m')
    F('fig17_departure_and_return', fig, r1 + r2)

    # 18 durations
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
    r1 = strip(axs[0], recs, 'time_to_detection_s', ylabel='s (simulation)', title='Time to G1 detection')
    r2 = strip(axs[1], recs, 'sim_end_s', ylabel='s (simulation)', title='Mission duration (start to terminal state)')
    F('fig18_durations', fig, r1 + r2)

    # 19 clearance, vetoes and recovery
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
    r1 = strip(axs[0], recs, 'approx_min_clearance_whole_run_m', threshold=0.0, ylabel='m',
               title='Approx. min. clearance, whole mission\n(planar estimate; no contact sensing)')
    r2 = strip(axs[1], recs, 'vetoes_total', ylabel='count', title='Motion vetoes per mission')
    F('fig19_clearance_and_vetoes', fig, r1 + r2)

    # 20 failure categories
    fig, ax = plt.subplots(figsize=(6, 3))
    cnt = defaultdict(int)
    for r in recs:
        if r['outcome_category'] != 'parked' or r['independent_mission'] is not True:
            reason = r['outcome_category'] if r['outcome_category'] != 'parked' else 'parked, mission not verified'
            cnt[reason] += 1
    items = sorted(cnt.items(), key=lambda x: -x[1])
    if items:
        ax.barh([i for i in range(len(items))], [n for _, n in items], color=C_NEUTRAL)
        ax.set_yticks(range(len(items)), [k.replace('_', ' ') for k, _ in items], fontsize=8)
        for i, (_, n) in enumerate(items):
            ax.annotate(str(n), (n, i), xytext=(3, 0), textcoords='offset points', va='center', fontsize=8)
    ax.set_xlabel('Trials')
    ax.set_title('Trials without an independently verified complete mission, by category', loc='left', fontsize=10)
    F('fig20_failure_categories', fig, [{'category': k, 'count': n} for k, n in items])

    # 22 relative errors: actual minus planned basket distance, final heading error at rest
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.4))
    rel = [dict(r, reach_actual_minus_planned_m=None if r['actual_basket_distance_m'] is None or r['selected_planned_reach_m'] is None
                else r['actual_basket_distance_m'] - r['selected_planned_reach_m'],
                final_rest_yaw_deg=None if r['final_rest_error_yaw_rad'] is None else math.degrees(r['final_rest_error_yaw_rad']))
           for r in recs]
    r1 = strip(axs[0], rel, 'reach_actual_minus_planned_m', threshold=0.0, ylabel='m',
               title='Actual minus planned basket distance')
    r2 = strip(axs[1], rel, 'final_rest_yaw_deg', threshold=math.degrees(FR['yaw_rad']), ylabel='deg',
               title='Final heading error at rest vs 0.12 rad')
    F('fig22_relative_errors', fig, r1 + r2)

    # 23 (SUPPLEMENTARY, descriptive): decomposition of the final position error at rest
    fig, axs = plt.subplots(2, 2, figsize=(10, 6.8), sharey=True)
    rows = []
    for ax, key, title in ((axs[0][0], 'final_rest_error_xy_m', 'Absolute final error at rest (truth vs goal)'),
                           (axs[0][1], 'final_self_localization_error_m', 'Robot self-localization error'),
                           (axs[1][0], 'final_controller_residual_m', 'Controller residual (own estimate vs goal)'),
                           (axs[1][1], 'final_g1_relative_error_m', 'G1-relative error')):
        rows += strip(ax, recs, key, threshold=FR['final_xy_m'] if key == 'final_rest_error_xy_m' else None,
                      ylabel='m', title=title)
        ax.set_ylim(bottom=0)
    fig.suptitle('Supplementary, descriptive: components of the final position error (not an evaluation criterion)',
                 x=0.01, ha='left', fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    F('fig23_supplementary_final_error_decomposition', fig, rows)
    return made


def fr_table(ev, selected):
    rows = [r for r in rcsv(ev / 'fr_assessment.csv') if r['execution_id'] in selected]
    out = defaultdict(lambda: defaultdict(int))
    for r in rows:
        st = r['status']
        bucket = 'pass' if st == 'pass' else 'fail' if st == 'fail' else 'not applicable' if st.startswith('not applicable') \
            else 'measured' if st == 'measured' else 'unavailable'
        out[r['fr']][bucket] += 1
    return [{'fr': k, **{b: v.get(b, 0) for b in ('pass', 'fail', 'measured', 'not applicable', 'unavailable')}}
            for k, v in sorted(out.items())]


def fr_figure(frows, out):
    plt = _style()
    fig, ax = plt.subplots(figsize=(8, 3.4))
    cols = {'pass': C_GOOD, 'fail': C_BAD, 'measured': '#257de0', 'not applicable': '#cccccc', 'unavailable': C_WARN}
    for i, r in enumerate(frows):
        left = 0
        for b, c in cols.items():
            if r[b]:
                ax.barh(i, r[b], left=left, color=c, edgecolor='white', linewidth=1.5, label=b if i == 0 else None)
                ax.annotate(str(r[b]), (left + r[b] / 2, i), ha='center', va='center', fontsize=7,
                            color='white' if b in ('pass', 'fail', 'measured') else C_TEXT)
                left += r[b]
    from matplotlib.patches import Patch   # explicit handles: one swatch per bucket, in its own colour
    ax.legend([Patch(color=c) for c in cols.values()], list(cols), fontsize=7, ncol=5, loc='upper center',
              bbox_to_anchor=(0.5, -0.2), frameon=False)
    ax.set_yticks(range(len(frows)), [r['fr'] for r in frows])
    ax.invert_yaxis()
    ax.set_xlabel('Individual FR checks (all selected trials; a trial can contribute several checks)')
    ax.set_title('FR-01..FR-09 check outcomes', loc='left', fontsize=10)
    save(fig, out, 'fig21_functional_requirements', frows)


def write_csv(path, rows):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not rows:
        path.write_text('')
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: (json.dumps(v) if isinstance(v, (dict, list, tuple)) else v) for k, v in r.items()})


def fmt(v, nd=3):
    return '—' if v is None else f'{v:.{nd}f}' if isinstance(v, float) else str(v)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('eval_dir')
    ap.add_argument('out_dir')
    ap.add_argument('--protocol', required=True)
    ap.add_argument('--exec-root', required=True)
    ap.add_argument('--pilots', action='store_true')
    ap.add_argument('--screenshots')
    args = ap.parse_args(argv)
    import batch_runner as br
    import evaluate as ev_mod
    import scene_geometry as sg
    from ridgeback_autonomy.mission import parking_scenarios as ps
    ev, out = Path(args.eval_dir), Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    protocol = br.load_protocol(args.protocol)
    runs = rcsv(ev / 'runs.csv')
    if args.pilots:
        selected = [r['execution_id'] for r in runs if ev_mod.is_pilot_row({**r, 'pilot': r['pilot'] == 'True'})]
        trial_rows = []
    else:
        trial_rows = rcsv(ev / 'trials.csv')
        selected = [t['selected_execution'] for t in trial_rows if t['status'] == 'selected']
    recs = execution_records(ev, args.exec_root, selected)
    data = ps.load(str(common.DEFAULT_SCENARIOS))
    layouts = {'scenarios': {}, 'g1': {}}
    for b in protocol['blocks']:
        names = [br.block_scenarios(protocol, b)[k] for k in KEYS]
        layouts['scenarios'][b['world']] = names
        for n in names:
            g = ps.world_layout(data, n, 'isaac', b['world'])['g1']
            layouts['g1'][(b['world'], n)] = (g['x'], g['y'], math.radians(g['yaw_deg']))
    for r in recs:
        conf = layouts['g1'].get((r['world'], r['scenario']))
        r['g1_configured'] = conf
        r['g1_measured_minus_configured_m'] = (math.hypot(r['g1_measured'][0] - conf[0], r['g1_measured'][1] - conf[1])
                                               if conf and r['g1_measured'] else None)
    flat = [{k: v for k, v in r.items() if k not in ('traj', 'mission_checks')} for r in recs]
    write_csv(out / 'results' / 'runs.csv', flat)
    write_csv(out / 'results' / 'trials.csv', trial_rows)
    b, c, cats = stats_tables(recs)
    write_csv(out / 'tables' / 'rates.csv', b)
    write_csv(out / 'tables' / 'descriptive.csv', c)
    write_csv(out / 'tables' / 'outcome_categories.csv', cats)
    write_csv(out / 'tables' / 'paired_within_room.csv', paired(recs))
    frows = fr_table(ev, set(selected))
    write_csv(out / 'tables' / 'functional_requirements_summary.csv', frows)
    made = figures(recs, out, screenshots=args.screenshots, world_boxes=sg.world_boxes('parking_demo'), layouts=layouts)
    fr_figure(frows, out)
    made.insert(20, 'fig21_functional_requirements')
    json.dump({'selected_executions': selected, 'figures': made, 'mode': 'pilots' if args.pilots else 'benchmark'},
              open(out / 'analysis_manifest.json', 'w'), indent=1)
    print(f'{len(recs)} executions analysed; {len(made)} figures -> {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
