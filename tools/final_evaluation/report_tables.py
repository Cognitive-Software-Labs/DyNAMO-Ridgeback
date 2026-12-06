#!/usr/bin/env python3
"""Markdown and CSV report tables of the Isaac thesis evaluation (pure, read only).

    report_tables.py EVAL_DIR ANALYSIS_DIR OUT_DIR [--planned 40]

EVAL_DIR: evaluator/evaluate.py output (runs.csv with mission_checks, trials.csv). ANALYSIS_DIR:
analyze_isaac_eval.py output (results/runs.csv, tables/*.csv). Writes OUT_DIR/*.md and *.csv:

  T1_headline_rates         reported/parked/verified indicators, overall, per room, per room x scenario
  T2_requirement_checks     every independently verified requirement check (pass / fail / unavailable)
  T3_descriptive            key continuous measures: n, missing, median [IQR], min-max
  T4_trials                 one row per planned trial (selected execution), the key values
  T5_outcome_categories     outcome categories per room and scenario
  T6_paired_within_room     S2/S3/S4 minus S1 at the same start pose (descriptive)
  T7_supplementary_decomposition   final-error components (descriptive only, never a criterion)

Rules (as in the analysis): missing measurements stay missing, never success; k/n with Wilson 95 % intervals
over the trials where the check was measurable; every denominator is stated.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path

U = 'unavailable'
ROOMS = {'roomA': 'A', 'roomB': 'B'}
KEYS = ['S1', 'S2', 'S3', 'S4']
SCEN = {'S1': 'S1 open space', 'S2': 'S2 table', 'S3': 'S3 wall', 'S4': 'S4 right blocked + clutter'}
CHECKS = [   # (mission_checks key, label, requirement)
    ('parking.preparking_xy', 'Pre-parking position at arrival', '≤ 0.08 m'),
    ('parking.preparking_yaw', 'Pre-parking heading at arrival', '≤ 0.12 rad'),
    ('parking.final_at_arrival_xy', 'Final position at arrival (primary)', '≤ 0.03 m'),
    ('parking.final_at_arrival_yaw', 'Final heading at arrival (primary)', '≤ 0.12 rad'),
    ('parking.final_settled_xy', 'Final position after settlement', '≤ 0.03 m'),
    ('parking.final_settled_yaw', 'Final heading after settlement', '≤ 0.12 rad'),
    ('parking.actual_basket_distance', 'Actual basket–G1 distance', '0.30–0.60 m'),
    ('parking.stationary_wait', 'Stationary wait', '≥ 5 s'),
    ('parking.approx_clearance_nonnegative', 'Approx. clearance while parked', '≥ 0 m'),
    ('departure_xy', 'Departure position', '≤ 0.08 m'),
    ('departure_yaw', 'Departure heading', '≤ 0.12 rad'),
    ('return_to_true_start', 'Return to the true start', '≤ 0.40 m'),
    ('attempts_le_3', 'Parking attempts', '≤ 3'),
    ('no_unchecked_continuation', 'No goal after a veto without terminal result and stop', '0'),
    ('no_modelled_penetration_whole_mission', 'Approx. clearance over the whole mission', '≥ 0 m'),
]


def rcsv(p):
    p = Path(p)
    return list(csv.DictReader(open(p, newline=''))) if p.exists() else []


def num(v):
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def wilson(k, n, z=1.959964):
    if not n:
        return None, None
    p, d = k / n, 1 + z * z / n
    c, h = (p + z * z / (2 * n)) / d, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def kn(k, n):
    if not n:
        return '— (0 measurable)'
    lo, hi = wilson(k, n)
    return f'{k}/{n} ({100 * k / n:.0f} %; {100 * lo:.0f}–{100 * hi:.0f})'


def f3(v, nd=3):
    return '—' if v is None else f'{v:.{nd}f}'


def md_table(header, rows):
    out = ['| ' + ' | '.join(header) + ' |', '|' + '|'.join('---' for _ in header) + '|']
    out += ['| ' + ' | '.join(str(c) for c in r) + ' |' for r in rows]
    return '\n'.join(out) + '\n'


def write(out, name, title, note, header, rows):
    (out / f'{name}.md').write_text(f'# {title}\n\n{note}\n\n' + md_table(header, rows))
    with open(out / f'{name}.csv', 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(header)
        w.writerows(rows)


def groups(recs):
    g = {'all trials': recs}
    for room in ROOMS:
        g[f'room {ROOMS[room]}'] = [r for r in recs if r['room'] == room]
    for room in ROOMS:
        for k in KEYS:
            g[f'room {ROOMS[room]} · {SCEN[k]}'] = [r for r in recs if r['room'] == room and r['scenario_key'] == k]
    return g


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('eval_dir')
    ap.add_argument('analysis_dir')
    ap.add_argument('out_dir')
    ap.add_argument('--planned', type=int, default=40)
    a = ap.parse_args(argv)
    ev, an, out = Path(a.eval_dir), Path(a.analysis_dir), Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    recs = rcsv(an / 'results' / 'runs.csv')
    checks = {r['execution_id']: (json.loads(r['mission_checks']) if r.get('mission_checks') else {})
              for r in rcsv(ev / 'runs.csv')}
    for r in recs:
        r['checks'] = checks.get(r['execution_id'], {})
    trials = rcsv(ev / 'trials.csv')
    status = defaultdict(int)
    for t in trials:
        status[t['status']] += 1
    denom = (f'Planned trials: {a.planned}. Trial status: '
             + ', '.join(f'{k} {v}' for k, v in sorted(status.items())) + f'. Selected executions analysed: {len(recs)}.')

    # T1 headline rates
    ind = [('reported_complete', 'Reported complete'), ('parked_reached', 'Reached PARKED'),
           ('independent_parking', 'Verified parking'), ('independent_mission', 'Verified mission')]
    rows = []
    for g, rr in groups(recs).items():
        row = [g, len(rr)]
        for key, _ in ind:
            vals = [{'True': True, 'False': False}.get(r[key]) for r in rr]
            m = [v for v in vals if v is not None]
            row.append(kn(sum(m), len(m)) + (f'; {len(vals) - len(m)} n/a' if len(vals) != len(m) else ''))
        rows.append(row)
    write(out, 'T1_headline_rates', 'Headline indicators',
          denom + ' Cells: k/n (rate; Wilson 95 % interval). "Verified" = independently verified against Isaac '
          'ground truth with the unchanged requirements; a trial that did not park counts as not verified.',
          ['Group', 'Trials'] + [l for _, l in ind], rows)

    # T2 requirement checks
    rows = []
    for key, label, req in CHECKS:
        row = [label, req]
        for g in ('all trials', 'room A', 'room B'):
            rr = groups(recs)[g]
            v = [str(r['checks'].get(key, 'not parked' if not r['checks'] else U)) for r in rr]
            p, f = v.count('pass'), v.count('fail')
            una = len(v) - p - f
            row.append(kn(p, p + f) + (f'; {una} n/a' if una else ''))
        rows.append(row)
    write(out, 'T2_requirement_checks', 'Independently verified requirement checks',
          denom + ' Pass k/n over the trials where the check was measurable (Wilson 95 %); "n/a" = not parked or not '
          'measurable (never counted as pass). Parking checks refer to the best parked attempt.',
          ['Check', 'Requirement', 'All trials', 'Room A', 'Room B'], rows)

    # T3 descriptive
    metrics = [('time_to_detection_s', 'Time to G1 detection [s]'),
               ('g1_position_error_final_m', 'G1 position error, final estimate [m]'),
               ('selected_planned_reach_m', 'Planned basket distance [m]'),
               ('preparking_independent_error_xy_m', 'Pre-parking error at arrival [m]'),
               ('final_independent_error_xy_m', 'Final position error at arrival [m]'),
               ('final_rest_error_xy_m', 'Final position error at rest [m]'),
               ('final_independent_error_yaw_rad', 'Final heading error at arrival [rad]'),
               ('actual_basket_distance_m', 'Actual basket–G1 distance [m]'),
               ('departure_independent_error_xy_m', 'Departure error [m]'),
               ('return_return_error_to_true_start_m', 'Return error to the true start [m]'),
               ('route_requests_max_round', 'Route checks in the largest round'),
               ('planning_round_s_max', 'Longest planning round [s]'),
               ('sim_end_s', 'Mission duration (simulation) [s]'),
               ('approx_min_clearance_whole_run_m', 'Approx. minimum clearance, whole mission [m]')]
    rows = []
    for g in ['all trials', 'room A', 'room B'] + [f'room {ROOMS[r]} · {SCEN[k]}' for r in ROOMS for k in KEYS]:
        rr = groups(recs)[g]
        for key, label in metrics:
            v = [num(r.get(key)) for r in rr]
            ok = sorted(x for x in v if x is not None)
            if not ok:
                rows.append([g, label, 0, len(v), '—', '—', '—'])
                continue
            q = statistics.quantiles(ok, n=4, method='inclusive') if len(ok) > 1 else [ok[0]] * 3
            rows.append([g, label, len(ok), len(v) - len(ok), f3(statistics.median(ok)), f'{f3(q[0])}–{f3(q[2])}',
                         f'{f3(ok[0])}–{f3(ok[-1])}'])
    write(out, 'T3_descriptive', 'Continuous measures',
          denom + ' Observed values only; missing values are counted, never imputed.',
          ['Group', 'Measure', 'n', 'Missing', 'Median', 'IQR', 'Min–max'], rows)

    # T4 trial table
    rows = []
    for r in sorted(recs, key=lambda r: (r['room'], r['scenario_key'], num(r['start_index']) or 0)):
        rows.append([ROOMS.get(r['room'], r['room']), r['scenario_key'], r['start_index'], r['reported_terminal_state'],
                     r['outcome_category'], f3(num(r['time_to_detection_s']), 1), f3(num(r['g1_position_error_final_m'])),
                     r['selected_sector'] or '—', f3(num(r['preparking_independent_error_xy_m'])),
                     f3(num(r['final_independent_error_xy_m'])), f3(num(r['final_rest_error_xy_m'])),
                     f3(num(r['actual_basket_distance_m'])), f3(num(r['departure_independent_error_xy_m'])),
                     f3(num(r['return_return_error_to_true_start_m'])), r['verified_parking'], r['verified_mission']])
    write(out, 'T4_trials', 'Trials (one selected execution per planned trial)',
          denom + ' Errors in metres against Isaac ground truth with the accepted initial alignment.',
          ['Room', 'Scen.', 'Start', 'Reported state', 'Category', 'Detection [s]', 'G1 err', 'Side', 'Pre-park',
           'Final arr.', 'Final rest', 'Basket–G1', 'Departure', 'Return', 'Verified parking', 'Verified mission'], rows)

    # T5 outcome categories
    cats = sorted({r['outcome_category'] for r in recs})
    rows = []
    for g, rr in groups(recs).items():
        rows.append([g, len(rr)] + [sum(r['outcome_category'] == c for r in rr) for c in cats])
    write(out, 'T5_outcome_categories', 'Outcome categories', denom, ['Group', 'Trials'] + cats, rows)

    # T6 paired
    rows = []
    for p in rcsv(an / 'tables' / 'paired_within_room.csv'):
        rows.append([ROOMS.get(p['room'], p['room']), p['comparison'], p['metric'], p['pairs'], f3(num(p['median'])),
                     f"{f3(num(p['min']))}–{f3(num(p['max']))}", f"{p['positive']}/{p['negative']}"])
    write(out, 'T6_paired_within_room', 'Within-room paired differences (same start pose)',
          'Descriptive only (5 start poses per room); no hypothesis test is applied. Positive = larger than S1.',
          ['Room', 'Comparison', 'Measure', 'Pairs', 'Median diff.', 'Min–max', 'Positive/negative'], rows)

    # T7 supplementary decomposition
    comp = [('final_rest_error_xy_m', 'Absolute final error at rest'),
            ('final_self_localization_error_m', 'Robot self-localization error'),
            ('final_controller_residual_m', 'Controller residual (own estimate vs goal)'),
            ('final_g1_estimate_error_at_goal_m', 'G1 estimate error used for the goal'),
            ('final_g1_relative_error_m', 'G1-relative final error')]
    rows = []
    for g in ('all trials', 'room A', 'room B'):
        rr = groups(recs)[g]
        for key, label in comp:
            ok = sorted(x for x in (num(r.get(key)) for r in rr) if x is not None)
            if ok:
                q = statistics.quantiles(ok, n=4, method='inclusive') if len(ok) > 1 else [ok[0]] * 3
                rows.append([g, label, len(ok), f3(statistics.median(ok)), f'{f3(q[0])}–{f3(q[2])}',
                             f'{f3(ok[0])}–{f3(ok[-1])}'])
            else:
                rows.append([g, label, 0, '—', '—', '—'])
    write(out, 'T7_supplementary_decomposition', 'Supplementary: components of the final position error',
          'Descriptive only; not an evaluation criterion and never used for a verdict. Computed at the rest onset of the '
          'final stage: self-localization = |truth − own estimate|, controller residual = |own estimate − goal|, '
          'G1-relative = |(robot − G1)_true − (goal − G1 estimate)_map|.',
          ['Group', 'Component [m]', 'n', 'Median', 'IQR', 'Min–max'], rows)
    print(f'{len(recs)} trials -> {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
