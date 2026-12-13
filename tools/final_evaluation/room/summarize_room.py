#!/usr/bin/env python3
"""Summary tables and plots for single-room executions (development runs or the final campaign).

    summarize_room.py OUT_DIR TRIALS_JSON EVAL_DIR [EVAL_DIR ...] [--planned N]

EVAL_DIR: evaluator outputs (evaluator/evaluate.py) holding runs.csv and localization.csv. TRIALS_JSON: the
trial file the executions came from (category, start, G1 pose). Every execution is listed (attempt ledger);
nothing is dropped. Denominators are explicit:
  * end-to-end: planned trials (--planned, default: trials in the file) -> executed -> evaluable
    (no infrastructure failure) -> mission complete -> final-method task verified;
  * parking-specific: executions in which G1 was acquired (a localized estimate exists), then parked, then
    placement in the physical region / clearance / contact / wait / departure each over the parked count.
Failure stage = the last mission state reached before a failure (from runs.csv).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from collections import Counter, defaultdict
from pathlib import Path

GOOD = 'pass'


def load(eval_dirs):
    runs, loc = [], defaultdict(list)
    for d in eval_dirs:
        d = Path(d)
        if (d / 'runs.csv').exists():
            runs += list(csv.DictReader(open(d / 'runs.csv')))
        if (d / 'localization.csv').exists():
            for r in csv.DictReader(open(d / 'localization.csv')):
                loc[r['execution_id']].append(r)
    return runs, loc


def jload(s, default=None):
    try:
        return json.loads(s) if s else default
    except ValueError:
        return default


def scenario_of(eid):
    """The generated scene of an execution ID (dev runs, batch-runner trials 'pilot_<block>_room_..._r1__x01')."""
    import re
    m = re.search(r'room_(?:devfallback|dev|final)_\d{3}', eid)
    return m.group(0) if m else eid.split('__')[0]


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('out'); ap.add_argument('trials'); ap.add_argument('evals', nargs='+')
    ap.add_argument('--planned', type=int)
    ap.add_argument('--region', help='placement region YAML: draws the planned band and reach edges')
    ap.add_argument('--runs-root', action='append', default=[],
                    help='directory holding <execution_id>/extracted/diagnostics.jsonl (acquisition stages)')
    a = ap.parse_args(argv)
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    trials = {t['trial_id']: t for t in json.load(open(a.trials))['trials']}
    runs, loc = load(a.evals)
    rows = []
    def acquisition(eid):
        """(initially detected, verified parking estimate, first detection s, first verified s) from the mission's
        own diagnostics: detection = the search confirmed G1 or any G1 observation; verified = an observation the
        estimate gate classed 'verified' (body axis, heading, reliable view)."""
        for root in a.runs_root:
            f = Path(root) / eid / 'extracted' / 'diagnostics.jsonl'
            if f.exists():
                ev = [json.loads(l) for l in open(f)]
                t0 = min((e['stamp_ns'] for e in ev if isinstance(e.get('stamp_ns'), int) and e['stamp_ns'] > 0), default=0)
                det = [e['stamp_ns'] for e in ev if e.get('event') == 'target_observed'
                       or (e.get('event') == 'transition' and 'target confirmed' in str(e.get('reason')))]
                ver = [e['stamp_ns'] for e in ev if e.get('event') == 'target_observed' and e.get('estimate_class') == 'verified']
                return (bool(det), bool(ver), round((min(det) - t0) / 1e9, 1) if det else '',
                        round((min(ver) - t0) / 1e9, 1) if ver else '')
        return (None, None, '', '')

    for r in runs:
        eid = r['execution_id']; sc = scenario_of(eid); t = trials.get(sc, {})
        det, ver, t_det, t_ver = acquisition(eid)
        checks = jload(r.get('task_checks_final'), {}) or {}
        metrics = jload(r.get('final_metrics'), {}) or {}
        pl = metrics.get('placement') or {}
        dep = metrics.get('departure') or {}
        last = (loc.get(eid) or [{}])[-1]
        rows.append({
            'execution_id': eid, 'scenario': sc, 'category': (t.get('category', '?') + (t.get('mirror', '') if t.get('mirror') not in (None, '-') else '')),
            'outcome': r.get('outcome_category'), 'infrastructure_failure': r.get('infrastructure_failure'),
            'terminal_state': r.get('reported_terminal_state') or r.get('terminal_state') or r.get('last_state'), 'failure_reason': r.get('failure_reason'),
            'acquired': bool(loc.get(eid)) if det is None else det, 'verified_estimate': ver,
            'first_detection_s': t_det, 'first_verified_estimate_s': t_ver,
            'parked': bool(pl) or r.get('outcome_category') == 'parked',
            'g1_position_error_m': last.get('position_error_m'), 'g1_heading_error_deg':
                (round(math.degrees(float(last['heading_error_rad'])), 2) if last.get('heading_error_rad') not in (None, '', 'None', 'unavailable') else ''),
            'camera_range_m': last.get('camera_range_m'),
            'basket_distance_m': pl.get('distance_m'), 'basket_bearing_deg': pl.get('bearing_deg'), 'side': pl.get('side'),
            'configuration': pl.get('configuration'), 'min_true_clearance_m': metrics.get('min_true_clearance_m'),
            'departure_settled_gap_m': dep.get('settled_end_gap_m'), 'contact_events': r.get('contact_events'),
            **{f'check_{k}': v for k, v in checks.items()},
            'task_verified_final': all(v == GOOD for v in checks.values()) if checks else False,
            'task_verified_current_configuration': (all(v == GOOD for v in checks.values())
                                                    and pl.get('configuration') == 'current') if checks else False,
        })
    keys = sorted({k for r in rows for k in r}, key=lambda k: (not k.startswith(('execution', 'scenario', 'category')), k))
    with open(out / 'executions.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    planned = a.planned or len(trials)
    ev = [r for r in rows if str(r['infrastructure_failure']) != 'True']
    by_cat = defaultdict(list)
    for r in rows:
        by_cat[r['category'][:2]].append(r)
    lines = ['# Single-room executions: summary', '',
             f'Planned trials: {planned}; executions listed: {len(rows)} (every attempt; none dropped).', '',
             '## End-to-end (denominators explicit)', '',
             'Columns: executions (every attempt) -> evaluable (no harness-detected infrastructure failure) -> G1 initially '
             'detected -> verified parking estimate (gate: body axis, heading, reliable view) -> parked -> task verified '
             'unconditionally (all 8 checks; placement reachable with G1 as it stands) and conditionally (all 8 checks; '
             'non-lateral placements accepted on the assumption that G1 turns). Fractions are over evaluable executions.', '',
             '| Category | executions | evaluable | G1 detected | verified estimate | parked | task verified, unconditional | task verified, incl. assumed G1 rotation |',
             '|---|---|---|---|---|---|---|---|']
    for c in sorted(by_cat) + ['all']:
        rs = rows if c == 'all' else by_cat[c]
        e = [r for r in rs if str(r['infrastructure_failure']) != 'True']
        vv = [r for r in e if r['verified_estimate'] is not None]
        lines.append(f"| {c} | {len(rs)} | {len(e)} | {sum(bool(r['acquired']) for r in e)}/{len(e)} | "
                     f"{(str(sum(bool(r['verified_estimate']) for r in vv)) + '/' + str(len(vv))) if vv else 'n/a'} | "
                     f"{sum(r['parked'] for r in e)}/{len(e)} | {sum(r['task_verified_current_configuration'] for r in e)}/{len(e)} | "
                     f"{sum(r['task_verified_final'] for r in e)}/{len(e)} |")
    parked = [r for r in ev if r['parked']]
    lines += ['', f'## Parking-specific (over {len(parked)} parked evaluable executions)', '', '| Check | pass | fail | unavailable |', '|---|---|---|---|']
    for k in sorted({k for r in parked for k in r if k.startswith('check_')}):
        cnt = Counter(('pass' if v == 'pass' else 'fail' if v == 'fail' else 'unavailable') for v in (r.get(k) for r in parked) if v)
        lines.append(f"| {k[6:]} | {cnt['pass']} | {cnt['fail']} | {cnt['unavailable']} |")
    conf = Counter(r['configuration'] for r in parked)
    lines += ['', f"Placement configuration: {dict(conf)} (current = G1 reaches as it stands; requires_g1_rotation = non-lateral, "
              'assumes G1 turns).', '', '## Failures', '']
    for r in rows:
        if r['outcome'] not in ('parked',) or str(r['infrastructure_failure']) == 'True':
            lines.append(f"- {r['execution_id']} ({r['category']}): outcome {r['outcome']}, terminal {r['terminal_state']}, "
                         f"reason {r['failure_reason']}, infrastructure {r['infrastructure_failure']}")
    (out / 'summary.md').write_text('\n'.join(lines) + '\n')
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(6.2, 5.0), subplot_kw={'projection': 'polar'})
        th = [math.radians(d) for d in range(0, 361, 2)]
        region = None
        if a.region:
            import yaml
            region = yaml.safe_load(open(a.region))
            lo = region['planned']['lower_edge_m_informational']; hi = region['planned']['upper_edge_by_bearing_m'][0][1]
            ax.fill_between(th, lo, hi, color='#CC79A7', alpha=0.35, lw=0, label=f'planned band {lo:.3f}-{hi:.3f} m')
            dm = {float(k): v for k, v in region['physical']['d_max_by_bearing_m'].items()}
            ks = sorted(dm)
            import numpy as np
            ax.plot(th, [float(np.interp(abs((math.degrees(t) + 180) % 360 - 180), ks, [dm[k] for k in ks])) for t in th],
                    color='#009E73', lw=1.0, label='reach edge, G1 as it stands')
            ax.plot(th, [region['rotation_assumption']['d_max_m']] * len(th), color='#009E73', lw=0.8, ls=':',
                    label='reach edge if G1 turns')
        style = {'current': ('o', '#0072B2', 'placement, G1 as it stands'),
                 'requires_g1_rotation': ('s', '#E69F00', 'placement, requires G1 to turn'),
                 None: ('X', '#D55E00', 'placement outside the region (fail)')}
        seen = set()
        for r in parked:
            if r['basket_distance_m'] is None:
                continue
            m, col, lab = style.get(r['configuration'], style[None])
            ax.plot(math.radians(float(r['basket_bearing_deg'])), float(r['basket_distance_m']), m, color=col, ms=6,
                    label=None if lab in seen else lab)
            seen.add(lab)
        ax.set_theta_zero_location('N'); ax.set_rlim(0, 0.7); ax.set_rticks([0.2, 0.4, 0.6])
        ax.legend(loc='upper left', bbox_to_anchor=(1.05, 1.0), fontsize=7, frameon=False)
        ax.set_title('True basket centre relative to G1 (G1 heading up; + = G1\'s left)', fontsize=8)
        fig.savefig(out / 'placement_polar.png', dpi=200, bbox_inches='tight'); plt.close(fig)
    except Exception as exc:   # plotting is optional; tables are the evidence
        (out / 'plot_error.txt').write_text(str(exc))
    print((out / 'summary.md').read_text())
    return 0


if __name__ == '__main__':
    sys.exit(main())
