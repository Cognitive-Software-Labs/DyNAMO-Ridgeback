#!/usr/bin/env python3
"""Write EXECUTION_DIR/result.json once, from the run script's termination and the integrity check.

Classification (see run_eval_mission.sh):
  interrupted                      -> interrupted, not an infrastructure failure, never eligible
  smoke_test                       -> SMOKE_TEST=1: nothing was launched; never an execution of a trial
  orchestration/recorder failures  -> infrastructure_failure = true
  startup_failed                   -> infrastructure_failure = true (startup prerequisites failed
                                      before any mission state: no mission outcome exists)
  launch_exited (no terminal state)-> infrastructure_failure = null, needs_review = true
  terminal_state / sim_limit / wall_limit
                                   -> infrastructure_failure = true only if extraction failed or the
                                      integrity check found recording problems; otherwise false
A mission failure is never made an infrastructure failure because later stages did not occur:
integrity.py checks completeness relative to the stages that did occur.

Two separate flags (result schema 3):
  mission_outcome     a genuine mission outcome (success or failure) with a complete recording: it
                      completes its trial and is never repeated. True for pilot executions too.
  benchmark_eligible  mission_outcome AND not a pilot (manifest pilot flag) AND not a smoke test:
                      only these may enter final benchmark statistics (the evaluator also checks
                      the pilot identity independently).
Results of schema 2 carried one ambiguous flag, eligible_for_benchmark, meaning mission_outcome.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
import time
from pathlib import Path

INFRASTRUCTURE_TERMS = {'workstation_busy', 'manifest_failed', 'snapshot_failed', 'recorder_failed',
                        'truth_logger_failed', 'sim_watch_failed', 'recorder_crashed', 'truth_logger_crashed',
                        'sim_watch_crashed', 'startup_failed'}
TIMEOUT_TERMS = {'sim_limit', 'wall_limit'}
TERMINAL = re.compile(r'-> (MISSION_COMPLETE|MISSION_FAILED|PARKING_PLANNING_FAILED|PARKING_EXECUTION_FAILED|'
                      r'MOTION_SETTLEMENT_FAILED)')


def classify(term, post_rc, integrity_rc):
    """(infrastructure_failure, needs_review, reasons) - pure, unit-tested."""
    reasons = []
    if term == 'interrupted':
        return False, False, ['interrupted']
    if term == 'smoke_test':
        return None, False, ['smoke test: no mission was launched; never a benchmark execution']
    if term in INFRASTRUCTURE_TERMS:
        return True, False, [term]
    if term == 'launch_exited':
        return None, True, ['stack exited without a terminal mission state (simulator or software crash)']
    if post_rc not in ('0', 'skipped'):
        reasons.append(f'extraction failed (exit {post_rc})')
    if integrity_rc not in ('0',):
        reasons.append('recording integrity problems' if integrity_rc == '1' else f'integrity check not run ({integrity_rc})')
    return (True, False, reasons) if reasons else (False, False, [])


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    for a in ('termination', 'detail', 't0', 'post-rc', 'integrity-rc', 'watch-code', 'execution-id', 'trial-id',
              'simulator', 'scenario'):
        ap.add_argument(f'--{a}', default='')
    for a in ('crash-recorder', 'crash-truth', 'crash-watch'):
        ap.add_argument(f'--{a}', type=int, default=0)
    args = ap.parse_args(argv)
    d = Path(args.dir)
    try:
        watch = json.load(open(d / 'sim_watch.json'))
    except (OSError, ValueError):
        watch = {}
    terminal = watch.get('terminal_state')
    if terminal is None and (d / 'console.log').exists():
        found = TERMINAL.findall((d / 'console.log').read_text(errors='replace'))
        terminal = found[-1] if found else None
    try:
        integrity = json.load(open(d / 'integrity.json'))
    except (OSError, ValueError):
        integrity = None
    try:
        pilot = bool(json.load(open(d / 'manifest.json')).get('pilot'))
    except (OSError, ValueError, AttributeError):
        pilot = None   # unknown: never benchmark-eligible
    infra, review, reasons = classify(args.termination, args.post_rc, args.integrity_rc)
    interrupted = args.termination == 'interrupted'
    mission_outcome = (not interrupted) and infra is False and not review and args.termination != 'smoke_test'
    result = {
        'schema': 'final_eval_result/3', 'execution_id': args.execution_id, 'trial_id': args.trial_id,
        'simulator': args.simulator, 'scenario': args.scenario,
        'termination': args.termination, 'detail': args.detail, 'terminal_state': terminal,
        'last_state': watch.get('last_state'), 'timeout': args.termination in TIMEOUT_TERMS,
        'interrupted': interrupted, 'infrastructure_failure': infra, 'needs_review': review,
        'classification_reasons': reasons,
        'crashes': {'recorder': bool(args.crash_recorder), 'truth_logger': bool(args.crash_truth),
                    'sim_watch': bool(args.crash_watch), 'sim_watch_exit_code': args.watch_code},
        'post_processing_rc': args.post_rc, 'integrity_rc': args.integrity_rc,
        'integrity_ok': None if integrity is None else integrity.get('ok'),
        'integrity_problems': None if integrity is None else integrity.get('problems'),
        'sim_elapsed_s': (None if watch.get('first_sim_ns') is None else (watch['last_sim_ns'] - watch['first_sim_ns']) * 1e-9),
        'wall_elapsed_s': time.time() - float(args.t0) if args.t0 else None,
        'smoke_test': args.termination == 'smoke_test',
        'pilot': pilot,
        'mission_outcome': mission_outcome,
        'benchmark_eligible': mission_outcome and pilot is False,
        'finalized_wall_s': time.time(),
    }
    tmp = d / 'result.json.tmp'
    json.dump(result, open(tmp, 'w'), indent=1)
    os.replace(tmp, d / 'result.json')
    return 0


if __name__ == '__main__':
    sys.exit(main())
