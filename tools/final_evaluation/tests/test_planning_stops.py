"""FR-05 on the exact planning grid, FR-06 request accounting, and stopping measures
(Phase 3 findings 4, 5 and 7)."""
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

import evaluate as ev
import synthetic


# ---- finding 4: FR-05 on the exact planning grid ---------------------------------------------

def grid_round(tmp_path, occupied=((2.0, 0.0),), tamper=False, publish=True):
    res, n, origin = 0.05, 100, (-2.5, -2.5, 0.0)
    data = np.zeros((n, n), np.int16)
    for x, y in occupied:
        data[int((y - origin[1]) / res), int((x - origin[0]) / res)] = 100
    raw = np.ascontiguousarray(data, dtype=np.int8).tobytes()
    md5 = hashlib.md5(raw).hexdigest()
    x = tmp_path / 'x'
    (x / 'planning_grids').mkdir(parents=True)
    stored = data.copy()
    if tamper:
        stored[0, 0] = 100
    np.savez_compressed(x / 'planning_grids' / f'{md5}.npz', data=stored, resolution=res, origin=list(origin),
                        frame_id='map', stamp_ns=5, planning_stamp_ns=6, md5_int8=md5)
    rnd = {'map': {'frame_id': 'map', 'resolution': res, 'width': n, 'height': n, 'origin': list(origin),
                   'snapshot': {'published': publish, 'md5_int8': md5}}, 'target_map': [0.2, 0.0]}
    sel = {'final_pose_map': [1.0, 0.0, 0.0]}
    return SimpleNamespace(x=x), rnd, sel


def test_fr05_three_criteria_on_the_verified_exact_grid(tmp_path):
    run, rnd, sel = grid_round(tmp_path)
    r = ev.fr05_exact(run, rnd, sel)
    assert r['grid_identity'] == 'pass'
    assert r['fr05_no_nonfree_cells'] == 'pass' and r['fr05_occupied_center_clearance'] == 'pass'
    assert r['g1_reference_gap_m'] == pytest.approx(1.0 - 0.4851 - 0.2, abs=1e-3)
    assert r['fr05_g1_reference_gap'] == 'pass'


def test_fr05_each_criterion_fails_independently(tmp_path):
    run, rnd, sel = grid_round(tmp_path, occupied=((1.53, 0.0),))     # 0.05 m in front of the footprint
    r = ev.fr05_exact(run, rnd, sel)
    assert r['fr05_occupied_center_clearance'] == 'fail' and r['fr05_g1_reference_gap'] == 'pass'
    run2, rnd2, sel2 = grid_round(tmp_path / 'b')
    rnd2['target_map'] = [0.4, 0.0]                                    # G1 reference 0.11 m from the footprint
    assert ev.fr05_exact(run2, rnd2, sel2)['fr05_g1_reference_gap'] == 'fail'
    run3, rnd3, sel3 = grid_round(tmp_path / 'c', occupied=((1.0, 0.0),))   # occupied cell under the footprint
    assert ev.fr05_exact(run3, rnd3, sel3)['fr05_no_nonfree_cells'] == 'fail'


def test_fr05_unavailable_without_a_verified_identical_grid(tmp_path):
    run, rnd, sel = grid_round(tmp_path, tamper=True)
    r = ev.fr05_exact(run, rnd, sel)
    assert r['grid_identity'].startswith('fail') and r['fr05_g1_reference_gap'].startswith('unavailable')
    run2, rnd2, sel2 = grid_round(tmp_path / 'b', publish=False)
    r2 = ev.fr05_exact(run2, rnd2, sel2)
    assert all(v.startswith('unavailable') for k, v in r2.items() if k.startswith('fr05'))


# ---- finding 5: FR-06 accounting ------------------------------------------------------------------

def edit_diag(ext, fn):
    rows = [json.loads(l) for l in (ext / 'diagnostics.jsonl').read_text().splitlines()]
    rows = fn(rows)
    for i, r in enumerate(rows):
        r['seq'] = i + 1
    (ext / 'diagnostics.jsonl').write_text('\n'.join(json.dumps(r) for r in rows) + '\n')


def plan_row(tmp_path, fn):
    run, ext, _ = synthetic.build(tmp_path / 'runs')
    edit_diag(ext, fn)
    return ev.planning_rows(ev.Run(run))[0]


def test_fr06_nominal_round(tmp_path):
    p = plan_row(tmp_path, lambda r: r)
    assert p['fr06_route_checks_le_16'] == 'pass' and p['fr06_batch_le_6'] == 'pass'
    assert p['fr06_request_timeout'] == 'pass' and p['fr06_route_evaluation_deadline'] == 'pass'
    assert p['route_check_effort_s'] == pytest.approx(0.24) and p['batch_durations_s'] == [0.34]


def test_fr06_missing_result_is_unavailable_not_compliant(tmp_path):
    def add(rows):
        i = next(k for k, r in enumerate(rows) if r['event'] == 'route_check_request')
        extra = dict(rows[i], candidate_id='1:9')
        return rows[:i + 1] + [extra] + rows[i + 1:]
    p = plan_row(tmp_path, add)
    assert p['unaccounted_requests'] == 1 and p['fr06_request_timeout'].startswith('unavailable')


def test_fr06_late_completion_and_deadline_violations_fail(tmp_path):
    def late(rows):
        for r in rows:
            if r['event'] == 'route_check_result':
                r['duration_monotonic_s'] = 3.5
            if r['event'] == 'candidate_selected':
                r['monotonic_s'] = 11.0                    # after the 10.54 s route-evaluation deadline
        return rows
    p = plan_row(tmp_path, late)
    assert p['fr06_request_timeout'] == 'fail' and p['fr06_route_evaluation_deadline'] == 'fail'


def test_fr06_oversized_batch_and_too_many_checks_fail(tmp_path):
    def big(rows):
        for r in rows:
            if r['event'] == 'route_batch':
                r['size'] = 7
        i = next(k for k, r in enumerate(rows) if r['event'] == 'route_check_request')
        reqs = [dict(rows[i], candidate_id=f'1:{k}') for k in range(20)]
        res = [dict(next(r for r in rows if r['event'] == 'route_check_result'), candidate_id=f'1:{k}') for k in range(20)]
        return rows[:i] + reqs + res + rows[i + 2:]
    p = plan_row(tmp_path, big)
    assert p['fr06_batch_le_6'] == 'fail' and p['fr06_route_checks_le_16'] == 'fail'


def test_timeout_enforcement_and_cancellation_latency(tmp_path):
    def timeout(rows):
        for r in rows:
            if r['event'] == 'route_check_result':
                r.update(outcome='timeout_enforced', monotonic_s=3.66)
        i = next(k for k, r in enumerate(rows) if r['event'] == 'route_check_result')
        cancel = dict(rows[i], event='route_check_cancel_request', monotonic_s=3.6)
        return rows[:i] + [cancel] + rows[i:]
    p = plan_row(tmp_path, timeout)
    assert p['timeout_enforcement_latency_s'] == [pytest.approx(0.10)]
    assert p['cancellation_latency_s'] == [pytest.approx(0.06)]


# ---- finding 7: stopping and standstill -------------------------------------------------------------

def veto_at(rows, t_ms, generation=2):
    v = {'event': 'motion_veto', 'stamp_ns': t_ms * 1_000_000, 'monotonic_s': t_ms / 1000, 'attempt': 1,
         'generation': generation, 'context': 'parking_leg', 'reason': 'lidar_obstacle_in_stopping_path',
         'inputs_from_this_check': True, 'scan_age_s': 0.04, 'nearest_return_m': 0.07, 'g1_gap_m': 0.3}
    i = next(k for k, r in enumerate(rows) if r['stamp_ns'] > v['stamp_ns'])
    return rows[:i] + [v] + rows[i:]


def test_standstill_is_sustained_and_bounded_by_the_next_goal(tmp_path):
    run, ext, _ = synthetic.build(tmp_path / 'runs')
    edit_diag(ext, lambda r: veto_at(r, 7000))
    s = ev.stop_rows(ev.Run(run))[0]
    assert s['speed_at_decision_mps'] > 0.1
    assert s['first_low_speed_s'] == pytest.approx(1.0, abs=0.03)            # the robot reached its goal at 8.0 s
    assert s['confirmed_standstill_s'] == pytest.approx(1.0, abs=0.03)
    assert s['path_length_m'] >= s['net_translation_m'] > 0.2
    assert s['scan_inputs'] == 'from this check' and s['scan_age_s'] == 0.04


def test_rotation_prevents_standstill_and_a_later_movement_is_never_used(tmp_path):
    run, ext, _ = synthetic.build(tmp_path / 'runs', wait_rotation=0.2)
    edit_diag(ext, lambda r: veto_at(r, 9000, generation=2))
    s = ev.stop_rows(ev.Run(run))[0]
    assert s['first_low_speed_s'] is None or s['confirmed_standstill_s'] is None
    assert s['confirmed_standstill_s'] is None and s['standstill_reason'].startswith('unavailable')


def test_stale_scan_inputs_are_labelled(tmp_path):
    run, ext, _ = synthetic.build(tmp_path / 'runs')

    def stale(rows):
        rows = veto_at(rows, 7000)
        for r in rows:
            if r['event'] == 'motion_veto':
                r.update(inputs_from_this_check=False, reason='lidar_stale: /scan')
        return rows
    edit_diag(ext, stale)
    s = ev.stop_rows(ev.Run(run))[0]
    assert s['scan_inputs'].startswith('stale') and s['scan_age_s'] is None


# ---- pre-pilot check, point 1: the shared route-evaluation deadline (072a976) --------------------
# Synthetic round: deadline record at monotonic 0.54 s (deadline 10.54 s, timeout 10 s), request
# '1:0' at 0.56 s (request deadline 3.56 s), result 0.80 s, selection 0.90 s.

def _ev(rows, name):
    return next(r for r in rows if r['event'] == name)


def _insert_after(rows, name, new):
    i = max(k for k, r in enumerate(rows) if r['event'] == name)
    return rows[:i + 1] + new + rows[i + 1:]


def _end_with_failure(rows, code, at_s):
    rows = [r for r in rows if r['event'] != 'candidate_selected']
    res = _ev(rows, 'route_check_result')
    fail = dict(res, event='planning_failure', code=code, reason='synthetic', monotonic_s=at_s,
                stamp_ns=res['stamp_ns'] + 1)
    for k in ('candidate_id', 'outcome', 'duration_monotonic_s', 'duration_sim_s'):
        fail.pop(k, None)
    return _insert_after(rows, 'route_check_result', [fail])


def test_an_individual_request_timeout_is_not_a_round_deadline_failure(tmp_path):
    def request_timeout(rows):
        res = _ev(rows, 'route_check_result')
        res.update(outcome='timeout_enforced', monotonic_s=3.66, duration_monotonic_s=3.10)
        return _end_with_failure(rows, 'planner_timeout', 3.66)
    p = plan_row(tmp_path, request_timeout)
    assert p['planner_timeout_cause'] == 'request_timeout'
    assert p['fr06_route_evaluation_deadline'].startswith('not applicable')       # not 'fail'
    assert p['timeout_enforcement_latency_s'] == [pytest.approx(0.10)]


def test_round_deadline_expiry_with_a_request_in_flight_is_enforcement(tmp_path):
    def expiry(rows):
        _ev(rows, 'route_check_result')['outcome'] = 'rejected'        # no feasible route in hand
        req = _ev(rows, 'route_check_request')
        res = _ev(rows, 'route_check_result')
        second = [dict(req, candidate_id='1:1', monotonic_s=9.0, request_deadline_monotonic_s=12.0,
                       stamp_ns=res['stamp_ns'] + 1),
                  dict(res, candidate_id='1:1', outcome='timeout_enforced', monotonic_s=10.6,
                       duration_monotonic_s=1.6, stamp_ns=res['stamp_ns'] + 2)]
        rows = _insert_after(rows, 'route_check_result', second)
        return _end_with_failure(rows, 'planner_timeout', 10.6)
    p = plan_row(tmp_path, expiry)
    assert p['planner_timeout_cause'] == 'round_deadline' and p['fr06_route_evaluation_deadline'] == 'pass'
    assert p['round_deadline_enforcement_latency_s'] == pytest.approx(0.06)
    # by design: without a route in hand a check may start with less than 3 s left
    assert p['checks_started_with_less_than_a_request_timeout_left'] == ['1:1']
    assert p['fr06_no_check_started_past_the_deadline_with_a_route_in_hand'] == 'pass'


def test_a_planner_timeout_with_no_expired_limit_fails(tmp_path):
    p = plan_row(tmp_path, lambda rows: _end_with_failure(rows, 'planner_timeout', 2.0))
    assert p['planner_timeout_cause'] == 'unexplained' and p['fr06_route_evaluation_deadline'] == 'fail'


def test_the_deadline_renewed_after_motion_settlement_is_the_one_in_force(tmp_path):
    def renewed(rows):
        d = _ev(rows, 'route_evaluation_deadline')
        rows = _insert_after(rows, 'route_evaluation_deadline', [dict(
            d, context='renewed: post-planning motion settled', monotonic_s=2.0, deadline_monotonic_s=12.0, stamp_ns=d['stamp_ns'] + 1)])
        _ev(rows, 'candidate_selected')['monotonic_s'] = 11.0               # after the first deadline only
        return rows
    p = plan_row(tmp_path, renewed)
    assert p['route_deadline_records'] == 2 and p['route_deadline_renewed'] is True
    assert p['fr06_route_evaluation_deadline'] == 'pass'


def test_time_before_route_evaluation_counts_inside_the_window(tmp_path):
    def geometry(rows):
        _ev(rows, 'route_evaluation_deadline')['monotonic_s'] = 0.80     # deadline anchored at 0.54 s
        return rows
    p = plan_row(tmp_path, geometry)
    assert p['before_route_evaluation_s'] == pytest.approx(0.26)
    assert p['route_window_used_s'] == pytest.approx(0.36) and p['route_evaluation_s'] == pytest.approx(0.10)


def test_a_check_started_past_the_deadline_with_a_route_in_hand_fails(tmp_path):
    def late(rows):
        req, res = _ev(rows, 'route_check_request'), _ev(rows, 'route_check_result')
        return _insert_after(rows, 'route_check_result', [
            dict(req, candidate_id='1:1', monotonic_s=8.0, request_deadline_monotonic_s=11.0, stamp_ns=res['stamp_ns'] + 1),
            dict(res, candidate_id='1:1', outcome='rejected', monotonic_s=8.3, stamp_ns=res['stamp_ns'] + 2)])
    p = plan_row(tmp_path, late)
    assert p['checks_started_past_the_deadline_with_a_route_in_hand'] == ['1:1']
    assert p['fr06_no_check_started_past_the_deadline_with_a_route_in_hand'] == 'fail'
