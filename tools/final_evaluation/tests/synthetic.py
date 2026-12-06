"""Synthetic execution folders in the run_eval_mission.sh / extract_run.py layout, with known answers.

World truth = T_world_map ∘ (true map-frame pose). The mission's TF estimate = drift ∘ true pose,
drift being zero before motion and growing afterwards. G1 stands at a known world pose. Every
expected value of the evaluator follows from these definitions. Switches reproduce each
regression case of the Phase 3 review.
"""
from __future__ import annotations

import csv
import json
import math
import shutil
from pathlib import Path

from frames import compose

TOOL = Path(__file__).resolve().parents[1]
MS = 1_000_000


def lerp(a, b, f):
    return tuple(a[i] + f * (b[i] - a[i]) for i in range(3))


def build(root: Path, *, T=(4.6, -2.6, -1.2), final_true_offset=(0.01, 0.0), final_logged_xy=0.012,
          settle_creep=(0.0, 0.0), drift=(0.02, 0.0, 0.01), truth=True, truth_gaps=(), tf=True,
          refusal=None, wait_s=5.2, wait_rotation=0.0, wait_end_key_mismatch=False,
          departure_true_offset=(0.0, 0.0), terminal='MISSION_COMPLETE', include_return=True,
          infrastructure_failure=False, interrupted=False, needs_review=False,
          trial_id='gz_S1_open_space_s00_r1', execution_index=1, pilot=False, legacy=False, diagnostics=True,
          g1_basket_distance=0.52, run_id=None, return_detour=None):
    exec_id = run_id or f'{trial_id}__x{execution_index:02d}'
    run = root / exec_id
    run.mkdir(parents=True)
    ext = run / 'extracted'
    ext.mkdir()
    shutil.copy(TOOL / 'scenarios/parking_scenarios_final_eval_draft.yaml', run / 'scenarios.yaml')
    (run / 'world.txt').write_text('parking_demo\n')
    start, pre = (0.0, 0.0, 0.0), (1.6, 0.0, math.pi)
    fin = (pre[0] - 0.5 * math.cos(pre[2]), pre[1] - 0.5 * math.sin(pre[2]), pre[2])
    fin_true = (fin[0] + final_true_offset[0], fin[1] + final_true_offset[1], fin[2])
    fin_settled = (fin_true[0] + settle_creep[0], fin_true[1] + settle_creep[1], fin[2])
    pre_dep_true = (pre[0] + departure_true_offset[0], pre[1] + departure_true_offset[1], pre[2])
    w0, w1 = 8500, 8500 + int(wait_s * 1000)
    seg = [(0, 2000, start, start), (2000, 6000, start, pre), (6000, 8000, pre, fin_true),
           (8000, 8400, fin_true, fin_settled), (8400, w1, fin_settled, fin_settled),
           (w1, w1 + 1500, fin_settled, pre_dep_true), (w1 + 1500, w1 + 4500, pre_dep_true, start)]
    if return_detour is not None:     # the return passes a map-frame waypoint (still ends at the start)
        via = (return_detour[0], return_detour[1], 0.0)
        seg[-1:] = [(w1 + 1500, w1 + 3000, pre_dep_true, via), (w1 + 3000, w1 + 4500, via, start)]
    if refusal:
        seg = [(0, 4000, start, start)]

    def true_pose(t):
        for a, b, p, q in seg:
            if a <= t <= b:
                pose = lerp(p, q, (t - a) / max(b - a, 1))
                if wait_rotation and w0 <= t <= w1:      # in-place rotation during the wait
                    pose = (pose[0], pose[1], pose[2] + wait_rotation * (t - w0) / max(w1 - w0, 1))
                return pose
        return seg[-1][3]

    def drift_at(t):
        f = 0.0 if t <= 2000 else min(1.0, (t - 2000) / 6000)
        return (drift[0] * f, drift[1] * f, drift[2] * f)

    end = seg[-1][1]
    in_gap = lambda t: any(a <= t <= b for a, b in truth_gaps)
    if truth:
        with open(run / 'gz_truth.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['source', 'sim_ns', 'wall_ns', 'name', 'entity_id', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw', 'yaw'])
            for t in range(0, end + 1, 10):
                if in_gap(t):
                    continue
                p = compose(T, true_pose(t))
                w.writerow(['dynamic_pose', t * MS, t * MS, 'r100_0001/robot', 1, p[0], p[1], 0, 0, 0,
                            math.sin(p[2] / 2), math.cos(p[2] / 2), p[2]])
            fw = compose(T, fin_settled)
            bx, by = fw[0] - 0.28 * math.cos(fw[2]), fw[1] - 0.28 * math.sin(fw[2])
            gx, gy = bx - g1_basket_distance * math.cos(fw[2]), by - g1_basket_distance * math.sin(fw[2])
            for t in range(0, end + 1, 1000):
                w.writerow(['pose', t * MS, t * MS, 'bench_parking_demo_g1', 2, gx, gy, 0.05, 0, 0, 0, 1, 0.0])
    with open(ext / 'clock.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['recv_wall_ns', 'sim_ns'])
        for t in range(0, end + 1, 10):
            w.writerow([t * MS, t * MS])
    if tf:
        with open(ext / 'tf.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['recv_wall_ns', 'stamp_ns', 'parent', 'child', 'x', 'y', 'z', 'yaw'])
            for t in range(0, end + 1, 20):
                d, o = drift_at(t), true_pose(t)
                w.writerow([t * MS, t * MS, 'map', 'odom', d[0], d[1], 0, d[2]])
                w.writerow([t * MS, t * MS, 'odom', 'base_link', o[0], o[1], 0, o[2]])
    with open(ext / 'odom_filtered.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['recv_wall_ns', 'stamp_ns', 'frame', 'x', 'y', 'yaw', 'vx', 'vy', 'wz'])
        for t in range(0, end + 1, 20):
            a, b = true_pose(t), true_pose(t + 20)
            w.writerow([t * MS, t * MS, 'odom', a[0], a[1], a[2], math.hypot(b[0] - a[0], b[1] - a[1]) / 0.02, 0,
                        (b[2] - a[2]) / 0.02])
    for n in ('nav', 'smoothed', 'final'):
        with open(ext / f'cmd_{n}.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['recv_wall_ns', 'stamp_ns', 'vx', 'vy', 'wz'])
            for t in range(0, end + 1, 50):
                w.writerow([t * MS, t * MS, 0.1 if 2000 <= t <= 8000 else 0.0, 0, 0])
    (ext / 'state.jsonl').write_text(json.dumps({'state': 'X'}) + '\n')
    json.dump({'extracted_counts': {}, 'missing_expected': []}, open(ext / 'extract_summary.json', 'w'))
    ev = []

    def e(t, name, **kw):
        ev.append({'event': name, 'stamp_ns': t * MS, 'wall_ns': t * MS, 'monotonic_s': t / 1000.0,
                   'seq': len(ev) + 1, 'planning_round': kw.pop('planning_round', 1), 'route_batch': kw.pop('route_batch', 1),
                   'attempt': kw.pop('attempt', 1), **kw})

    def trans(t, a, b, reason=''):
        e(t, 'transition', previous=a, current=b, reason=reason, attempt=0 if t < 2000 else 1)

    trans(100, 'WAITING_FOR_START_POSE', 'SEARCH_G1', 'start')
    trans(300, 'SEARCH_G1', 'STOPPING_EXPLORATION', 'target confirmed')
    trans(400, 'LOCALIZE_G1', 'G1_LOCALIZED', 'stabilized')
    e(450, 'target_observed', attempt=0, position_map=[0.1, 0.2], heading_yaw_rad=0.1, heading_status='estimated',
      position_source='body_axis', camera_range_m=2.0, depth_frames=5)
    cands = [{'id': '1:0', 'task': [0, 0], 'base': list(fin), 'status': 'valid', 'reason': 'footprint_free',
              'reach_m': 0.52, 'clearance_m': 0.2, 'preference': 'g1_right'}]
    e(500, 'planning_round', attempt=0, target_map=[0.1, 0.2], counts={}, candidates=cands, keepout_radius_m=0.29,
      map={'stamp_ns': 123, 'frame_id': 'map', 'resolution': 0.05, 'width': 4, 'height': 4, 'origin': [0, 0, 0],
           'snapshot': {'published': False, 'error': 'synthetic'}})
    if refusal:
        e(600, 'planning_failure', attempt=0, code=refusal, reason='synthetic')
        trans(700, 'EVALUATING_PARKING_PATHS', 'PARKING_PLANNING_FAILED', refusal)
        terminal = 'PARKING_PLANNING_FAILED'
    else:
        e(540, 'route_evaluation_deadline', attempt=0, timeout_s=10.0, deadline_monotonic_s=10.54)
        e(550, 'route_batch', attempt=0, candidate_ids=['1:0'], size=1, preference='g1_right')
        e(560, 'route_check_request', attempt=0, candidate_id='1:0', request_deadline_monotonic_s=3.56)
        e(800, 'route_check_result', attempt=0, candidate_id='1:0', outcome='valid', reason=None,
          duration_monotonic_s=0.24, duration_sim_s=0.24)
        e(890, 'route_batch_end', attempt=0, batch=1, reason='selection', duration_monotonic_s=0.34)
        route = [list(start), list(pre), list(fin)]
        e(900, 'candidate_selected', attempt=0, candidate_id='1:0', preference='g1_right', final_pose_map=list(fin),
          planned_reach_m=0.52, validated_route_map=route)
        trans(950, 'EVALUATING_PARKING_PATHS', 'PARKING_PATH_FEASIBLE', 'selected')
        trans(2000, 'PARKING_PATH_FEASIBLE', 'NAVIGATING_TO_PREPARKING', 'attempt 1/3')
        e(2000, 'navigation_goal', generation=1, purpose='preparking', goal_map=list(pre), candidate_id='1:0')
        e(6000, 'navigation_terminal', generation=1, ok=True, detail='succeeded', cancelled=False)
        e(6000, 'arrival', generation=1, leg='preparking', goal_map=list(pre), reported_error_xy_m=0.02, reported_error_yaw_rad=0.05)
        trans(6001, 'NAVIGATING_TO_PREPARKING', 'NAVIGATING_TO_PARKING', 'reached')
        e(6001, 'navigation_goal', generation=2, purpose='final', goal_map=list(fin), candidate_id='1:0')
        e(8000, 'navigation_terminal', generation=2, ok=True, detail='succeeded', cancelled=False)
        e(8000, 'arrival', generation=2, leg='parking', goal_map=list(fin), reported_error_xy_m=final_logged_xy,
          reported_error_yaw_rad=0.001)
        trans(8001, 'NAVIGATING_TO_PARKING', 'PARKED', 'final reached')
        e(8500, 'stop_confirmed', context='parked')
        e(8500, 'wait_start', configured_wait_s=5.0, parked_settled_ns=8500 * MS)
        e(w1, 'wait_end', stop_evidence_at_end=True, waited_sim_s=wait_s,
          parked_settled_ns=(1 if wait_end_key_mismatch else 8500 * MS))
        trans(w1 + 1, 'PARKED', 'RETURNING_TO_START', 'wait completed')
        e(w1 + 1, 'navigation_goal', generation=3, purpose='departure_after_parking', goal_map=list(pre),
          departure_route_map=[list(fin), list(pre)])
        e(w1 + 1500, 'navigation_terminal', generation=3, ok=True, detail='succeeded', cancelled=False)
        e(w1 + 1500, 'arrival', generation=3, leg='departure', goal_map=list(pre), reported_error_xy_m=0.07,
          reported_error_yaw_rad=0.004)
        if include_return:
            e(w1 + 1501, 'navigation_goal', generation=4, purpose='return_after_interaction', goal_map=list(start))
            e(w1 + 4500, 'navigation_terminal', generation=4, ok=True, detail='succeeded', cancelled=False)
            e(w1 + 4500, 'arrival', generation=4, leg='start', goal_map=list(start), reported_error_xy_m=0.1,
              reported_error_yaw_rad=2.0)
        trans(w1 + 4501, 'RETURNING_TO_START', terminal, 'end')
    if diagnostics:
        with open(ext / 'diagnostics.jsonl', 'w') as f:
            for x in ev:
                f.write(json.dumps(x) + '\n')
    if legacy:
        (run / 'result.txt').write_text(f'open_space gz {terminal}\n')
        return run, ext, {}
    json.dump({'execution_id': exec_id, 'trial_id': trial_id, 'simulator': 'gz', 'scenario': 'open_space'},
              open(run / 'execution.json', 'w'))
    json.dump({'protocol_entry': {'trial_id': trial_id, 'execution_id': exec_id, 'execution_index': execution_index,
                                  'block': 'gz', 'scenario_key': 'S1', 'scenario': 'open_space', 'start_index': 0,
                                  'pilot': pilot}, 'reproducibility': {'head_commit': 'x'}}, open(run / 'manifest.json', 'w'))
    if not interrupted:
        json.dump({'schema': 'final_eval_result/2', 'execution_id': exec_id, 'trial_id': trial_id, 'simulator': 'gz',
                   'scenario': 'open_space', 'termination': 'terminal_state', 'terminal_state': terminal,
                   'timeout': False, 'interrupted': False, 'infrastructure_failure': None if needs_review else infrastructure_failure,
                   'needs_review': needs_review,
                   'eligible_for_benchmark': not infrastructure_failure and not needs_review}, open(run / 'result.json', 'w'))
    expected = {'T': T, 'final_true_error_m': math.hypot(*final_true_offset), 'basket_distance_m': g1_basket_distance,
                'pre': pre, 'fin': fin}
    return run, ext, expected
