"""Geometry, batch runner, run script, result classification, integrity and reproducibility
(Phase 3 findings 2, 3 and 9)."""
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

import batch_runner as br
import scene_geometry as sg
from common import REPO, TOOL_DIR

PROTOCOL = TOOL_DIR / 'protocol/final_eval_protocol_draft.yaml'


# ---- geometry ----------------------------------------------------------------------------------

def test_signed_distances_report_penetration_as_negative():
    a = sg.rect(0, 0, 0, 1, 1)
    assert sg.convex_signed_distance(a, sg.rect(1.5, 0, 0, 1, 1)) == pytest.approx(0.5)
    assert sg.convex_signed_distance(a, sg.rect(0.8, 0, 0, 1, 1)) == pytest.approx(-0.2)
    assert sg.convex_signed_distance(a, sg.rect(0, 0, math.pi / 4, 0.5, 0.5)) < 0
    assert sg.polygon_disc_signed_distance(a, (1.0, 0.0), 0.19) == pytest.approx(0.5 - 0.19)
    assert sg.polygon_disc_signed_distance(a, (0.0, 0.0), 0.19) < 0


def test_parking_footprint_and_hospital_geometry():
    assert sg.parking_footprint()[:, 0].min() == pytest.approx(-0.4851, abs=1e-4)
    names = [b.name for b in sg.world_boxes('parking_demo')]
    assert any('chair_s1_a' in n for n in names) and any('wall_south' in n for n in names)


# ---- trials, executions and the batch loop ------------------------------------------------------

def protocol(**over):
    p = br.load_protocol(PROTOCOL)
    p.update(over)
    return p


def test_plan_has_40_unique_interleaved_trials_with_paired_start_poses():
    trials = br.plan_trials(protocol())
    assert len(trials) == 40 and len({t['trial_id'] for t in trials}) == 40
    for i in range(0, 40, 4):
        block = trials[i:i + 4]
        assert len({t['scenario_key'] for t in block}) == 4 and len({t['start_index'] for t in block}) == 1
    pilots = br.plan_trials(protocol(), pilot=True)
    assert len(pilots) == 4 and all(t['trial_id'].startswith('pilot_') for t in pilots)


def test_isaac_block_uses_noise_seeds_and_a_pairing_index():
    p = protocol()
    for b in p['blocks']:
        b['enabled'] = True
    isaac = [t for t in br.plan_trials(p) if t['simulator'] == 'isaac']
    assert len(isaac) == 40 and all(t['start_pose'] is None and t['noise_seed'] in range(1, 11) for t in isaac)
    env, _ = br.command(p, PROTOCOL, isaac[0], Path('/x') / f"{isaac[0]['trial_id']}__x01")
    assert 'START_X' not in env and env['NOISE_SEED'] == str(isaac[0]['noise_seed'])
    assert json.loads(env['PROTOCOL_ENTRY'])['execution_index'] == 1


FAKE = r'''
import json, os, sys, pathlib
d = pathlib.Path(sys.argv[-1]); d.mkdir(parents=True)
plan = json.load(open(os.environ['FAKE_PLAN']))
kind = plan.get(d.name, 'eligible')
json.dump({'execution_id': d.name}, open(d / 'execution.json', 'w'))
if kind == 'interrupt':
    sys.exit(130)                      # killed before result.json
r = {'execution_id': d.name, 'trial_id': os.environ['TRIAL_ID'], 'interrupted': False, 'needs_review': False,
     'infrastructure_failure': False, 'eligible_for_benchmark': True, 'termination': 'terminal_state'}
if kind == 'infra':
    r.update(infrastructure_failure=True, eligible_for_benchmark=False, termination='recorder_crashed')
if kind == 'review':
    r.update(infrastructure_failure=None, needs_review=True, eligible_for_benchmark=False, termination='launch_exited')
if kind == 'mission_fail':
    r.update(terminal_state='MISSION_FAILED')
json.dump(r, open(d / 'result.json', 'w'))
'''


def fake_runner(tmp_path, plan):
    script = tmp_path / 'fake.py'
    script.write_text(FAKE)
    (tmp_path / 'plan.json').write_text(json.dumps(plan))
    calls = []

    def run(cmd, cwd=None, env=None):
        calls.append(cmd[-1])
        subprocess.run([sys.executable, '-B', str(script), cmd[-1]], env={**env, 'FAKE_PLAN': str(tmp_path / 'plan.json')})
    return run, calls


def two_trials():
    return br.plan_trials(protocol())[:2]


def test_infrastructure_failures_are_replaced_until_the_limit_across_sessions(tmp_path):
    trials, root = two_trials(), tmp_path / 'root'
    t0 = trials[0]['trial_id']
    run, calls = fake_runner(tmp_path, {f'{t0}__x01': 'infra', f'{t0}__x02': 'interrupt', f'{t0}__x03': 'eligible'})
    assert br.run_trials(protocol(), PROTOCOL, trials[:1], root, revalidate=lambda n: [], run=run) == 0
    assert calls and [Path(c).name for c in calls] == [f'{t0}__x01', f'{t0}__x02']      # retries = 1: two executions
    assert br.trial_state(root, t0, 1)[0] == 'exhausted'
    # a resumed session does not start a third execution
    run2, calls2 = fake_runner(tmp_path, {})
    br.run_trials(protocol(), PROTOCOL, trials[:1], root, revalidate=lambda n: [], run=run2)
    assert calls2 == []
    ledger = list(csv.DictReader(open(root / 'ledger.csv')))
    assert [r['execution_id'] for r in ledger] == [f'{t0}__x01', f'{t0}__x02']             # each exactly once
    assert ledger[1]['status'] == 'interrupted_unrecorded'


def test_a_mission_failure_is_final_and_never_repeated(tmp_path):
    trials, root = two_trials(), tmp_path / 'root'
    t0 = trials[0]['trial_id']
    run, calls = fake_runner(tmp_path, {f'{t0}__x01': 'mission_fail'})
    br.run_trials(protocol(), PROTOCOL, trials[:1], root, revalidate=lambda n: [], run=run)
    br.run_trials(protocol(), PROTOCOL, trials[:1], root, revalidate=lambda n: [], run=run)
    assert [Path(c).name for c in calls] == [f'{t0}__x01']
    state, sel, _ = br.trial_state(root, t0, 1)
    assert state == 'done' and sel.name == f'{t0}__x01'


def test_unreviewed_stack_exit_blocks_the_trial_until_review(tmp_path):
    trials, root = two_trials(), tmp_path / 'root'
    t0 = trials[0]['trial_id']
    run, calls = fake_runner(tmp_path, {f'{t0}__x01': 'review'})
    br.run_trials(protocol(), PROTOCOL, trials[:1], root, revalidate=lambda n: [], run=run)
    assert br.trial_state(root, t0, 1)[0] == 'needs_review' and len(calls) == 1
    (root / f'{t0}__x01' / 'review.json').write_text(json.dumps({'classification': 'infrastructure'}))
    br.run_trials(protocol(), PROTOCOL, trials[:1], root, revalidate=lambda n: [], run=run)
    assert [Path(c).name for c in calls] == [f'{t0}__x01', f'{t0}__x02']
    assert br.trial_state(root, t0, 1)[0] == 'done'


def test_revalidation_failure_stops_before_any_execution(tmp_path):
    run, calls = fake_runner(tmp_path, {})
    rc = br.run_trials(protocol(), PROTOCOL, two_trials(), tmp_path / 'root',
                       revalidate=lambda n: ['frozen configuration changed: head_commit'], run=run)
    assert rc == 2 and calls == []


def test_execute_mode_refuses_without_approval():
    assert br.main([str(PROTOCOL), 'execute']) == 2


# ---- reproducibility ------------------------------------------------------------------------------

def test_revision_resolution_accepts_tags_branches_and_commits():
    import reproducibility as rp
    head = rp.resolve_commit('HEAD')
    assert head and len(head) == 40
    branch = subprocess.run(['git', 'rev-parse', '--abbrev-ref', 'HEAD'], cwd=REPO, capture_output=True, text=True).stdout.strip()
    assert rp.resolve_commit(branch) == head and rp.resolve_commit(head[:12]) == head
    assert rp.resolve_commit('no-such-tag-or-branch') is None
    snap = rp.snapshot(dict(protocol(), revision=branch), PROTOCOL)
    checks = dict((n, ok) for n, ok, _ in rp.preflight_checks(protocol(), snap))
    assert checks['HEAD equals the protocol revision commit']


def test_compare_detects_every_frozen_difference():
    import reproducibility as rp
    snap = rp.snapshot(protocol(), PROTOCOL)
    assert rp.compare(snap, json.loads(json.dumps(snap))) == []
    for key in ('head_commit', 'tooling_sha256', 'start_poses_sha256', 'installed_config_sha256'):
        changed = json.loads(json.dumps(snap))
        changed[key] = 'x'
        assert rp.compare(snap, changed) == [key]


# ---- result classification -----------------------------------------------------------------------

def test_result_classification():
    import finalize_result as fr_
    assert fr_.classify('terminal_state', '0', '0') == (False, False, [])
    assert fr_.classify('sim_limit', '0', '0') == (False, False, [])
    assert fr_.classify('terminal_state', '0', '1')[0] is True
    assert fr_.classify('terminal_state', '2', '0')[0] is True
    assert fr_.classify('recorder_crashed', 'skipped', 'skipped')[0] is True
    assert fr_.classify('sim_watch_crashed', '0', '0')[0] is True
    assert fr_.classify('launch_exited', '0', '0')[:2] == (None, True)
    assert fr_.classify('interrupted', 'skipped', 'skipped') == (False, False, ['interrupted'])


# ---- run_eval_mission.sh in stub mode (no simulator) ------------------------------------------------

SCRIPT = TOOL_DIR / 'run_eval_mission.sh'


def stub_env(tmp_path, **over):
    ok_manifest = f"python3 -c \"import json; json.dump({{'reproducibility': {{'head_commit': 'x'}}}}, open('{tmp_path}/D/manifest.json','w'))\""
    tok = token(tmp_path)
    env = {**os.environ, 'EVAL_TEST_STUBS': '1', 'SIM_LIMIT_S': '5', 'WALL_LIMIT_S': '20',
           'TEST_BAG_CMD': f'echo Listening for topics; sleep {tok}', 'TEST_TRUTH_CMD': f'sleep {tok}',
           'TEST_WATCH_CMD': f'sleep {tok}', 'TEST_LAUNCH_CMD': f'sleep {tok}', 'TEST_MANIFEST_CMD': ok_manifest,
           'TEST_POST_CMD': 'true'}
    env.update(over)
    return env


def token(tmp_path):
    """A unique sleep duration per test, so leftover processes can be found exactly."""
    return f'{60 + abs(hash(str(tmp_path))) % 997}.25'


def run_script(tmp_path, env, *, kill_after=None):
    p = subprocess.Popen(['bash', str(SCRIPT), 'gz', 'open_space', str(tmp_path / 'D')], env=env,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if kill_after:
        time.sleep(kill_after)
        p.send_signal(signal.SIGTERM)
    out, _ = p.communicate(timeout=120)
    return p.returncode, json.load(open(tmp_path / 'D' / 'result.json')), out


def test_stub_terminal_state_with_failed_integrity_is_infrastructure(tmp_path):
    rc, r, _ = run_script(tmp_path, stub_env(tmp_path, TEST_LAUNCH_CMD='echo "-> MISSION_COMPLETE"; sleep 60'))
    assert r['termination'] == 'terminal_state' and r['terminal_state'] == 'MISSION_COMPLETE'
    assert r['infrastructure_failure'] is True and 'recording integrity problems' in r['classification_reasons']
    assert (tmp_path / 'D' / 'execution.json').exists()


def test_stub_sim_watch_codes(tmp_path):
    _, r, _ = run_script(tmp_path, stub_env(tmp_path, TEST_WATCH_CMD='sleep 3; exit 3'))
    assert r['termination'] == 'sim_limit' and r['timeout'] is True
    _, r2, _ = run_script(tmp_path / 'b', stub_env(tmp_path / 'b', TEST_WATCH_CMD='sleep 3; exit 7'))
    assert r2['termination'] == 'sim_watch_crashed' and r2['infrastructure_failure'] is True
    assert r2['crashes']['sim_watch_exit_code'] == '7'


def test_stub_recorder_and_truth_logger_crashes(tmp_path):
    _, r, _ = run_script(tmp_path, stub_env(tmp_path, TEST_BAG_CMD='echo Listening for topics; sleep 4; exit 1'))
    assert r['termination'] == 'recorder_crashed' and r['infrastructure_failure'] is True and r['crashes']['recorder']
    _, r2, _ = run_script(tmp_path / 'b', stub_env(tmp_path / 'b', TEST_TRUTH_CMD='exit 1'))
    assert r2['termination'] == 'truth_logger_failed' and r2['infrastructure_failure'] is True


def test_stub_manifest_failure_launches_nothing(tmp_path):
    _, r, out = run_script(tmp_path, stub_env(tmp_path, TEST_MANIFEST_CMD='false',
                                              TEST_LAUNCH_CMD=f'touch {tmp_path}/launched; sleep 60'))
    assert r['termination'] == 'manifest_failed' and r['infrastructure_failure'] is True
    assert not (tmp_path / 'launched').exists()


def test_stub_launch_exit_needs_review(tmp_path):
    _, r, _ = run_script(tmp_path, stub_env(tmp_path, TEST_LAUNCH_CMD='sleep 3; exit 1'))
    assert r['termination'] == 'launch_exited' and r['infrastructure_failure'] is None and r['needs_review'] is True


def test_stub_sigterm_tears_down_and_records_interruption(tmp_path):
    rc, r, _ = run_script(tmp_path, stub_env(tmp_path), kill_after=6)
    assert rc == 130 and r['termination'] == 'interrupted' and r['interrupted'] is True
    assert r['eligible_for_benchmark'] is False
    time.sleep(1)
    left = subprocess.run(['pgrep', '-f', f'sleep {token(tmp_path)}'], capture_output=True, text=True).stdout.split()
    assert left == []                      # stack and every recorder stub were stopped


def test_stub_existing_directory_is_never_overwritten(tmp_path):
    (tmp_path / 'D').mkdir()
    (tmp_path / 'D' / 'keep').write_text('x')
    p = subprocess.run(['bash', str(SCRIPT), 'gz', 'open_space', str(tmp_path / 'D')], env=stub_env(tmp_path),
                       capture_output=True, text=True)
    assert p.returncode == 4 and (tmp_path / 'D' / 'keep').read_text() == 'x'


# ---- integrity ---------------------------------------------------------------------------------------

def test_integrity_of_a_complete_synthetic_execution_and_detected_losses(tmp_path):
    import integrity
    import synthetic
    run, ext, _ = synthetic.build(tmp_path / 'ok')
    (run / 'sim_watch.json').write_text('{}')
    res = integrity.check(run)
    assert res['problems'] == ['planning round 1: grid snapshot not published (synthetic)']
    # dropped diagnostic record
    lines = (ext / 'diagnostics.jsonl').read_text().splitlines()
    (ext / 'diagnostics.jsonl').write_text('\n'.join(lines[:5] + lines[6:]) + '\n')
    assert any('diagnostic records missing' in p for p in integrity.check(run)['problems'])


def test_integrity_truth_gap_and_mission_failure_before_parking(tmp_path):
    import integrity
    import synthetic
    run, ext, _ = synthetic.build(tmp_path / 'gap', truth_gaps=((3000, 3600),))
    (run / 'sim_watch.json').write_text('{}')
    assert any('ground-truth gap' in p for p in integrity.check(run)['problems'])
    # a refusal never reached parking: no wait or departure records are demanded
    run2, _, _ = synthetic.build(tmp_path / 'ref', refusal='no_valid_candidate')
    (run2 / 'sim_watch.json').write_text('{}')
    probs = integrity.check(run2)['problems']
    assert not any('wait' in p or 'navigation goal' in p for p in probs)


# ---- gz truth rows and depth conversion -------------------------------------------------------------

def test_gz_truth_rows_keep_simulation_stamp_and_filter_models():
    from gz.msgs10.pose_v_pb2 import Pose_V
    import gz_truth_logger as gl
    m = Pose_V()
    m.header.stamp.sec, m.header.stamp.nsec = 12, 500
    p = m.pose.add(); p.name = 'r100_0001/robot'; p.id = 3; p.position.x = 1.5
    p.orientation.z, p.orientation.w = math.sin(0.4), math.cos(0.4)
    q = m.pose.add(); q.name = 'some_link'
    rows = gl.rows_from_pose_v(m, 'dynamic_pose', {'r100_0001/robot'}, 999)
    assert len(rows) == 1 and rows[0][1] == 12_000_000_500 and rows[0][2] == 999
    assert rows[0][-1] == pytest.approx(0.8)


def test_depth_conversion_to_millimetres():
    import localization_frame_saver as lf
    m = np.array([[1.234, np.nan]], np.float32)
    assert lf.depth_to_mm('32FC1', m.tobytes(), 1, 2).tolist() == [[1234, 0]]
    mm = np.array([[7, 8]], np.uint16)
    assert lf.depth_to_mm('16UC1', mm.tobytes(), 1, 2).tolist() == [[7, 8]]
    with pytest.raises(ValueError):
        lf.depth_to_mm('rgb8', b'', 1, 1)
