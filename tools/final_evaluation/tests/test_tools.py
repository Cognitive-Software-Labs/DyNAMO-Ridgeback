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
    assert fr_.classify('startup_failed', '0', '1') == (True, False, ['startup_failed'])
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


def test_stub_startup_failure_does_not_wait_for_a_hung_launch(tmp_path):
    """Pilot 2026-12-06: after STARTUP_FAILED the launch hung in its own shutdown until the wall limit."""
    t0 = time.monotonic()
    _, r, _ = run_script(tmp_path, stub_env(tmp_path, TEST_LAUNCH_CMD=(
        'echo "[ERROR] [r100_0001.parking_startup_prepare]: STARTUP_FAILED: discover scene-control services"; '
        'echo "[INFO] [launch.user]: Parking startup gate failed (exit 1); shutting down"; '
        'trap "" TERM INT; sleep 600'), WALL_LIMIT_S='400'))
    assert r['termination'] == 'startup_failed' and r['infrastructure_failure'] is True
    assert r['needs_review'] is False and r['mission_outcome'] is False
    assert 'STARTUP_FAILED: discover scene-control services' in r['detail']
    assert time.monotonic() - t0 < 150, 'torn down by teardown (TERM, then KILL after 60 s), not the wall limit'


def test_stub_sigterm_tears_down_and_records_interruption(tmp_path):
    rc, r, _ = run_script(tmp_path, stub_env(tmp_path), kill_after=6)
    assert rc == 130 and r['termination'] == 'interrupted' and r['interrupted'] is True
    assert r['mission_outcome'] is False and r['benchmark_eligible'] is False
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


# ---- second pilot preparation: P1-P4 regressions -------------------------------------------------------

ROOT = TOOL_DIR.parents[1]
HAS_INSTALL = (ROOT / 'install/setup.bash').exists()


@pytest.mark.skipif(not HAS_INSTALL, reason='needs the installed workspace')
@pytest.mark.parametrize('mode,after', [('set -u', 'on'), ('set +u', 'off')])
def test_p1_ros_env_initializes_the_real_workspace_and_restores_nounset(mode, after):
    cmd = (f'{mode}; source {TOOL_DIR}/ros_env.sh {ROOT}; rc=$?; '
           'echo "rc=$rc nounset=$([[ $- == *u* ]] && echo on || echo off) $RMW_IMPLEMENTATION $ROS_DOMAIN_ID '
           '$GZ_PARTITION $CYCLONEDDS_URI"; command -v ros2')
    p = subprocess.run(['bash', '-c', cmd], capture_output=True, text=True, env={k: v for k, v in os.environ.items()
                                                                               if not k.startswith(('AMENT', 'COLCON'))})
    assert 'unbound variable' not in p.stderr
    first = p.stdout.splitlines()[0].split()
    assert first[:5] == ['rc=0', f'nounset={after}', 'rmw_cyclonedds_cpp', '83', f'ridgeback-parking-{os.getuid()}-83']
    assert first[5] == f'file://{ROOT}/install/ridgeback_autonomy/share/ridgeback_autonomy/config/parking_demo_cyclonedds.xml'
    assert p.stdout.splitlines()[1].endswith('/ros2')


def test_p1_every_ros_subprocess_initializes_through_ros_env_and_fails_closed():
    text = SCRIPT.read_text()
    assert 'ROS_ENV="source \'$P/ros_env.sh\' \'$ROOT\'"' in text
    assert "install/setup.bash" not in text.split('ROS_ENV=', 1)[1].split('\n', 1)[0]
    uses = [l for l in text.splitlines() if 'eval "$ROS_ENV"' in l]
    assert len(uses) >= 5 and all('eval "$ROS_ENV" ||' in l for l in uses)   # manifest, 3 recorders, parameter dumps
    assert 'POST_CMD="$ROS_ENV && ' in text


@pytest.mark.skipif(not HAS_INSTALL, reason='needs the installed workspace')
def test_p1_stub_recorders_receive_the_real_workspace_environment(tmp_path):
    env = stub_env(tmp_path, TEST_REAL_ROS_ENV='1',
                   TEST_BAG_CMD=f'echo Listening for topics; echo DOMAIN=$ROS_DOMAIN_ID RMW=$RMW_IMPLEMENTATION; sleep {token(tmp_path)}',
                   TEST_LAUNCH_CMD='echo "-> MISSION_COMPLETE"; sleep 30')
    _, r, _ = run_script(tmp_path, env)
    log = (tmp_path / 'D' / 'bag_record.log').read_text()
    assert 'unbound variable' not in log and 'DOMAIN=83 RMW=rmw_cyclonedds_cpp' in log
    eff = json.load(open(tmp_path / 'D' / 'effective_environment.json'))
    assert eff['recorder']['ROS_DOMAIN_ID'] == '83' and eff['sim_watch']['RMW_IMPLEMENTATION'] == 'rmw_cyclonedds_cpp'
    assert r['termination'] == 'terminal_state'


def test_failed_recorder_startup_prevents_the_launch(tmp_path):
    _, r, _ = run_script(tmp_path, stub_env(tmp_path, TEST_BAG_CMD='exit 1',
                                            TEST_LAUNCH_CMD=f'touch {tmp_path}/launched; sleep 60'))
    assert r['termination'] == 'recorder_failed' and r['infrastructure_failure'] is True
    assert not (tmp_path / 'launched').exists()


def test_p2_dry_run_passes_the_protocol_entry_and_batch_entry_is_complete(tmp_path):
    import batch_runner as br
    out = subprocess.run(['bash', str(SCRIPT), 'gz', 'standard', str(tmp_path / 'D')], env={**os.environ, 'DRY_RUN': '1'},
                         capture_output=True, text=True).stdout
    assert '--protocol-entry "${PROTOCOL_ENTRY:-null}"' in out and '--trial-id' in out
    protocol = br.load_protocol(TOOL_DIR / 'protocol/final_eval_protocol_draft.yaml')
    trial = br.plan_trials(protocol, pilot=True)[1]
    env, _ = br.command(protocol, TOOL_DIR / 'protocol/final_eval_protocol_draft.yaml', trial, tmp_path / f"{trial['trial_id']}__x01")
    entry = json.loads(env['PROTOCOL_ENTRY'])
    import write_manifest as wm
    assert all(k in entry for k in wm.ENTRY_KEYS) and entry['pilot'] is True and entry['simulator'] == 'gz'


def _manifest(tmp_path, monkeypatch, entry, unset=(), **over):
    import write_manifest as wm
    for k, v in {'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp', 'ROS_DOMAIN_ID': '83', 'CYCLONEDDS_URI': 'file:///x.xml',
                 'GZ_PARTITION': 'p-83', 'EVAL_CALLER_ENV': json.dumps({'ROS_DOMAIN_ID': None})}.items():
        monkeypatch.setenv(k, v)
    for k in unset:
        monkeypatch.delenv(k)
    args = {'execution_id': entry['execution_id'], 'trial_id': entry['trial_id'], 'simulator': 'gz', 'scenario': 'standard', **over}
    tmp_path.mkdir(parents=True, exist_ok=True)
    out = tmp_path / 'manifest.json'
    rc = wm.main([str(out), '--execution-id', args['execution_id'], '--trial-id', args['trial_id'], '--simulator',
                  args['simulator'], '--scenario', args['scenario'], '--protocol',
                  str(TOOL_DIR / 'protocol/final_eval_protocol_draft.yaml'), '--protocol-entry', json.dumps(entry)])
    return rc, (json.load(open(out)) if out.exists() else None)


ENTRY = {'trial_id': 'pilot_gz_S2_standard_s01_r1', 'execution_id': 'pilot_gz_S2_standard_s01_r1__x01', 'block': 'gz',
         'simulator': 'gz', 'world': 'parking_demo', 'scenario_key': 'S2', 'scenario': 'standard', 'start_index': 1,
         'noise_seed': None, 'repetition': 1, 'pilot': True, 'start_pose': [-0.1374, 0.186, -1.933], 'execution_index': 1}


def test_p2_p4_manifest_keeps_the_complete_entry_and_separates_caller_and_effective_environment(tmp_path, monkeypatch):
    rc, m = _manifest(tmp_path, monkeypatch, ENTRY)
    assert rc == 0 and m['schema'] == 'final_eval_manifest/3'
    assert m['pilot'] is True and m['protocol_entry'] == ENTRY and m['protocol_entry_missing_keys'] == []
    assert m['trial_id'] == ENTRY['trial_id'] and m['execution_id'] == ENTRY['execution_id']
    assert m['caller_environment'] == {'ROS_DOMAIN_ID': None}
    assert m['effective_environment']['ROS_DOMAIN_ID'] == '83' and m['effective_environment']['GZ_PARTITION'] == 'p-83'


def test_p2_manifest_refuses_disagreeing_or_missing_metadata(tmp_path, monkeypatch):
    rc, m = _manifest(tmp_path / 'a', monkeypatch, ENTRY, scenario='open_space')
    assert rc == 4 and m is None
    rc2, m2 = _manifest(tmp_path / 'b', monkeypatch, {**ENTRY, 'execution_id': 'other__x01'},
                        execution_id=ENTRY['execution_id'])
    assert rc2 == 4 and m2 is None
    rc3, m3 = _manifest(tmp_path / 'c', monkeypatch, ENTRY, unset=('GZ_PARTITION',))
    assert rc3 == 5 and m3 is None


def test_p3_porcelain_parsing_keeps_leading_space_renames_staged_untracked():
    import reproducibility as rp
    out = ' M start_parking_demo.sh\0M  src/a.py\0R  src/new.py\0src/old.py\0?? tools/x.txt\0 D src/gone.py\0AM src/b c.py\0'
    assert rp.parse_porcelain_z(out) == [(' M', 'start_parking_demo.sh', None), ('M ', 'src/a.py', None),
                                         ('R ', 'src/new.py', 'src/old.py'), ('??', 'tools/x.txt', None),
                                         (' D', 'src/gone.py', None), ('AM', 'src/b c.py', None)]


def test_p3_start_parking_demo_is_fingerprinted_by_name_and_hash():
    import hashlib
    import reproducibility as rp
    wt = rp.working_tree()
    if 'start_parking_demo.sh' not in wt:
        pytest.skip('start_parking_demo.sh has no working-tree change in this checkout')
    want = hashlib.sha256((ROOT / 'start_parking_demo.sh').read_bytes()).hexdigest()
    assert wt['start_parking_demo.sh']['sha256'] == want
    assert not any(k.startswith('tart_') for k in wt)


def test_p3_modifying_a_fingerprinted_file_fails_revalidation(tmp_path, monkeypatch):
    import reproducibility as rp
    g = lambda *a: subprocess.run(['git', '-c', 'user.name=t', '-c', 'user.email=t@invalid', *a], cwd=tmp_path,
                                  check=True, capture_output=True)
    g('init', '-q')
    (tmp_path / 'start_parking_demo.sh').write_text('one\n')
    (tmp_path / 'src').mkdir()
    (tmp_path / 'src/a.py').write_text('a\n')
    g('add', '.')
    g('commit', '-qm', 'base')
    monkeypatch.setattr(rp, 'REPO', tmp_path)
    (tmp_path / 'start_parking_demo.sh').write_text('two\n')       # the first (leading-space) porcelain entry
    frozen = {'working_tree': rp.working_tree()}
    assert frozen['working_tree']['start_parking_demo.sh']['sha256'] is not None
    assert rp.compare(frozen, {'working_tree': rp.working_tree()}) == []
    (tmp_path / 'start_parking_demo.sh').write_text('three\n')      # content change, same status
    assert rp.compare(frozen, {'working_tree': rp.working_tree()}) == ['working_tree']
    g('mv', 'src/a.py', 'src/b.py')
    wt = rp.working_tree()
    assert wt['src/b.py']['renamed_from'] == 'src/a.py' and wt['src/b.py']['status'].startswith('R')


def test_p4_record_env_reads_the_process_environment_and_never_overwrites(tmp_path):
    import record_env
    p = subprocess.Popen(['sleep', '30'], env={**os.environ, 'ROS_DOMAIN_ID': '77', 'GZ_PARTITION': 'x'})
    try:
        out = tmp_path / 'effective_environment.json'
        assert record_env.main([str(out), 'recorder', '--pid', str(p.pid)]) == 0
        assert json.load(open(out))['recorder']['ROS_DOMAIN_ID'] == '77'
        with pytest.raises(SystemExit):
            record_env.main([str(out), 'recorder', '--pid', str(p.pid)])
    finally:
        p.kill()


def test_p4_integrity_detects_inconsistent_effective_environments(tmp_path):
    import integrity
    same = {'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp', 'ROS_DOMAIN_ID': '83', 'CYCLONEDDS_URI': 'file:///c.xml',
            'GZ_PARTITION': 'p'}
    m = {'schema': 'final_eval_manifest/3', 'protocol_entry': ENTRY, 'effective_environment': same}
    (tmp_path / 'console.log').write_text('')
    (tmp_path / 'gz_truth.log').write_text('')
    env = {n: dict(same) for n in ('recorder', 'sim_watch', 'stack_ros2_launch', 'parameter_dump', 'truth_logger')}
    json.dump(env, open(tmp_path / 'effective_environment.json', 'w'))
    assert integrity.environment_problems(tmp_path, m) == ([], [])
    env['stack_ros2_launch']['ROS_DOMAIN_ID'] = '84'
    env['truth_logger']['GZ_PARTITION'] = 'q'
    json.dump(env, open(tmp_path / 'effective_environment.json', 'w'))
    probs, _ = integrity.environment_problems(tmp_path, m)
    assert any(p.startswith('ROS_DOMAIN_ID differs') for p in probs) and any('GZ_PARTITION differs' in p for p in probs)
    del env['parameter_dump']
    json.dump(env, open(tmp_path / 'effective_environment.json', 'w'))
    assert 'effective environment of parameter_dump not recorded' in integrity.environment_problems(tmp_path, m)[0]


def test_smoke_test_is_never_an_execution():
    import finalize_result as fr_
    infra, review, reasons = fr_.classify('smoke_test', '0', '1')
    assert infra is None and review is False and 'smoke test' in reasons[0]


# --- Pilot-02 smoke test: the parameter dump left a persistent ros2-daemon behind -----------------

def test_daemon_every_ros2_cli_query_runs_without_a_daemon():
    """ros2 param/topic/node/service/action queries spawn a persistent ros2-daemon unless --no-daemon."""
    import re
    calls = []
    for f in list(TOOL_DIR.rglob('*.sh')) + [p for p in TOOL_DIR.rglob('*.py') if 'tests' not in p.parts]:
        for line in f.read_text().splitlines():
            m = re.search(r'ros2 (param|topic|node|service|action|lifecycle|interface)\b.*', line)
            if m and not line.lstrip().startswith('#'):
                calls.append((f.name, m.group(0)))
    assert calls, 'expected at least the parameter dump'
    assert all('--no-daemon' in c for _, c in calls), calls
    assert any('ros2 param dump --no-daemon --spin-time 5' in c for _, c in calls)


def test_daemon_installed_ros2_supports_the_parameter_dump_flags():
    import shutil
    if not shutil.which('ros2'):
        pytest.skip('ROS 2 CLI not on PATH')
    out = subprocess.run(['ros2', 'param', 'dump', '--help'], capture_output=True, text=True, timeout=60).stdout
    assert '--no-daemon' in out and '--spin-time' in out


def test_process_check_records_leftovers_and_new_daemons_without_signalling(tmp_path):
    import integrity
    import process_check as pc
    d = tmp_path / 'D'
    d.mkdir()
    assert pc.main(['before', str(d)]) == 0
    sleeper = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)', str(d / 'bag')])
    daemon = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)', 'ros2cli.daemon.daemonize',
                               '--ros-domain-id', '99'])
    try:
        time.sleep(0.5)
        assert pc.main(['after', str(d), '--script-pid', '1', '--session', '0']) == 0
        res = json.load(open(d / 'process_check.json'))
        assert str(sleeper.pid) in res['leftover_in_execution_dir']
        assert res['new_ros2_daemons'][str(daemon.pid)]['domain'] == '99'
        assert sleeper.poll() is None and daemon.poll() is None      # nothing was signalled
        probs, warns = integrity.process_problems(d, {'schema': 'final_eval_manifest/3'})
        assert any('execution directory' in p for p in probs) and any('ROS 2 daemon' in w for w in warns)
    finally:
        sleeper.kill(); daemon.kill(); sleeper.wait(); daemon.wait()
    assert pc.main(['after', str(d), '--script-pid', '1', '--session', '0']) == 0
    res = json.load(open(d / 'process_check.json'))
    assert not res['leftover_in_execution_dir'] and not res['new_ros2_daemons']
    assert integrity.process_problems(d, {'schema': 'final_eval_manifest/3'}) == ([], [])
    (d / 'process_before.json').unlink()
    assert pc.main(['after', str(d), '--script-pid', '1', '--session', '0']) == 0
    assert 'process_before.json missing' in integrity.process_problems(d, {'schema': 'final_eval_manifest/3'})[0][0]
    (d / 'process_check.json').unlink()
    assert integrity.process_problems(d, {'schema': 'final_eval_manifest/3'})[0][0].startswith('process_check.json missing')


def test_integrity_warns_on_empty_or_failed_parameter_dumps(tmp_path):
    """pilot-02: collision_monitor's dump was `ros__parameters: {}` with exit code 0 (its
    GetParameters failed on an uninitialized parameter). Recorded as a warning, never a problem."""
    import integrity
    d = tmp_path / 'x'
    (d / 'params').mkdir(parents=True)
    assert integrity.parameter_dump_warnings(tmp_path / 'none') == []
    good = '[WARN] noise\n/r100_0001/a:\n  ros__parameters:\n    use_sim_time: true\n'
    cases = {'a': (good, '0'),
             'collision_monitor': ('[WARN] noise\n/r100_0001/collision_monitor:\n  ros__parameters: {}\n', '0'),
             'c': ('Node not found\n', '0'),
             'd': (good, '124')}
    for n, (text, rc) in cases.items():
        (d / 'params' / f'{n}.yaml').write_text(text)
        (d / 'params' / f'{n}.rc').write_text(rc + '\n')
    w = integrity.parameter_dump_warnings(d)
    assert len(w) == 3
    assert any(m.startswith('parameter dump collision_monitor: node returned no parameters') for m in w)
    assert any(m.startswith('parameter dump c: no parameters captured') for m in w)
    assert any(m == 'parameter dump d: exit code 124' for m in w)
    assert not any(m.startswith('parameter dump a:') for m in w)


def test_process_check_runs_after_every_stub_teardown(tmp_path):
    _, r, _ = run_script(tmp_path, stub_env(tmp_path, TEST_LAUNCH_CMD='echo "-> MISSION_COMPLETE"; sleep 60'))
    res = json.load(open(tmp_path / 'D' / 'process_check.json'))
    assert res['before_recorded'] is True
    assert res['leftover_in_execution_dir'] == {} and res['leftover_in_stack_session'] == {}


def test_process_check_never_counts_the_callers_of_the_run_script(tmp_path):
    """Second smoke iteration: the `timeout` wrapper that started the run names the execution
    directory too; the run script's ancestors started the execution and are never leftovers."""
    import process_check as pc
    d = tmp_path / 'D'
    d.mkdir()
    pc.main(['before', str(d)])
    wrapper = subprocess.Popen(['bash', '-c', f'{sys.executable} -c "import time; time.sleep(60)" {d}; true', str(d)])
    try:
        time.sleep(0.5)
        child = int(subprocess.run(['pgrep', '-P', str(wrapper.pid)], capture_output=True, text=True).stdout.split()[0])
        pc.main(['after', str(d), '--script-pid', str(child), '--session', '0'])   # child = "run script"
        left = json.load(open(d / 'process_check.json'))['leftover_in_execution_dir']
        assert str(wrapper.pid) not in left and str(child) not in left
        pc.main(['after', str(d), '--script-pid', '1', '--session', '0'])          # unrelated: both are leftovers
        left = json.load(open(d / 'process_check.json'))['leftover_in_execution_dir']
        assert str(wrapper.pid) in left and str(child) in left
    finally:
        wrapper.kill(); subprocess.run(['pkill', '-f', f'time.sleep\\(60\\).*{d}']); wrapper.wait()


# --- Post-pilot-02: a pilot's "eligible" ledger row could be read as benchmark-eligible -------------

def _finalize(d, pilot):
    import finalize_result as fr_
    d.mkdir(parents=True, exist_ok=True)
    if pilot is not None:
        json.dump({'pilot': pilot}, open(d / 'manifest.json', 'w'))
    json.dump({'terminal_state': 'MISSION_COMPLETE'}, open(d / 'sim_watch.json', 'w'))
    json.dump({'ok': True, 'problems': []}, open(d / 'integrity.json', 'w'))
    assert fr_.main([str(d), '--termination', 'terminal_state', '--post-rc', '0', '--integrity-rc', '0']) == 0
    return json.load(open(d / 'result.json'))


def test_eligibility_separates_mission_outcome_from_benchmark_eligibility(tmp_path):
    pilot = _finalize(tmp_path / 'p', True)
    bench = _finalize(tmp_path / 'b', False)
    unknown = _finalize(tmp_path / 'u', None)
    assert pilot['schema'] == 'final_eval_result/3' and 'eligible_for_benchmark' not in pilot
    assert pilot['mission_outcome'] is True and pilot['benchmark_eligible'] is False and pilot['pilot'] is True
    assert bench['mission_outcome'] is True and bench['benchmark_eligible'] is True
    assert unknown['mission_outcome'] is True and unknown['benchmark_eligible'] is False   # pilot flag unknown


def test_eligibility_a_pilot_mission_outcome_still_completes_its_trial(tmp_path):
    """Behaviour-neutral: trial completion (never repeat a genuine mission) is unchanged for pilots,
    and schema-2 results (eligible_for_benchmark) are read as before."""
    import batch_runner as br
    d = tmp_path / 'pilot_gz_S2_standard_s01_r1__x01'
    _finalize(d, True)
    assert br.execution_status(d)[0] == 'mission_outcome'
    assert br.trial_state(tmp_path, 'pilot_gz_S2_standard_s01_r1', 0)[0] == 'done'
    legacy = tmp_path / 'gz_S2_standard_s01_r1__x01'
    legacy.mkdir()
    json.dump({'schema': 'final_eval_result/2', 'eligible_for_benchmark': True, 'infrastructure_failure': False},
              open(legacy / 'result.json', 'w'))
    assert br.execution_status(legacy)[0] == 'mission_outcome'


def test_eligibility_ledger_columns_and_legacy_header(tmp_path):
    import batch_runner as br
    trial = {'trial_id': 'pilot_gz_S2_standard_s01_r1', 'block': 'gz', 'simulator': 'gz', 'scenario_key': 'S2',
             'scenario': 'standard', 'start_index': 1, 'noise_seed': None, 'pilot': True}
    d = tmp_path / 'pilot_gz_S2_standard_s01_r1__x01'
    br.ledger_record(tmp_path / 'ledger.csv', trial, d, 'mission_outcome', {'termination': 'terminal_state'})
    row = next(csv.DictReader(open(tmp_path / 'ledger.csv')))
    assert row['mission_outcome'] == 'True' and row['benchmark_eligible'] == 'False' and 'eligible' not in row
    legacy = tmp_path / 'legacy.csv'
    legacy.write_text('recorded_wall_s,trial_id,execution_id,execution_index,block,simulator,scenario_key,scenario,'
                      'start_index,noise_seed,pilot,status,termination,infrastructure_failure,eligible,execution_dir\n')
    br.ledger_record(legacy, trial, d, 'mission_outcome', {'termination': 'terminal_state'})
    rows = list(csv.DictReader(open(legacy)))
    assert len(rows) == 1 and rows[0]['eligible'] == 'True' and None not in rows[0]
