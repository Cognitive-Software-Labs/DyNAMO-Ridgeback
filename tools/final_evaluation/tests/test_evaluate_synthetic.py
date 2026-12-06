"""Evaluator outcome logic on synthetic executions with known answers (Phase 3 findings 1, 3, 6)."""
import csv
import json

import pytest

import evaluate as ev
import synthetic


def run_eval(tmp_path, *builds, protocol=None):
    dirs = []
    for kw in builds or ({},):
        run, _, _ = synthetic.build(tmp_path / 'runs', **kw)
        dirs.append(str(run))
    out = tmp_path / 'out'
    assert ev.main([str(out)] + dirs + (['--protocol', protocol] if protocol else [])) == 0
    return (lambda n: list(csv.DictReader(open(out / f'{n}.csv')))), out


def one(rows, name='runs'):
    return rows(name)[0]


def test_nominal_execution_is_verified(tmp_path):
    rows, out = run_eval(tmp_path)
    r = one(rows)
    assert r['alignment_status'] == 'ok' and json.loads(r['alignment_T_world_map'])[:2] == pytest.approx([4.6, -2.6], abs=1e-6)
    assert r['verified_parking'] == 'pass' and r['verified_mission'] == 'pass' and r['verification_status'] == 'verified'
    st = {s['purpose']: s for s in rows('stages')}
    assert float(st['final']['independent_error_xy_m']) == pytest.approx(0.01, abs=1e-6)
    assert float(st['final']['logged_error_xy_m']) == pytest.approx(0.012)             # separate column
    assert st['final']['settled_xy_verdict'] == 'pass'
    assert float(st['return_after_interaction']['return_error_to_true_start_m']) == pytest.approx(0.0, abs=1e-6)
    assert json.loads(r['contradictions']) == []


# ---- finding 1: outcome verification -------------------------------------------------------

def test_truth_missing_during_the_wait_is_unavailable_not_pass(tmp_path):
    rows, _ = run_eval(tmp_path, {'truth_gaps': ((8600, 13500),)})
    r, p = one(rows), one(rows, 'parking_attempts')
    assert json.loads(p['checks'])['stationary_wait'].startswith('unavailable')
    assert r['verified_parking'].startswith('unavailable') and r['verified_mission'].startswith('unavailable')


def test_rotation_during_the_wait_fails_stationarity(tmp_path):
    rows, _ = run_eval(tmp_path, {'wait_rotation': 0.05})
    assert json.loads(one(rows, 'parking_attempts')['checks'])['stationary_wait'] == 'fail'
    assert one(rows)['verified_parking'] == 'fail'


def test_wait_end_of_another_attempt_is_not_paired(tmp_path):
    rows, _ = run_eval(tmp_path, {'wait_end_key_mismatch': True})
    assert json.loads(one(rows, 'parking_attempts')['checks'])['stationary_wait'].startswith('unavailable')


def test_short_wait_fails(tmp_path):
    rows, _ = run_eval(tmp_path, {'wait_s': 3.0})
    assert json.loads(one(rows, 'parking_attempts')['checks'])['stationary_wait'] == 'fail'


def test_final_pose_checked_at_arrival_and_after_settlement(tmp_path):
    rows, _ = run_eval(tmp_path, {'settle_creep': (0.04, 0.0)})
    st = {s['purpose']: s for s in rows('stages')}
    assert st['final']['xy_verdict'] == 'pass' and st['final']['settled_xy_verdict'] == 'fail'
    assert one(rows)['verified_parking'] == 'fail'


def test_failed_terminal_state_never_verifies_the_mission(tmp_path):
    rows, _ = run_eval(tmp_path, {'terminal': 'MISSION_FAILED'})
    r = one(rows)
    assert r['reported_complete'] == 'False' and r['verified_parking'] == 'pass'
    assert r['verified_mission'] == 'fail'
    assert any('every verified stage passed' in c for c in json.loads(r['contradictions']))


def test_reported_complete_but_true_final_pose_out_of_tolerance_is_a_contradiction(tmp_path):
    rows, _ = run_eval(tmp_path, {'final_true_offset': (0.05, 0.0), 'final_logged_xy': 0.02})
    r = one(rows)
    assert r['reported_complete'] == 'True' and r['verified_parking'] == 'fail' and r['verified_mission'] == 'fail'
    assert any('reported complete but independently failed' in c for c in json.loads(r['contradictions']))


@pytest.mark.parametrize('flag', ['infrastructure_failure', 'interrupted', 'needs_review'])
def test_infrastructure_interrupted_and_unreviewed_are_excluded(tmp_path, flag):
    rows, out = run_eval(tmp_path, {flag: True})
    r = one(rows)
    assert r['verified_parking'] == 'excluded' and r['verified_mission'] == 'excluded'
    assert r['outcome_category'] == flag
    assert one(rows, 'trials')['status'] == 'unresolved'
    assert all(f['status'] == 'excluded' for f in rows('fr_assessment'))


def test_known_departure_failure_blocks_the_mission_but_keeps_parking_success(tmp_path):
    rows, _ = run_eval(tmp_path, {'departure_true_offset': (0.15, 0.0), 'include_return': False})
    r = one(rows)
    assert r['verified_parking'] == 'pass' and r['verified_mission'] == 'fail'   # return unavailable, departure failed
    assert r['parking_success_but_mission_failed'] == 'True'


@pytest.mark.parametrize('code,category', [('route_budget_exhausted', 'bounded_search_exhaustion'),
                                           ('planner_timeout', 'bounded_search_exhaustion'),
                                           ('no_valid_candidate', 'conservative_refusal')])
def test_refusals_are_known_unsuccessful_not_unmeasurable(tmp_path, code, category):
    rows, _ = run_eval(tmp_path, {'refusal': code})
    r = one(rows)
    assert r['outcome_category'] == category and r['verified_parking'] == 'not_parked' and r['verified_mission'] == 'fail'


def test_unmeasurable_without_any_terminal_information(tmp_path):
    run, _, _ = synthetic.build(tmp_path / 'runs', diagnostics=False, truth=False)
    (run / 'result.json').unlink()
    (run / 'execution.json').unlink()
    (run / 'manifest.json').unlink()
    out = tmp_path / 'out'
    ev.main([str(out), str(run)])
    r = list(csv.DictReader(open(out / 'runs.csv')))[0]
    assert r['verified_mission'] == 'unavailable' and r['outcome_category'] == 'unverifiable'


def test_parked_without_wait_records_is_unmeasurable_not_failed(tmp_path):
    run, _, _ = synthetic.build(tmp_path / 'runs')
    ext = run / 'extracted'
    rows = [json.loads(l) for l in (ext / 'diagnostics.jsonl').read_text().splitlines()]
    (ext / 'diagnostics.jsonl').write_text('\n'.join(json.dumps(r) for r in rows
                                                     if r['event'] not in ('wait_start', 'wait_end')) + '\n')
    out = tmp_path / 'out'
    ev.main([str(out), str(run)])
    r = list(csv.DictReader(open(out / 'runs.csv')))[0]
    assert r['verified_parking'].startswith('unavailable') and r['verified_mission'].startswith('unavailable')
    assert r['verification_status'] == 'unverifiable'


def test_return_error_uses_the_true_initial_pose(tmp_path):
    rows, _ = run_eval(tmp_path, {'drift': (0.3, 0.0, 0.0)})
    st = {s['purpose']: s for s in rows('stages')}
    assert float(st['return_after_interaction']['return_error_to_true_start_m']) == pytest.approx(0.0, abs=1e-6)


def test_partial_truth_makes_clearance_unavailable_not_proof(tmp_path):
    rows, _ = run_eval(tmp_path, {'truth_gaps': ((7000, 7600),)})
    p = one(rows, 'parking_attempts')
    assert json.loads(p['checks'])['approx_clearance_nonnegative'].startswith('unavailable')
    assert one(rows)['verified_parking'].startswith('unavailable')


def test_refusal_model_verified_only_when_the_idealized_model_has_no_pose(tmp_path, monkeypatch):
    monkeypatch.setattr(ev, 'ideal_model_check', lambda run: 0)
    rows, _ = run_eval(tmp_path, {'refusal': 'no_valid_candidate'})
    assert one(rows)['outcome_category'] == 'verified_infeasible_ideal_model'
    rows2, _ = run_eval(tmp_path / 'b', {'refusal': 'route_budget_exhausted'})
    assert one(rows2)['outcome_category'] == 'bounded_search_exhaustion'


# ---- finding 3: trials and denominators -----------------------------------------------------

def test_one_execution_per_trial_with_replacements_reported(tmp_path):
    rows, out = run_eval(tmp_path, {'execution_index': 1, 'infrastructure_failure': True},
                         {'execution_index': 2, 'final_true_offset': (0.05, 0.0)},
                         {'trial_id': 'gz_S2_standard_s00_r1', 'execution_index': 1},
                         {'trial_id': 'pilot_gz_S1_open_space_s00_r1', 'pilot': True},
                         {'trial_id': 'gz_S3_x', 'execution_index': 1, 'infrastructure_failure': True},
                         {'trial_id': 'gz_S3_x', 'execution_index': 2, 'interrupted': True})
    trials = {t['trial_id']: t for t in rows('trials')}
    assert trials['gz_S1_open_space_s00_r1']['selected_execution'].endswith('__x02')   # the mission failure counts
    assert trials['gz_S1_open_space_s00_r1']['infrastructure_failures'] == '1'
    assert trials['gz_S3_x']['status'] == 'unresolved'
    assert 'pilot_gz_S1_open_space_s00_r1' not in trials
    s = (out / 'summary.md').read_text()
    assert 'Selected: 2. Unresolved: 1' in s and 'excluded from every rate: 1' in s


def test_planned_denominator_from_the_protocol(tmp_path):
    from common import TOOL_DIR
    rows, out = run_eval(tmp_path, {}, protocol=str(TOOL_DIR / 'protocol/final_eval_protocol_draft.yaml'))
    assert 'Planned trials: 40. Selected: 1.' in (out / 'summary.md').read_text()
    assert sum(t['status'] == 'not executed' for t in rows('trials')) == 39


def test_legacy_recordings_never_enter_rates(tmp_path):
    rows, out = run_eval(tmp_path, {'legacy': True})
    assert one(rows)['legacy_recording'] == 'True'
    assert rows('trials') == []


# ---- finding 6: generations and per-leg reference segments ---------------------------------

def test_arrivals_are_associated_by_generation_and_legs_kept_apart(tmp_path):
    rows, _ = run_eval(tmp_path)
    st = rows('stages')
    assert [s['purpose'] for s in st] == ['preparking', 'final', 'departure_after_parking', 'return_after_interaction']
    assert [s['generation'] for s in st] == ['1', '2', '3', '4']
    assert st[1]['reference_segment'].startswith('validated straight connector')
    assert float(st[1]['max_cross_track_m']) <= 0.011    # the final leg is compared with its own connector only


def test_output_directory_is_never_overwritten(tmp_path):
    run, _, _ = synthetic.build(tmp_path / 'runs')
    out = tmp_path / 'out'
    out.mkdir()
    (out / 'keep.txt').write_text('x')
    with pytest.raises(SystemExit):
        ev.main([str(out), str(run)])
    assert (out / 'keep.txt').read_text() == 'x'


# ---- pre-pilot check, point 2: complete-mission clearance ----------------------------------------

def crate_on_the_return_detour(monkeypatch, T=(4.6, -2.6, -1.2), at_map=(0.8, 1.15)):
    """A 0.3 m modelled box beside the outbound route and the parking attempt (>= 0.6 m away) that
    the return detour through map (0.8, 0.8) overlaps by about 0.2 m."""
    import scene_geometry as sg
    from frames import compose
    wx, wy, wyaw = compose(T, (at_map[0], at_map[1], 0.0))
    orig = sg.object_boxes
    monkeypatch.setattr(sg, 'object_boxes', lambda layout, floor_z=0.0: orig(layout, floor_z) + [
        sg.Box('object:test_crate', wx, wy, wyaw, 0.3, 0.3, 0.0, 0.5)])


def test_whole_mission_penetration_outside_the_parking_attempt_blocks_the_mission(tmp_path, monkeypatch):
    crate_on_the_return_detour(monkeypatch)
    rows, out = run_eval(tmp_path, {'return_detour': (0.8, 0.8)})
    r, p = one(rows), one(rows, 'parking_attempts')
    assert json.loads(p['checks'])['approx_clearance_nonnegative'] == 'pass'      # the attempt itself is clear
    assert r['verified_parking'] == 'pass'                                          # kept separate
    assert float(r['approx_min_clearance_whole_run_m']) < -0.1
    assert 'test_crate' in r['approx_clearance_whole_run_pair']
    assert r['whole_mission_modelled_penetration'].startswith('modelled geometric penetration')
    assert json.loads(r['mission_checks'].replace("'", '"'))['no_modelled_penetration_whole_mission'] == 'fail'
    assert r['verified_mission'] == 'fail' and r['parking_success_but_mission_failed'] == 'True'
    assert r['contact_events'].startswith('unavailable')
    fr09 = [f for f in rows('fr_assessment') if f['fr'] == 'FR-09' and 'whole mission' in f['measure']]
    assert fr09[0]['status'] == 'fail'
    assert 'no_modelled_penetration_whole_mission' in (out / 'summary.md').read_text()


def test_nominal_whole_mission_clearance_is_not_called_proof_of_no_contact(tmp_path):
    rows, _ = run_eval(tmp_path)
    r = one(rows)
    assert float(r['approx_min_clearance_whole_run_m']) >= 0 and r['verified_mission'] == 'pass'
    assert 'not proof that no contact occurred' in r['whole_mission_modelled_penetration']
    assert r['contact_events'].startswith('unavailable')


@pytest.mark.parametrize('gap', [(15700, 16300),          # during the return, after the parking attempt
                                 (17000, 10**9)])         # truth ends before the mission's terminal state
def test_missing_whole_mission_clearance_stays_unavailable(tmp_path, gap):
    rows, _ = run_eval(tmp_path, {'truth_gaps': (gap,)})
    r = one(rows)
    assert r['verified_parking'] == 'pass'
    assert r['approx_min_clearance_whole_run_m'] == 'unavailable'      # write_csv's spelling of None
    assert r['whole_mission_modelled_penetration'].startswith('unavailable')
    assert json.loads(r['mission_checks'].replace("'", '"'))['no_modelled_penetration_whole_mission'].startswith('unavailable')
    assert r['verified_mission'].startswith('unavailable')


def test_whole_mission_window_needs_a_terminal_state(tmp_path):
    run, ext, _ = synthetic.build(tmp_path / 'runs')
    rows = [json.loads(l) for l in (ext / 'diagnostics.jsonl').read_text().splitlines()]
    (ext / 'diagnostics.jsonl').write_text('\n'.join(json.dumps(x) for x in rows if x.get('current') != 'MISSION_COMPLETE') + '\n')
    r = ev.Run(run)
    clear, _, why, _ = ev.whole_mission_clearance(r)
    assert clear is None and 'no terminal state' in why


# ---- second pilot preparation: P2 pilot safeguards and metadata consistency --------------------------

def test_p2_a_pilot_identified_only_by_its_identifier_never_enters_rates(tmp_path):
    from common import TOOL_DIR
    rows, out = run_eval(tmp_path, {'trial_id': 'pilot_gz_S2_standard_s01_r1', 'pilot': False},
                         protocol=str(TOOL_DIR / 'protocol/final_eval_protocol_draft.yaml'))
    r = one(rows)
    assert r['pilot'] == 'True' and 'identifier pilot_gz_S2_standard_s01_r1' in r['pilot_indicators']
    s = (out / 'summary.md').read_text()
    assert 'Planned trials: 40. Selected: 0.' in s and 'excluded from every rate: 1' in s
    assert all(t['status'] == 'not executed' for t in rows('trials'))


def _ledger(run, **fields):
    row = {'trial_id': 'gz_S1_open_space_s00_r1', 'execution_id': run.name, 'execution_index': '01', 'block': 'gz',
           'simulator': 'gz', 'scenario_key': 'S1', 'scenario': 'open_space', 'start_index': '0', 'pilot': 'False', **fields}
    with open(run.parent / 'ledger.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        w.writeheader()
        w.writerow(row)


def test_p2_a_ledger_pilot_flag_disagreeing_with_the_manifest_is_excluded_and_reported(tmp_path):
    run, _, _ = synthetic.build(tmp_path / 'runs')
    _ledger(run, pilot='True')
    out = tmp_path / 'out'
    ev.main([str(out), str(run)])
    r = list(csv.DictReader(open(out / 'runs.csv')))[0]
    assert r['pilot'] == 'True' and r['outcome_category'] == 'metadata_inconsistent'
    assert r['verified_mission'] == 'excluded' and 'pilot' in r['metadata_disagreements']
    assert list(csv.DictReader(open(out / 'trials.csv'))) == []


@pytest.mark.parametrize('field,value', [('scenario', 'standard'), ('start_index', '3'), ('execution_index', '02')])
def test_p2_any_disagreeing_identifier_excludes_the_execution(tmp_path, field, value):
    run, _, _ = synthetic.build(tmp_path / 'runs')
    _ledger(run, **{field: value})
    r = ev.Run(run)
    assert r.excluded_reason == 'metadata_inconsistent' and any(d.startswith(field) for d in r.metadata_disagreements)


def test_p2_consistent_ledger_keeps_a_benchmark_execution(tmp_path):
    run, _, _ = synthetic.build(tmp_path / 'runs')
    _ledger(run)
    r = ev.Run(run)
    assert r.excluded_reason is None and r.metadata_disagreements == [] and not r.pilot


def test_p2_missing_protocol_entry_is_excluded_as_incomplete(tmp_path):
    run, _, _ = synthetic.build(tmp_path / 'runs')
    m = json.load(open(run / 'manifest.json'))
    m['protocol_entry'] = None
    json.dump(m, open(run / 'manifest.json', 'w'))
    assert ev.Run(run).excluded_reason == 'metadata_incomplete'


def test_smoke_test_results_are_excluded(tmp_path):
    run, _, _ = synthetic.build(tmp_path / 'runs')
    res = json.load(open(run / 'result.json'))
    res.update(termination='smoke_test', infrastructure_failure=None)
    json.dump(res, open(run / 'result.json', 'w'))
    assert ev.Run(run).excluded_reason == 'smoke_test'


def test_a_completed_leg_without_an_arrival_record_is_not_called_incomplete(tmp_path):
    """Pilot-02: Nav2-completed reobservation turns have no `arrival` event; their stage rows said
    'no arrival (leg not completed)'. Only a leg without a successful terminal is incomplete."""
    run, ext, _ = synthetic.build(tmp_path / 'runs')
    events = [json.loads(line) for line in open(ext / 'diagnostics.jsonl')]
    base = {'planning_round': 0, 'route_batch': 0, 'attempt': 0, 'wall_ns': 0, 'monotonic_s': 0.0}
    extra = [{**base, 'event': 'navigation_goal', 'stamp_ns': 200_000_000, 'generation': 90, 'purpose': 'reobservation',
              'goal_map': [0.0, 0.0, 0.3]},
             {**base, 'event': 'navigation_terminal', 'stamp_ns': 250_000_000, 'generation': 90, 'ok': True,
              'cancelled': False, 'detail': 'status=4'},
             {**base, 'event': 'navigation_goal', 'stamp_ns': 260_000_000, 'generation': 91, 'purpose': 'reobservation',
              'goal_map': [0.0, 0.0, 0.6]},
             {**base, 'event': 'navigation_terminal', 'stamp_ns': 280_000_000, 'generation': 91, 'ok': False,
              'cancelled': True, 'detail': 'status=5'}]
    events = sorted(events + extra, key=lambda x: x['stamp_ns'])
    for i, x in enumerate(events, 1):
        x['seq'] = i
    (ext / 'diagnostics.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in events))
    out = tmp_path / 'out'
    assert ev.main([str(out), str(run)]) == 0
    stages = {r['generation']: r for r in csv.DictReader(open(out / 'stages.csv'))}
    assert stages['90']['independent_reason'].startswith('no arrival record')
    assert stages['91']['independent_reason'] == 'no arrival (leg not completed)'
    assert stages['90']['xy_verdict'] == 'not required'
