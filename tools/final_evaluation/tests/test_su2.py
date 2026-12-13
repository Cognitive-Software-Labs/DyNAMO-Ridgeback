"""C14 / supervisor update 2: task-scope departure checks beside the unchanged historical ones."""
import math

from evaluate import departure_su2, outline_gap

SQUARE = [(-0.5, -0.4), (0.5, -0.4), (0.5, 0.4), (-0.5, 0.4)]


def test_outline_gap_is_zero_inside_and_edge_distance_outside():
    assert outline_gap((0, 0, 0), (0.1, 0.1), SQUARE) == 0.0
    assert math.isclose(outline_gap((0, 0, 0), (-0.8, 0.0), SQUARE), 0.3)
    assert math.isclose(outline_gap((0, 0, math.pi / 2), (0.0, -0.8), SQUARE), 0.3)


def test_departure_passes_d1_d3_without_any_pose_accuracy():
    checks, m = departure_su2([0.34, 0.34, 0.5, 0.72], [0.34, 0.5, 0.72, 2.0], True, 0.694, 0.01)
    assert checks == {'D1_no_approach': 'pass', 'D2_left_interaction_region': 'pass',
                      'D3_continued_navigation': 'pass'}
    assert m['left_region_within_departure_leg'] is True


def test_approaching_g1_fails_d1():
    checks, _ = departure_su2([0.34, 0.31, 0.72], [0.34, 0.72], True, 0.694, 0.01)
    assert checks['D1_no_approach'] == 'fail'


def test_region_left_only_later_still_passes_d2_but_is_reported():
    checks, m = departure_su2([0.34, 0.60], [0.34, 0.60, 0.85], True, 0.810, 0.01)
    assert checks['D2_left_interaction_region'] == 'pass' and m['left_region_within_departure_leg'] is False


def test_no_continued_navigation_fails_d3_and_missing_truth_is_unavailable():
    checks, _ = departure_su2([0.34, 0.72], [0.34, 0.72], False, 0.694, 0.01)
    assert checks['D3_continued_navigation'] == 'fail'
    checks, _ = departure_su2([], [], None, 0.694, 0.01)
    assert checks['D1_no_approach'].startswith('unavailable')


def p3(**kw):
    from evaluate import p3_exclusion
    base = dict(pilot=False, smoke=False, infrastructure_failure=False, metadata_problem=None,
                interrupted=False, needs_review=False, reached_states=set(), terminal=None, timeout=False)
    base.update(kw)
    return p3_exclusion(**base)


def test_p3_exclusion_never_drops_a_parking_specific_failure():
    after = {'SEARCH_G1', 'STOPPING_EXPLORATION', 'LOCALIZE_G1'}
    assert p3(reached_states=after, interrupted=True) == (False, 'counted: interrupted or unclassified stack exit after confirmation')
    assert p3(reached_states=after, needs_review=True)[0] is False
    assert p3(reached_states=after, timeout=True) == (False, None)
    assert p3(reached_states=after | {'PARKING_PLANNING_FAILED'}, terminal='PARKING_PLANNING_FAILED') == (False, None)


def test_p3_excludes_only_mission_independent_or_inherited_cases():
    assert p3(infrastructure_failure=True, reached_states={'PARKED'})[0] is True
    assert p3(metadata_problem='metadata_inconsistent')[0] is True
    assert p3(pilot=True)[1] == 'not_a_benchmark_execution'
    assert p3(reached_states={'SEARCH_G1'}, timeout=True)[1].startswith('inherited_search_failure')
    assert p3(reached_states={'SEARCH_G1'}, interrupted=True)[0] is True


def _recording(tmp_path, *, rows='', status='complete', coverage_ok=True, errors=0, start=0.0, end=100.0,
               tamper=False):
    import hashlib, json
    body = 'sim_time_s,category,robot_path,other_path,max_impulse_ns\n' + rows
    (tmp_path / 'isaac_contacts.csv').write_text(body)
    cov = {k: coverage_ok for k in ('basket_support', 'basket_floor', 'basket_front_wall', 'basket_rear_wall',
                                    'basket_left_wall', 'basket_right_wall', 'chassis')}
    health = {'status': status, 'subscribed': True, 'monitored_bodies': ['/ridgeback/base_link'],
              'coverage': cov, 'callback_errors': errors, 'rows': rows.count('\n'),
              'start_sim_s': start, 'end_sim_s': end,
              'csv_sha256': hashlib.sha256(body.encode()).hexdigest()}
    (tmp_path / 'isaac_contacts.csv.health.json').write_text(json.dumps(health))
    if tamper:
        (tmp_path / 'isaac_contacts.csv').write_text('sim_time_s,category,robot_path,other_path,max_impulse_ns\n')


def test_contacts_only_count_from_a_healthy_complete_recording(tmp_path):
    import loaders as ld
    assert ld.load_contacts(tmp_path) == (None, 'no contact recording (health file missing)')
    _recording(tmp_path)                                                    # healthy, no contacts
    assert ld.load_contacts(tmp_path, (1.0, 90.0)) == ([], None)
    _recording(tmp_path, rows='1.0,robot_g1,/ridgeback/base_link,/World/G1/pelvis,0.4\n')
    rows, why = ld.load_contacts(tmp_path)
    assert why is None and [r['category'] for r in rows] == ['robot_g1']


def test_an_unhealthy_recording_is_never_no_contact(tmp_path):
    import loaders as ld
    for kw, word in ((dict(status='recording'), 'recording'), (dict(status='unavailable'), 'unavailable'),
                     (dict(coverage_ok=False), 'coverage'), (dict(errors=2), 'callback errors'),
                     (dict(tamper=True, rows='1.0,robot_object,/r,/World/t,0.1\n'), 'SHA-256')):
        _recording(tmp_path, **kw)
        rows, why = ld.load_contacts(tmp_path)
        assert rows is None and word in why, (kw, why)
    _recording(tmp_path, start=5.0, end=50.0)
    rows, why = ld.load_contacts(tmp_path, (1.0, 90.0))
    assert rows is None and 'does not cover' in why


def test_a_recording_without_clean_detach_counts_only_if_its_heartbeat_covers_the_evaluated_interval(tmp_path):
    """Strict rule (final method): the last heartbeat must be at or after the end of the evaluated mission
    interval (its terminal state) and the recording must start before it; otherwise not evaluable."""
    import json
    import loaders as ld
    _recording(tmp_path, status='recording', start=0.5)
    h = json.loads((tmp_path / 'isaac_contacts.csv.health.json').read_text())
    window = (1.0, 96.0)
    for hb, start, ok in ((96.5, 0.5, True), (96.0, 0.5, True), (95.9, 0.5, False), (99.0, 2.0, False)):
        h.update(heartbeat_sim_s=hb, heartbeat_rows=0, callbacks=0, start_sim_s=start)
        (tmp_path / 'isaac_contacts.csv.health.json').write_text(json.dumps(h))
        rows, why = ld.load_contacts(tmp_path, window)
        assert (rows == [] and 'covers the evaluated interval' in why) if ok else rows is None, (hb, start, why)
    assert ld.load_contacts(tmp_path)[0] is None                       # no interval: never "no contact"
