"""Isaac evaluation tooling: stable-window alignment, Isaac G1 truth, entity logger, room blocks."""
import csv
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

import batch_runner as br
import frames as fr
import loaders as ld
from frames import Series, compose

TOOL = Path(__file__).resolve().parents[1]
ISAAC = TOOL / 'protocol/final_eval_isaac.yaml'
PILOTS = TOOL / 'protocol/final_eval_isaac_pilots.yaml'


def _scene(T, *, correction=None, motion_ms=6000, end_ms=8000, map_odom_change=(0.0, 0.0, 0.0)):
    """Robot still until motion_ms; map->odom gets a transient 1-cell correction at `correction`
    (t0_ms, t1_ms, dx) and a step to map_odom_change from 1000 ms before motion."""
    def true(t):
        return (0.0, 0.0, 0.0) if t <= motion_ms else (min(1.0, (t - motion_ms) / 2000), 0.0, 0.0)
    truth = Series([(t * 1_000_000,) + compose(T, true(t)) for t in range(0, end_ms + 1, 25)])
    rows = []
    for t in range(500, end_ms + 1, 20):
        m = [0.0, 0.0, 0.0]
        if correction and correction[0] <= t < correction[1]:
            m[0] = correction[2]
        rows.append((t * 1_000_000, 'map', 'odom', *m))
        # odom = true pose in the map frame minus the map->odom offset (so map pose = truth exactly
        # except during the transient, where the estimate is off by dx)
        p = true(t)
        rows.append((t * 1_000_000, 'odom', 'base_link', p[0], p[1], p[2]))
    return truth, fr.map_pose_series(rows)


def test_stable_window_excludes_a_transient_map_odom_correction():
    T = (-0.1374, 0.186, -1.933)
    truth, mp = _scene(T, correction=(1950, 2150, 0.0099))
    a = fr.initial_alignment(truth, mp)
    assert a.status == 'ok' and a.method == 'stable_window'
    assert a.window_ns[0] >= 2_150_000_000 and a.window_ns[1] < fr.first_motion_ns(truth) - 200_000_000
    assert a.spread_xy_m == pytest.approx(0.0, abs=1e-9)       # the transient is outside the window
    assert a.sensitivity['shift_xy_m'] < 1e-6                     # the median over all pairs agrees
    assert a.T_world_map[:2] == pytest.approx(T[:2], abs=1e-9)
    assert set(a.robust) >= {'p95_xy_m', 'mad_xy_m', 'p95_yaw_rad', 'mad_yaw_rad', 'window_s'}


def test_without_a_two_second_stable_window_all_pre_motion_pairs_are_used_with_unchanged_limits():
    T = (1.0, 2.0, 0.5)
    truth = Series([(t * 1_000_000,) + T for t in range(0, 8001, 25)])
    rows = []
    for t in range(500, 8001, 20):
        dx = 0.004 * ((t // 500) % 2)               # map->odom alternates every 0.5 s: no 2 s stable window
        rows += [(t * 1_000_000, 'map', 'odom', dx, 0.0, 0.0), (t * 1_000_000, 'odom', 'base_link', -dx, 0.0, 0.0)]
    a = fr.initial_alignment(truth, fr.map_pose_series(rows))
    assert a.method == 'full_pre_motion' and a.status == 'ok'
    rows = [(t, p, c, 3 * x, y, yaw) for t, p, c, x, y, yaw in rows]   # 12 mm changes now break the 10 mm limit
    rows = [(t, p, c, x if p == 'map' else 0.0, y, yaw) for t, p, c, x, y, yaw in rows]
    b = fr.initial_alignment(truth, fr.map_pose_series(rows), criteria={'accept_statistic': 'max'})
    assert b.method == 'full_pre_motion' and 'translational spread' in b.status and b.T_world_map is None


def test_cross_checks_against_the_expected_transform_and_commanded_spawn():
    T = (0.2, -0.1, 1.9)
    truth, mp = _scene(T)
    ok = fr.initial_alignment(truth, mp, expected_T=T, expected_spawn=T)
    assert ok.status == 'ok' and ok.cross_check['delta_xy_m'] < 1e-9 and ok.cross_check['spawn_delta_xy_m'] < 1e-9
    bad = fr.initial_alignment(truth, mp, expected_T=(0.0, 0.0, 0.0), expected_spawn=T)
    assert bad.T_world_map is None and 'disagrees with the expected' in bad.status
    off = fr.initial_alignment(truth, mp, expected_spawn=(T[0] + 0.2, T[1], T[2]))
    assert off.T_world_map is None and 'commanded spawn' in off.status


def test_expected_transform_conventions_per_backend():
    spawn = (0.2, -0.1, 1.9)
    assert fr.expected_T_world_map('gz', spawn) == spawn          # odom starts at zero at the spawn
    assert fr.expected_T_world_map('isaac', spawn) == (0.0, 0.0, 0.0)   # odom seeded with the true spawn
    assert fr.expected_T_world_map('isaac', None) is None


def test_ground_truth_moving_inside_the_window_refuses_the_alignment():
    T = (0.0, 0.0, 0.0)
    truth = Series([(t * 1_000_000, 0.004 * (t / 6000), 0.0, 0.0) for t in range(0, 8001, 25)])
    rows = []
    for t in range(500, 8001, 20):
        rows += [(t * 1_000_000, 'map', 'odom', 0.0, 0.0, 0.0), (t * 1_000_000, 'odom', 'base_link', 0.004 * (t / 6000), 0, 0)]
    a = fr.initial_alignment(truth, fr.map_pose_series(rows))
    assert a.T_world_map is None and 'not stationary' in a.status


def _entities(path, rows):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['source', 'sim_ns', 'wall_ns', 'name', 'entity_id', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw', 'yaw'])
        w.writerows(rows)


def test_isaac_g1_stage_pose_is_measured_and_its_spread_reported(tmp_path):
    rows = [['stage_pose', i, i, 'bench_parking_demo_g1', '', 13.5 + 1e-4 * (i % 2), -3.6, 0.05, 0, 0, 0.7071, 0.7071, math.pi / 2]
            for i in range(10)]
    rows += [['rig', i, i, 'r100_0001/robot', '', 0.2, 0.0, 0.07, 0, 0, 0, 1, 0.0] for i in range(10)]
    _entities(tmp_path / 'isaac_entities.csv', rows)
    g1 = ld.isaac_g1(tmp_path)
    assert g1[:2] == pytest.approx((13.50005, -3.6), abs=1e-4) and g1[3].startswith('measured: isaac stage pose')
    s = ld.g1_spread(tmp_path, 'isaac')
    assert s['samples'] == 10 and s['max_xy_m'] <= 1e-4
    assert ld.isaac_g1(tmp_path / 'missing') is None


def test_commanded_spawn_comes_from_the_protocol_entry():
    assert ld.commanded_spawn({'protocol_entry': {'start_pose': [0.1, -0.2, 1.5]}}) == (0.1, -0.2, 1.5)
    assert ld.commanded_spawn({'protocol_entry': {'start_pose': None}}) is None
    assert ld.commanded_spawn(None) is None


def test_isaac_truth_logger_rows_label_the_robot_rig_and_stage_poses():
    import isaac_truth_logger as itl
    q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(0.25), w=math.cos(0.25))
    st = lambda x: SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=12, nanosec=5)),
                                   pose=SimpleNamespace(position=SimpleNamespace(x=x, y=1.0, z=0.05), orientation=q))
    rows = itl.rows_from_states(['r100_0001/robot', 'bench_parking_demo_g1'], [st(0.1), st(13.5)], 99)
    assert [r[0] for r in rows] == ['rig', 'stage_pose'] and rows[1][1] == 12_000_000_005 and rows[1][2] == 99
    assert rows[1][-1] == pytest.approx(0.5) and len(rows[0]) == len(itl.FIELDS)


def test_isaac_protocol_plans_40_interleaved_room_trials_with_room_specific_s3():
    p = br.load_protocol(ISAAC)
    trials = br.plan_trials(p)
    assert len(trials) == 40 and len({t['trial_id'] for t in trials}) == 40
    assert [t['block'] for t in trials[:4]] == ['roomA', 'roomB', 'roomA', 'roomB']
    for room, world, s3 in (('roomA', 'parking_demo', 'wall_adjacent_a'), ('roomB', 'parking_demo_s2', 'wall_adjacent_b')):
        mine = [t for t in trials if t['block'] == room]
        assert len(mine) == 20 and {t['world'] for t in mine} == {world} and {t['simulator'] for t in mine} == {'isaac'}
        assert {t['scenario'] for t in mine if t['scenario_key'] == 'S3'} == {s3}
        assert sorted({t['start_index'] for t in mine}) == [0, 1, 2, 3, 4]
        for i in range(5):           # each start pose is shared by all four scenarios of the room
            assert sorted(t['scenario_key'] for t in mine if t['start_index'] == i) == ['S1', 'S2', 'S3', 'S4']
    a0 = next(t for t in trials if t['block'] == 'roomA' and t['start_index'] == 0)['start_pose']
    b0 = next(t for t in trials if t['block'] == 'roomB' and t['start_index'] == 0)['start_pose']
    assert a0 != b0                  # per-room start-pose files
    env, cmd = br.command(p, ISAAC, trials[1], Path('/x') / f"{trials[1]['trial_id']}__x01")
    assert cmd[2] == 'isaac' and env['WORLD'] == 'parking_demo_s2' and 'START_X' in env and 'NOISE_SEED' not in env
    assert json.loads(env['PROTOCOL_ENTRY'])['start_pose'] == list(trials[1]['start_pose'])


def test_isaac_pilots_are_eight_labelled_pilots_one_per_room_and_scenario():
    p = br.load_protocol(PILOTS)
    pilots = br.plan_trials(p, pilot=True)
    assert len(pilots) == 8 and all(t['pilot'] and t['trial_id'].startswith('pilot_') for t in pilots)
    assert sorted((t['block'], t['scenario_key']) for t in pilots) == sorted(
        (r, f'S{k}') for r in ('roomA', 'roomB') for k in range(1, 5))
    assert p['output_root'] != br.load_protocol(ISAAC)['output_root']
    bench = br.load_protocol(ISAAC)
    for k in ('scenarios', 'blocks', 'order_seed', 'limits', 'infrastructure_retries', 'block_order'):
        assert p[k] == bench[k], k   # the pilots run the frozen benchmark matrix


def test_block_with_mismatched_scenario_keys_is_refused():
    p = br.load_protocol(ISAAC)
    p['blocks'][1]['scenarios'] = {'S1': 'open_space'}
    with pytest.raises(ValueError, match='scenario keys differ'):
        br.plan_trials(p)


def test_room_b_world_alias_uses_the_hospital_boxes_and_validation_runs_for_all_8_combinations():
    import scene_geometry as sg
    import validate_scenarios as vs
    from ridgeback_autonomy.mission import parking_scenarios as ps
    assert [b.name for b in sg.world_boxes('parking_demo_s2')] == [b.name for b in sg.world_boxes('parking_demo')]
    data = ps.load(str(TOOL.parents[1] / 'src/ridgeback_autonomy/config/parking_scenarios.yaml'))
    bench = br.load_protocol(ISAAC)
    for b in bench['blocks']:
        for key, name in br.block_scenarios(bench, b).items():
            r = vs.check(data, name, b['world'], 'isaac')
            assert r['overlaps'] == [], (b['name'], key, r['overlaps'])
            assert r['g1_hidden_from_robot_start_by_walls'], (b['name'], key)
            assert r['idealized_planner']['valid_total'] > 0, (b['name'], key)


def test_rest_onset_is_the_first_1_mm_1_s_rest_after_arrival():
    pts = [(t * 1_000_000, min(t, 3000) * 1e-4 if t < 3000 else 0.3 + 0.0004 * ((t // 100) % 2) * (t < 3500), 0.0, 0.0)
           for t in range(0, 8001, 25)]
    truth = Series(pts)
    t = fr.rest_onset(truth, 0, 8_000_000_000)
    assert t is not None and 3_000_000_000 <= t <= 3_600_000_000
    assert fr.rest_onset(truth, 0, 1_500_000_000) is None


def test_isaac_one_cell_slam_dither_is_accepted_on_the_median_deviation_and_reported():
    """Isaac pilot 1: map->odom alternates by one 1 cm cell while stationary; the maximum deviation is the
    cell size, the median deviation ~0. Owner decision 2026-12-06: accept on the median (limits unchanged)."""
    T = (0.0, 0.0, 0.0)
    truth = Series([(t * 1_000_000,) + T for t in range(0, 6001, 25)])
    rows = []
    for t in range(1000, 6001, 20):
        dx = -0.010005 if (t // 200) % 5 in (1, 3) else 0.0      # 40 % of the time one cell off
        rows += [(t * 1_000_000, 'map', 'odom', dx, 0.0, 0.0), (t * 1_000_000, 'odom', 'base_link', 0.0, 0.0, 0.0)]
    a = fr.initial_alignment(truth, fr.map_pose_series(rows), expected_T=(0.0, 0.0, 0.0))
    assert a.method == 'full_pre_motion' and a.status == 'ok'
    assert a.spread_xy_m == pytest.approx(0.010005, abs=1e-6)        # maximum still reported
    assert a.robust['accept_statistic'] == 'median' and a.robust['mad_xy_m'] < 1e-6
    assert a.T_world_map[:2] == pytest.approx((0.0, 0.0), abs=1e-9)
    legacy = fr.initial_alignment(truth, fr.map_pose_series(rows), criteria={'accept_statistic': 'max'})
    assert legacy.T_world_map is None and 'translational spread' in legacy.status
    assert fr.ALIGN['max_spread_m'] == 0.01 and fr.ALIGN['max_spread_rad'] == 0.01     # limits unchanged


def test_stop_file_ends_the_campaign_between_executions(tmp_path):
    p = br.load_protocol(PILOTS)
    trials = br.plan_trials(p, pilot=True)
    (tmp_path / 'STOP').write_text('')
    calls, logs = [], []
    rc = br.run_trials(p, PILOTS, trials, tmp_path, revalidate=lambda n: [], run=lambda *a, **k: calls.append(a), log=logs.append)
    assert rc == 2 and not calls and 'stop requested' in logs[-1]


def test_owner_approved_rerun_has_no_further_replacement():
    p = br.load_protocol(TOOL / 'protocol/final_eval_isaac_pilots_r2.yaml')
    assert br.retries_for(p, 'pilot_roomA_S1_open_space_s00_r1') == 0
    assert br.retries_for(p, 'pilot_roomB_S1_open_space_s00_r1') == 1
    assert p['output_root'] == br.load_protocol(PILOTS)['output_root'] and p['tag'] != br.load_protocol(PILOTS)['tag']
    bench = br.load_protocol(ISAAC)
    for k in ('scenarios', 'blocks', 'order_seed', 'limits', 'block_order', 'pilot'):
        assert p[k] == br.load_protocol(PILOTS)[k], k
    assert len(br.plan_trials(p, pilot=True)) == 8 and len(br.plan_trials(bench)) == 40


def test_revision_3_runs_only_the_pilots_without_an_outcome_with_the_remaining_replacements():
    """r3 (spawn fix): r2 pilots 1-2 completed with genuine outcomes and are not repeated; pilots 3-4 used
    their first execution on the defect, so only their replacement runs; pilots 5-8 keep one replacement."""
    r2, r3 = (br.load_protocol(TOOL / f'protocol/final_eval_isaac_pilots_{r}.yaml') for r in ('r2', 'r3'))
    planned = {t['trial_id']: t for t in br.plan_trials(r3, pilot=True)}
    before = {t['trial_id']: t for t in br.plan_trials(r2, pilot=True)}
    assert set(planned) == set(before) - {'pilot_roomA_S1_open_space_s00_r1', 'pilot_roomB_S1_open_space_s00_r1'}
    for tid, t in planned.items():
        assert t == before[tid], tid              # same start pose, world, scenario
    assert br.retries_for(r3, 'pilot_roomA_S2_standard_table_clear_s01_r1') == 0
    assert br.retries_for(r3, 'pilot_roomB_S2_standard_table_clear_s01_r1') == 0
    assert br.retries_for(r3, 'pilot_roomA_S3_wall_adjacent_a_s02_r1') == 1
    assert r3['tag'] == 'final-eval-isaac-pilots-r3' and r3['output_root'] == r2['output_root']
    for k in ('scenarios', 'blocks', 'order_seed', 'limits', 'block_order', 'infrastructure_retries'):
        assert r3[k] == r2[k], k


def test_analysis_script_imports_from_the_repository_and_its_statistics_are_sound():
    import importlib.util
    spec = importlib.util.spec_from_file_location('analyze_isaac_eval', TOOL / 'analyze_isaac_eval.py')
    an = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(an)
    assert an.TOOL == TOOL
    lo, hi = an.wilson(0, 5)
    assert lo == 0.0 and 0.4 < hi < 0.45                 # Wilson 95 %: 0/5 -> [0, 0.434]
    lo, hi = an.wilson(5, 5)
    assert hi == 1.0 and 0.55 < lo < 0.6
    assert an.wilson(0, 0) == (None, None)               # no denominator: no interval
    d = an.describe([1.0, 2.0, None, 4.0])
    assert d['n'] == 3 and d['missing'] == 1 and d['median'] == 2.0
