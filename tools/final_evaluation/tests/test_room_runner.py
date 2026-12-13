"""Single-room benchmark preparation (post-meeting, 2026-12-10): trial-file planning and protocol gates."""
import json
from collections import Counter
from pathlib import Path

import pytest
import yaml

import batch_runner as br

TOOL = Path(__file__).resolve().parents[1]
FINAL = TOOL / 'protocol' / 'final_eval_room.yaml'
DEV = TOOL / 'protocol' / 'final_eval_room_dev.yaml'


def test_the_final_room_protocol_is_approved_and_plans_64_crossed_trials():
    p = br.load_protocol(FINAL)
    # Approved by the owner on 2026-12-10 for the evaluated method (tag final-eval-room-benchmark).
    assert p['approved'] is True and p['tag'] == 'final-eval-room-benchmark'
    trials = br.plan_trials(p)
    assert len(trials) == 64 and len({t['trial_id'] for t in trials}) == 64
    cats = Counter(t['scenario_key'][:2] for t in trials)
    assert cats == {'S1': 16, 'S2': 16, 'S3': 16, 'S4': 16}
    doc = json.load(open(TOOL / 'room' / 'trials_final.json'))
    cells = Counter((t['category'], t['robot_start']['region']) for t in doc['trials'])
    assert len(cells) == 32 and set(cells.values()) == {2}          # category x region crossed, twice each
    assert all(t['world'] == 'parking_room' and t['start_pose'] and t['noise_seed'] for t in trials)
    env, cmd = br.command(p, FINAL, trials[0], Path('/x') / f"{trials[0]['trial_id']}__x01")
    assert env['WORLD'] == 'parking_room' and cmd[3] == trials[0]['scenario'] and 'START_YAW' in env


def test_development_trials_never_form_a_benchmark_block(tmp_path):
    p = yaml.safe_load(FINAL.read_text())
    p['blocks'][0]['trials_file'] = 'room/trials_dev.json'
    with pytest.raises(ValueError, match='development'):
        br.plan_trials(p)


def test_pilot_mode_uses_the_development_set_only():
    p = br.load_protocol(DEV)
    trials = br.plan_trials(p, pilot=True)
    assert len(trials) == (p.get('pilot_limit') or 10)                # the runner-test protocol limits its pilots
    assert all(t['pilot'] and t['scenario'].startswith('room_dev_') for t in trials)
    assert br.plan_trials(p) == []                   # its benchmark block is disabled


def test_final_and_development_sets_share_no_scene_or_start():
    dev = json.load(open(TOOL / 'room' / 'trials_dev.json'))['trials']
    fin = json.load(open(TOOL / 'room' / 'trials_final.json'))['trials']
    assert not {t['trial_id'] for t in dev} & {t['trial_id'] for t in fin}
    assert not {(t['robot_start']['x'], t['robot_start']['y']) for t in dev} & \
        {(t['robot_start']['x'], t['robot_start']['y']) for t in fin}
