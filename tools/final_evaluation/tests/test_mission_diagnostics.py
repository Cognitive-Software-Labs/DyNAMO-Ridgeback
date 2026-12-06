"""The mission's evaluation diagnostics: records are produced along existing test missions, the
missions' own assertions still hold (behaviour unchanged), and recording can never raise.
Needs the ROS workspace sourced (it reuses src/ridgeback_autonomy/test fixtures)."""
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / 'src/ridgeback_autonomy/test'))
pytest.importorskip('rclpy')

from ridgeback_autonomy.mission import mission_manager_node as mmn  # noqa: E402
from test_mission_manager import manager_factory  # noqa: E402,F401 (fixture)
import test_parking_mission_navigation as nav_tests  # noqa: E402
import test_parking_feasibility as feas_tests  # noqa: E402


@pytest.fixture
def grids(monkeypatch):
    """Every planning-grid snapshot actually handed to the publisher."""
    out = []
    original = mmn.MissionManagerNode._diag_publish_grid

    def recording(self, grid):
        real = self.planning_grid_publisher
        if not getattr(real, '_recording', False):
            class Rec:
                _recording = True

                def publish(self_, msg):
                    out.append(msg)
                    real.publish(msg)
            self.planning_grid_publisher = Rec()
        return original(self, grid)
    monkeypatch.setattr(mmn.MissionManagerNode, '_diag_publish_grid', recording)
    return out


@pytest.fixture
def records(monkeypatch):
    out = []
    original = mmn.MissionManagerNode._diag

    def recording(self, event, build=None, **fields):
        pub = self.diagnostics_publisher
        if not getattr(pub, '_recording', False):
            real = pub

            class Rec:
                _recording = True

                def publish(self_, msg):
                    out.append(json.loads(msg.data))
                    real.publish(msg)
            self.diagnostics_publisher = Rec()
        original(self, event, build, **fields)
    monkeypatch.setattr(mmn.MissionManagerNode, '_diag', recording)
    return out


def test_full_mission_records_every_stage_and_keeps_its_behaviour(manager_factory, monkeypatch, records):
    nav_tests.test_full_mission_parks_waits_and_returns_to_start(manager_factory, monkeypatch)
    events = [r['event'] for r in records]
    for e in ('route_check_result', 'candidate_selected', 'navigation_goal', 'arrival', 'stop_confirmed',
              'wait_start', 'wait_end', 'departure_connector', 'navigation_terminal', 'transition'):
        assert e in events, e
    legs = [r['leg'] for r in records if r['event'] == 'arrival']
    assert legs == ['preparking', 'parking', 'departure', 'start']
    sel = next(r for r in records if r['event'] == 'candidate_selected')
    assert sel['validated_route_map'] and len(sel['final_pose_map']) == 3
    assert all(isinstance(r['stamp_ns'], int) and isinstance(r['wall_ns'], int) for r in records)
    goals = [r for r in records if r['event'] == 'navigation_goal']
    assert goals[0]['goal_map'] == pytest.approx(sel['preparking_pose_map'], abs=1e-3)


def test_vetoed_attempt_records_the_veto_cancel_stop_and_retry(manager_factory, monkeypatch, records):
    nav_tests.test_a_vetoed_attempt_stops_relocalizes_and_tries_another_direction(manager_factory, monkeypatch)
    events = [r['event'] for r in records]
    assert 'attempt_failed' in events and 'stop_confirmed' in events
    failed = next(r for r in records if r['event'] == 'attempt_failed')
    assert failed['reason'].startswith('lidar_clearance')


def test_diag_never_raises():
    class Broken:
        def publish(self, msg):
            raise RuntimeError('publisher gone')
    fake = SimpleNamespace(diagnostics_publisher=Broken(), get_clock=lambda: (_ for _ in ()).throw(RuntimeError('x')),
                           get_logger=lambda: SimpleNamespace(warning=lambda *_: None), _diag_failed=False)
    mmn.MissionManagerNode._diag(fake, 'event', lambda: 1 / 0)      # failing builder
    mmn.MissionManagerNode._diag(fake, 'event', x=1)                 # failing clock / publisher
    assert fake._diag_failed is True


def test_diag_route_and_json_helpers():
    assert mmn._diag_route([(1, 2, 3, 4)]) == [[1.0, 2.0, 3.0]]
    import numpy as np
    assert json.loads(json.dumps({'a': np.float64(1.5), 'b': np.array([1, 2])}, default=mmn._diag_json)) == {'a': 1.5, 'b': [1, 2]}


def test_planning_grid_snapshot_identity_and_route_batches(manager_factory, monkeypatch, records, grids):
    import hashlib
    nav_tests.test_full_mission_parks_waits_and_returns_to_start(manager_factory, monkeypatch)
    rnd = next(r for r in records if r['event'] == 'planning_round')
    snap = rnd['map']['snapshot']
    assert snap['published'] and grids
    msg = grids[-1]
    assert hashlib.md5(bytes(msg.data.tobytes() if hasattr(msg.data, 'tobytes') else bytes(msg.data))).hexdigest() == snap['md5_int8']
    assert msg.info.width == rnd['map']['width'] and msg.info.height == rnd['map']['height']
    assert any(r['event'] == 'route_evaluation_deadline' for r in records)
    ends = [r for r in records if r['event'] == 'route_batch_end']
    assert ends and ends[-1]['reason'].startswith('selection') and ends[-1]['duration_monotonic_s'] >= 0
    req = [r for r in records if r['event'] == 'route_check_request']
    res = [r for r in records if r['event'] == 'route_check_result']
    assert len(req) == len(res) and all('request_timeout_s' in r for r in req)


def test_goal_purposes_and_arrival_generations(manager_factory, monkeypatch, records):
    nav_tests.test_full_mission_parks_waits_and_returns_to_start(manager_factory, monkeypatch)
    goals = {r['generation']: r for r in records if r['event'] == 'navigation_goal'}
    assert [g['purpose'] for g in goals.values()][:4] == ['preparking', 'final', 'departure_after_parking',
                                                          'return_after_interaction']
    arrivals = [r for r in records if r['event'] == 'arrival']
    assert all(a['generation'] in goals for a in arrivals)
    assert [goals[a['generation']]['purpose'] for a in arrivals] == ['preparking', 'final', 'departure_after_parking',
                                                                    'return_after_interaction']
    ws, we = (next(r for r in records if r['event'] == e) for e in ('wait_start', 'wait_end'))
    assert ws['parked_settled_ns'] == we['parked_settled_ns'] is not None


def test_veto_carries_its_generation_and_recovery_purposes(manager_factory, monkeypatch, records):
    nav_tests.test_a_vetoed_attempt_stops_relocalizes_and_tries_another_direction(manager_factory, monkeypatch)
    purposes = [r['purpose'] for r in records if r['event'] == 'navigation_goal']
    assert 'departure_recovery' in purposes or 'reobservation' in purposes


def test_planner_timeout_records_the_in_flight_request(manager_factory, monkeypatch, records):
    feas_tests.test_planner_timeout_cancels_without_releasing_unresolved_goal(manager_factory, monkeypatch)
    outcomes = [r['outcome'] for r in records if r['event'] == 'route_check_result']
    assert 'timeout_enforced' in outcomes
    assert any(r['event'] == 'route_batch_end' and 'planner_timeout' in r['reason'] for r in records)


def test_spent_budget_closes_the_batch(manager_factory, monkeypatch, records):
    feas_tests.test_a_spent_budget_never_claims_an_unchecked_class_blocked(manager_factory, monkeypatch)
    assert any(r['event'] == 'route_batch_end' and r['reason'] == 'route_budget_exhausted' for r in records)


# ---- pre-pilot check, point 1: where the node sets the shared route-evaluation deadline ----------

def test_the_deadline_is_renewed_only_when_post_planning_settlement_was_awaited(manager_factory, monkeypatch, records):
    feas_tests.test_slow_geometry_waits_for_fresh_real_odometry_before_path_checks(manager_factory, monkeypatch)
    d = [r for r in records if r['event'] == 'route_evaluation_deadline']
    assert [r['context'] for r in d] == ['geometric candidates ready', 'renewed: post-planning motion settled']
    assert d[1]['deadline_monotonic_s'] > d[0]['deadline_monotonic_s']
    assert all(r['timeout_s'] == 10.0 for r in d)


def test_moving_to_the_next_batch_or_class_never_renews_the_deadline(manager_factory, monkeypatch, records):
    feas_tests.test_the_log_names_each_class_and_why_the_search_moved_on(manager_factory, monkeypatch)
    batches = [r for r in records if r['event'] == 'route_batch']
    deadlines = [r for r in records if r['event'] == 'route_evaluation_deadline']
    assert len(batches) >= 2 and len({b.get('preference') for b in batches}) >= 2
    assert len(deadlines) == len({r['planning_round'] for r in records if r['event'] == 'planning_round'}) == 1
