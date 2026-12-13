"""Final-method evaluator: placement region boundaries, rotated frames, missing data, route validation."""
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

import final_method as fm

REGION_FILE = Path(__file__).resolve().parents[3] / 'src/ridgeback_autonomy/config/placement_region_D.yaml'


@pytest.fixture(scope='module')
def region():
    return fm.load_region_doc(REGION_FILE)


def parked_robot(d, bearing_deg, g1=(2.0, -1.0, 0.7), task_x=-0.325):
    """Robot pose that puts the basket centre at distance d and signed bearing from G1, rear toward G1."""
    a = g1[2] + math.radians(bearing_deg)
    bx, by = g1[0] + d * math.cos(a), g1[1] + d * math.sin(a)
    yaw = a                                     # base +x points away from G1
    return (bx - math.cos(yaw) * task_x, by - math.sin(yaw) * task_x, yaw)


def test_the_region_file_is_the_generated_development_region(region):
    assert region['task_x'] == pytest.approx(-0.325) and region['span'] == (70.0, 110.0)
    assert region['lower'] == pytest.approx(0.320) and region['d_max'][90.0] == pytest.approx(0.525)


@pytest.mark.parametrize('side', [1, -1])
def test_inside_and_just_outside_the_reach_edge(region, side):
    for b, cap in ((90.0, 0.525), (80.0, 0.52), (72.0, 0.515)):
        g1 = (2.0, -1.0, 0.7)
        d, s = fm.basket_vector(parked_robot(cap - 0.001, side * b, g1), g1, region['task_x'])
        assert fm.placement_check(d, s, region)[0] == 'pass'
        d, s = fm.basket_vector(parked_robot(cap + 0.002, side * b, g1), g1, region['task_x'])
        assert fm.placement_check(d, s, region)[0] == 'fail'


def test_bearing_span_and_lower_edge_boundaries(region):
    g1 = (0.0, 0.0, 0.0)
    for b, expected in ((70.5, 'pass'), (69.0, 'fail'), (109.5, 'pass'), (111.0, 'fail'), (0.0, 'fail'), (180.0, 'fail')):
        d, s = fm.basket_vector(parked_robot(0.45, b, g1), g1, region['task_x'])
        assert fm.placement_check(d, s, region)[0] == expected, b
    d, s = fm.basket_vector(parked_robot(0.31, 90.0, g1), g1, region['task_x'])
    assert fm.placement_check(d, s, region)[1]['why'].startswith('closer than')


@pytest.mark.parametrize('rot', [0.0, 0.9, -2.5, math.pi])
def test_verdicts_do_not_depend_on_the_world_frame(region, rot):
    g1 = (1.0 * math.cos(rot) - 3.0 * math.sin(rot), 1.0 * math.sin(rot) + 3.0 * math.cos(rot), 0.3 + rot)
    d, s = fm.basket_vector(parked_robot(0.46, -88.0, g1), g1, region['task_x'])
    assert d == pytest.approx(0.46) and s == pytest.approx(-88.0)
    assert fm.placement_check(d, s, region)[0] == 'pass'


def test_signed_bearing_left_is_positive(region):
    g1 = (0.0, 0.0, math.pi / 2)            # G1 faces +y; its left is -x
    d, s = fm.basket_vector(parked_robot(0.45, 90.0, g1), g1, region['task_x'])
    assert s == pytest.approx(90.0)
    assert fm.placement_check(d, s, region)[1]['side'] == 'left'


def test_combine_never_turns_missing_evidence_into_a_pass():
    assert fm.combine(['pass', 'pass']) == 'pass'
    assert fm.combine(['pass', 'unavailable: x']) == 'unavailable: x'
    assert fm.combine(['unavailable: x', 'fail']) == 'fail'
    assert fm.combine([]).startswith('unavailable')


class FakeRun:
    def __init__(self, events):
        self._e = events

    def events(self, name):
        return [e for e in self._e if e.get('event') == name]


def test_route_validated_requires_a_sent_revalidation_before_every_follow_path():
    ok = FakeRun([{'event': 'validated_leg', 'seq': 1, 'state': 'navigating_to_preparking', 'result': 'sent'},
                  {'event': 'navigation_goal', 'seq': 2, 'state': 'NAVIGATING_TO_PREPARKING',
                   'action': 'nav2_msgs.action._follow_path.FollowPath_Goal'},
                  {'event': 'validated_leg', 'seq': 3, 'state': 'navigating_to_parking', 'result': 'sent'},
                  {'event': 'navigation_goal', 'seq': 4, 'state': 'NAVIGATING_TO_PARKING',
                   'action': 'nav2_msgs.action._follow_path.FollowPath_Goal'}])
    assert fm.route_validated(ok) == 'pass'
    nav2 = FakeRun([{'event': 'navigation_goal', 'seq': 2, 'state': 'NAVIGATING_TO_PREPARKING',
                     'action': 'nav2_msgs.action._navigate_to_pose.NavigateToPose_Goal'}])
    assert fm.route_validated(nav2) == 'fail'
    unchecked = FakeRun([{'event': 'validated_leg', 'seq': 1, 'state': 'navigating_to_parking',
                          'result': 'lidar_clearance: x'},
                         {'event': 'navigation_goal', 'seq': 2, 'state': 'NAVIGATING_TO_PARKING',
                          'action': 'FollowPath_Goal'}])
    assert fm.route_validated(unchecked) == 'fail'
    assert fm.route_validated(FakeRun([])).startswith('unavailable')


def test_historical_runs_are_not_applicable_and_missing_truth_is_unavailable(region):
    checks, verdict, _ = fm.evaluate_final(SimpleNamespace(), [], [], None, approx_clearance=None,
                                           departure_su2=None, outline_gap=None, footprint=None,
                                           radius=0.694, resolution=0.01, wait_check=None)
    assert verdict.startswith('not_applicable')
    run = SimpleNamespace(truth_at=lambda t: None, g1=None, g1_measured=False, contacts=None,
                          contacts_reason='no contact recording (health file missing)',
                          events=lambda name: [], truth_timebase='sim', truth=SimpleNamespace(t=[]))
    parked = [{'attempt': 1, 'wait_start_ns': 10, 'wait_end_ns': 20, 'checks': {'stationary_wait': 'pass'}}]
    checks, verdict, _ = fm.evaluate_final(
        run, [], parked, region, approx_clearance=lambda r, a, b: (None, None, 'no geometry'),
        departure_su2=None, outline_gap=None, footprint=None, radius=0.694, resolution=0.01,
        wait_check=lambda a: a['checks']['stationary_wait'])
    assert checks['placement_in_physical_region'].startswith('unavailable')
    assert checks['no_contact'].startswith('unavailable') and checks['clearance_nonnegative'].startswith('unavailable')
    assert not verdict.startswith('pass')
