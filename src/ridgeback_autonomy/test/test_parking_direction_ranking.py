"""Parking direction order (supervisor clarification, 2026-12-10).

G1's left and right are equal by default; an optional operator side preference orders
the lateral tier only and never changes feasibility, a better tier, exploration or the
fallback to the other side; the strict a7b790e..a08636e order stays selectable.
"""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from rclpy.parameter import Parameter

from ridgeback_autonomy.mission.parking_feasibility import (
    candidate_groups, route_search_summary, select_path_candidate_explained,
)
from ridgeback_autonomy.mission.parking_planner import (
    DEFAULT_DIRECTION_RANKING, G1_CLASSES, LEGACY_DIRECTION_RANKING, DirectionRanking,
    parse_direction_tiers, plan_parking, preference, ranking_key, undecided_parking_positions,
)
from ridgeback_autonomy.mission.mission_manager_node import MissionState
from test_parking_planner import (
    APPROACH_FROM_WEST, CONFIG, EAST, NORTH, SOUTH, WEST, fill, grid, target,
)
from test_mission_manager import (  # noqa: F401 (fixture)
    FakePauseClient, FakeTfBuffer, PLAN_NOW_NS, enter_localization, localize, manager_factory,
    occupancy_map, trigger_response,
)
from test_parking_feasibility import Client, evaluate

PREFER_RIGHT = replace(DEFAULT_DIRECTION_RANKING, side_preference_enabled=True, preferred_side='right')
PREFER_LEFT = replace(DEFAULT_DIRECTION_RANKING, side_preference_enabled=True, preferred_side='left')


def facing(yaw, ranking=DEFAULT_DIRECTION_RANKING):
    return replace(target(), facing_yaw_rad=yaw, direction_ranking=ranking)


def point(t, offset_deg, r=0.5):
    a = t.facing_yaw_rad + math.radians(offset_deg)
    return t.x + r * math.cos(a), t.y + r * math.sin(a)


def labels_of(group, t):
    return {preference(c.task_x, c.task_y, t, None)[1] for c in group}


# ---------------------------------------------------------------- the ranking itself

@pytest.mark.parametrize('yaw', [EAST, NORTH, WEST, SOUTH, 0.7, -2.4])
def test_left_and_right_share_one_tier_by_default(yaw):
    t = facing(yaw)
    right, left = ranking_key(*point(t, -90), t, None), ranking_key(*point(t, 90), t, None)
    assert (right[2], left[2]) == ('g1_right', 'g1_left')        # the labels still say which side
    assert right[0] == left[0] == (0, 0) and right[1] == left[1] == 'g1_lateral'


def test_default_order_is_the_kinematic_one_lateral_then_gaps_then_front_and_rear():
    t = facing(WEST)
    key = lambda deg: ranking_key(*point(t, deg), t, None)[0]
    assert key(90) == key(-90) < key(37) == key(-143) < key(0) == key(180)


@pytest.mark.parametrize('yaw', [EAST, NORTH, WEST, SOUTH, 0.3])
def test_legacy_parameters_reproduce_the_strict_a08636e_order(yaw):
    # a08636e ranked by G1_CLASSES.index(label); every bearing must sort the same way.
    t = facing(yaw, LEGACY_DIRECTION_RANKING)
    seen = {}
    for deg in range(0, 360):
        key, _, label = ranking_key(*point(t, deg), t, None)
        seen.setdefault(label, set()).add(key)
    assert all(len(keys) == 1 for keys in seen.values())
    order = sorted(seen, key=lambda label: next(iter(seen[label])))
    assert order == [c for c in G1_CLASSES if c in seen]


@pytest.mark.parametrize('ranking,first,second', [(PREFER_RIGHT, 'g1_right', 'g1_left'),
                                                  (PREFER_LEFT, 'g1_left', 'g1_right')])
def test_a_side_preference_orders_the_lateral_tier_only(ranking, first, second):
    t = facing(WEST, ranking)
    key = {ranking_key(*point(t, deg), t, None)[2]: ranking_key(*point(t, deg), t, None)[0]
           for deg in (-90, 90, 37, 0, 180)}
    assert key[first] < key[second] < key['g1_other'] < key['g1_front'] == key['g1_rear']
    # preference() is the tier alone: it is what exploration and previews use.
    assert preference(*point(t, -90), t, None)[0] == preference(*point(t, 90), t, None)[0]


def test_without_a_heading_no_side_and_no_preference_exist():
    t = replace(target(), direction_ranking=PREFER_LEFT)
    labels = {ranking_key(*point(replace(t, facing_yaw_rad=0.0), d), t, APPROACH_FROM_WEST)[2]
              for d in range(0, 360, 15)}
    assert labels <= {'approach_side', 'approach_front', 'approach_back'}


@pytest.mark.parametrize('kwargs,match', [
    (dict(tiers=(('lateral',), ('front', 'rear'))), 'exactly once'),
    (dict(tiers=(('lateral', 'front'), ('front', 'rear', 'other'))), 'exactly once'),
    (dict(tiers=(('lateral',), ('back',), ('front', 'rear', 'other'))), 'unknown direction'),
    (dict(tiers=(('lateral',), (), ('front', 'rear', 'other'))), 'empty tier'),
    (dict(preferred_side='port'), 'parking_preferred_side'),
    # a split of right and left can only come from the side preference
    (dict(tiers=(('right',), ('left',), ('front', 'rear', 'other'))), 'unknown direction'),
])
def test_invalid_orders_are_refused(kwargs, match):
    with pytest.raises(ValueError, match=match):
        DirectionRanking(**kwargs)


def test_tier_strings_parse():
    assert parse_direction_tiers(['lateral', ' other ', 'front, rear']) == (
        ('lateral',), ('other',), ('front', 'rear'))


# ------------------------------------------------- batches, feasibility, exploration

def test_both_sides_are_in_the_first_lateral_batch_by_default():
    plan = plan_parking(grid(), facing(WEST), CONFIG, APPROACH_FROM_WEST)
    groups = candidate_groups(plan, APPROACH_FROM_WEST)
    assert labels_of(groups[0], plan.target) == {'g1_right', 'g1_left'}
    lateral = [g for g in groups if labels_of(g, plan.target) & {'g1_right', 'g1_left'}]
    assert groups[:len(lateral)] == lateral                # every lateral batch before any other


@pytest.mark.parametrize('ranking,first', [(PREFER_RIGHT, 'g1_right'), (PREFER_LEFT, 'g1_left')])
def test_the_preferred_side_is_checked_first_then_the_other_side(ranking, first):
    plan = plan_parking(grid(), facing(WEST, ranking), CONFIG, APPROACH_FROM_WEST)
    order = [next(iter(labels_of(g, plan.target))) for g in candidate_groups(plan, APPROACH_FROM_WEST)]
    other = {'g1_right': 'g1_left', 'g1_left': 'g1_right'}[first]
    assert list(dict.fromkeys(order))[:3] == [first, other, 'g1_other']


@pytest.mark.parametrize('heading', [WEST, EAST])
def test_a_preference_never_changes_which_poses_are_valid(heading):
    g = grid()
    fill(g, 2.4, 3.95, 3.6, 4.05, 100)
    status = lambda ranking: [(c.task_x, c.task_y, c.status if c.status != 'selected' else 'valid',
                               c.reason) for c in plan_parking(g, facing(heading, ranking), CONFIG,
                                                               APPROACH_FROM_WEST).candidates]
    assert status(DEFAULT_DIRECTION_RANKING) == status(PREFER_RIGHT) == status(PREFER_LEFT)


def test_a_blocked_preferred_side_falls_back_to_the_other_side():
    # G1 faces west: its right is north. A wall there leaves only the left in the lateral tier.
    g = grid()
    fill(g, 2.4, 3.95, 3.6, 4.05, 100)
    plan = plan_parking(g, facing(WEST, PREFER_RIGHT), CONFIG, APPROACH_FROM_WEST)
    assert plan.ok and plan.selected.preference_label == 'g1_left'
    first = candidate_groups(plan, APPROACH_FROM_WEST)[0]
    assert labels_of(first, plan.target) == {'g1_left'}


def test_a_preference_never_outranks_a_better_tier():
    # Only the non-preferred left and the diagonal gaps (a lower tier) remain valid.
    plan = plan_parking(grid(), facing(WEST, PREFER_RIGHT), CONFIG, APPROACH_FROM_WEST)
    for c in plan.candidates:
        if c.status in ('valid', 'selected') and preference(c.task_x, c.task_y, plan.target, None)[1] \
                not in ('g1_left', 'g1_other'):
            c.status = 'rejected'
    groups = candidate_groups(plan, APPROACH_FROM_WEST)
    assert labels_of(groups[0], plan.target) == {'g1_left'}


def test_a_preference_never_makes_the_mission_explore_for_its_side():
    # G1 faces west; its right (north) is unmapped, its left free: the undecided count
    # (which drives focused exploration) is the same with and without a preference.
    g = grid()
    fill(g, 1.5, 3.3, 4.5, 4.5, -1)
    counts = {name: undecided_parking_positions(g, facing(WEST, r), CONFIG)
              for name, r in (('none', DEFAULT_DIRECTION_RANKING), ('right', PREFER_RIGHT),
                              ('left', PREFER_LEFT))}
    assert counts['none'] == counts['right'] == counts['left'] > 0


def test_route_search_names_the_lateral_class():
    plan = plan_parking(grid(), facing(WEST), CONFIG, APPROACH_FROM_WEST)
    assert [e['class'] for e in route_search_summary(plan, APPROACH_FROM_WEST)][0] == 'g1_lateral'
    plan = plan_parking(grid(), facing(WEST, PREFER_LEFT), CONFIG, APPROACH_FROM_WEST)
    assert [e['class'] for e in route_search_summary(plan, APPROACH_FROM_WEST)][:2] == [
        'g1_left', 'g1_right']


# ------------------------------------------------------------- final tie-breaking

def cand(x, y, *, reach=0.0, clearance=0.2, length=4.0):
    return SimpleNamespace(base_x=x, base_y=y, reach_error_m=reach, clearance_m=clearance,
                           path_length_m=length)


def test_the_tie_break_chain_and_its_reported_criterion():
    a, b = cand(3.0, 3.6), cand(3.0, 2.4)                       # mirror images about G1 at (3, 3)
    assert select_path_candidate_explained([a], .05) == (a, 'only_candidate')
    assert select_path_candidate_explained([a, replace_(b, reach=.2)], .05) == (a, 'reach')
    assert select_path_candidate_explained([a, replace_(b, clearance=.3)], .05)[1] == 'clearance'
    assert select_path_candidate_explained([a, replace_(b, length=3.0)], .05)[1] == 'route_length'
    # Equal on every criterion: the robot's side of G1 decides, whichever label it has.
    assert select_path_candidate_explained([a, b], .05, (3.0, 5.0)) == (a, 'robot_distance')
    assert select_path_candidate_explained([a, b], .05, (3.0, 1.0)) == (b, 'robot_distance')
    # Nothing distinguishes them: reported, not hidden.
    assert select_path_candidate_explained([a, b], .05, (5.0, 3.0))[1] == 'residual_order'
    assert select_path_candidate_explained([a, b], .05)[1] == 'residual_order'


def replace_(c, **kw):
    names = {'reach': 'reach_error_m', 'clearance': 'clearance_m', 'length': 'path_length_m'}
    return SimpleNamespace(**{**vars(c), **{names[k]: v for k, v in kw.items()}})


# ------------------------------------------------------------------ the node

def node(manager_factory, monkeypatch, overrides, blocked=()):
    m = manager_factory(tf_buffer=FakeTfBuffer(stamp_ns=PLAN_NOW_NS),
                        pause_client=FakePauseClient(trigger_response(True, 'safe')),
                        overrides=list(overrides))
    m.state_publisher.publish = lambda msg: None
    m.parking_marker_publisher.publish = lambda msg: None
    m._on_map(occupancy_map())
    enter_localization(m)
    m.target_heading = SimpleNamespace(yaw_rad=WEST, support_points=200, inlier_fraction=1.0)
    m._observe_target_body = lambda: None
    localize(m)
    checked = []

    def route(path, candidate, *a, **k):
        label = preference(candidate.task_x, candidate.task_y, m.parking_plan.target, None)[1]
        checked.append(label)
        return 'path_footprint_occupied' if label in blocked else None
    monkeypatch.setattr('ridgeback_autonomy.mission.mission_manager_node.path_rejection', route)
    client = Client()
    m.compute_path_client = client
    m.path_check_budget = 100
    return m, client, checked


def test_node_default_checks_both_sides_together(manager_factory, monkeypatch):
    m, client, checked = node(manager_factory, monkeypatch, [])
    assert m.direction_ranking == DEFAULT_DIRECTION_RANKING
    evaluate(m, client)
    assert m.state == MissionState.PARKING_PATH_FEASIBLE
    assert {'g1_right', 'g1_left'} <= set(checked[:m.path_candidates_per_class])
    assert m.parking_plan.selected.preference_label in ('g1_right', 'g1_left')


@pytest.mark.parametrize('side,other', [('left', 'right'), ('right', 'left')])
def test_node_preference_first_then_fallback(manager_factory, monkeypatch, side, other):
    params = [Parameter('parking_side_preference_enabled', value=True),
              Parameter('parking_preferred_side', value=side)]
    m, client, checked = node(manager_factory, monkeypatch, params)
    evaluate(m, client)
    assert m.parking_plan.selected.preference_label == f'g1_{side}'
    assert set(checked) == {f'g1_{side}'}
    # The preferred side blocked: the other lateral side, not a refusal and not a lower tier.
    m, client, checked = node(manager_factory, monkeypatch, params, blocked=(f'g1_{side}',))
    evaluate(m, client)
    assert m.state == MissionState.PARKING_PATH_FEASIBLE
    assert m.parking_plan.selected.preference_label == f'g1_{other}'
    assert checked.index(f'g1_{other}') > max(i for i, c in enumerate(checked) if c == f'g1_{side}')


@pytest.mark.parametrize('params', [
    [Parameter('parking_preferred_side', value='port')],
    [Parameter('parking_direction_tiers', value=['lateral', 'front'])],
])
def test_node_refuses_an_invalid_order(manager_factory, params):
    with pytest.raises(ValueError):
        manager_factory(overrides=params)
