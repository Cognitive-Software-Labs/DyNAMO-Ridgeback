"""Post-meeting stage (2026-12-10): basket F region (all-around, schema 2), equal lateral ranking with
non-lateral fallback, side preference, the single-room world and its trial generator."""

import math
from dataclasses import replace
from pathlib import Path

import pytest
import yaml

from ridgeback_autonomy.mission import parking_scenarios
from ridgeback_autonomy.mission.parking_planner import (
    DirectionRanking, load_placement_region, plan_parking, relative_bearing_deg,
)
from rclpy.parameter import Parameter
from test_mission_manager import manager_factory  # noqa: F401 (fixture)
from test_parking_planner import APPROACH_FROM_WEST, CONFIG, fill, grid, target

CONFIG_DIR = Path(__file__).resolve().parents[1] / 'config'
REGION_F = CONFIG_DIR / 'placement_region_F.yaml'
WEST = math.pi


@pytest.fixture(scope='module')
def cfg_f():
    region, tx, ty = load_placement_region(str(REGION_F))
    return replace(CONFIG, region=region, task_point_x_base_m=tx, task_point_y_base_m=ty,
                   reach_max_m=max(r for _, r in region.upper_edge), reach_allowance_m=0.0,
                   candidate_generator='polar')


def facing(yaw, **kw):
    return replace(target(), facing_yaw_rad=yaw, **kw)


def test_region_f_is_all_around_with_the_basket_f_task_point(cfg_f):
    doc = yaml.safe_load(REGION_F.read_text())
    assert doc['schema'] == 'ridgeback_placement_region/2' and doc['basket_variant'] == 'F'
    assert cfg_f.task_point_x_base_m == pytest.approx(-0.270)
    assert cfg_f.region.bearing_abs_deg == (0.0, 180.0)
    # One planned upper edge for every bearing: the lateral reach edge (G1 assumed to turn for the others).
    upper = doc['planned']['upper_edge_by_bearing_m']
    assert upper[0][1] == upper[-1][1] == pytest.approx(doc['rotation_assumption']['d_max_m'] - doc['allowances']['u_far_m'])
    # The keep-out is unchanged (0.19 disc + 0.10 reference margin): the planned lower edge follows from it.
    assert doc['planned']['lower_edge_m_informational'] == pytest.approx(0.29 + 0.4851 - 0.270, abs=1e-4)
    assert doc['planned']['band_width_m'] > 0


def test_an_empty_planned_region_is_refused(tmp_path):
    doc = yaml.safe_load(REGION_F.read_text())
    doc['planned']['status'] = 'EMPTY: test'
    p = tmp_path / 'empty.yaml'
    p.write_text(yaml.safe_dump(doc))
    with pytest.raises(ValueError, match='empty'):
        load_placement_region(str(p))


def test_open_floor_selects_a_lateral_pose_inside_the_planned_band(cfg_f):
    plan = plan_parking(grid(), facing(WEST), cfg_f, APPROACH_FROM_WEST, rays=False)
    assert plan.ok and plan.selected.preference_label in ('g1_right', 'g1_left')
    lo = 0.29 + 0.4851 - 0.270
    assert lo - 1e-3 <= plan.selected.reach_m <= cfg_f.region.upper_m(90.0) + 1e-6
    valid = [c for c in plan.candidates if c.status in ('valid', 'selected')]
    labels = {c.preference_label for c in valid if c.preference_label}
    # All-around generation: non-lateral candidates exist as valid fallbacks.
    bearings = {round(relative_bearing_deg(c.task_x, c.task_y, plan.target)) for c in valid}
    assert min(bearings) < 30 and max(bearings) > 150, bearings
    assert {'g1_right', 'g1_left'} <= labels


def _block(g, x0, x1, y0, y1):
    fill(g, x0, y0, x1, y1, 100)
    return g


def test_both_lateral_sides_blocked_falls_back_to_a_non_lateral_pose(cfg_f):
    # G1 at (3, 3) facing west (-x): its right is +y, its left is -y. Walls 0.6 m to both sides.
    g = grid()
    _block(g, 2.2, 3.8, 3.55, 3.65)
    _block(g, 2.2, 3.8, 2.35, 2.45)
    plan = plan_parking(g, facing(WEST), cfg_f, APPROACH_FROM_WEST, rays=False)
    assert plan.ok, plan.failure_reason
    assert plan.selected.preference_label not in ('g1_right', 'g1_left')


def test_side_preference_orders_within_the_lateral_tier_only(cfg_f):
    for side in ('right', 'left'):
        ranking = DirectionRanking(side_preference_enabled=True, preferred_side=side)
        plan = plan_parking(grid(), facing(WEST, direction_ranking=ranking), cfg_f, APPROACH_FROM_WEST, rays=False)
        assert plan.ok and plan.selected.preference_label == f'g1_{side}'


def test_the_preferred_side_blocked_selects_the_other_lateral_side(cfg_f):
    g = grid()
    _block(g, 2.2, 3.8, 3.55, 3.65)            # G1's right (+y when facing west) blocked
    ranking = DirectionRanking(side_preference_enabled=True, preferred_side='right')
    plan = plan_parking(g, facing(WEST, direction_ranking=ranking), cfg_f, APPROACH_FROM_WEST, rays=False)
    assert plan.ok and plan.selected.preference_label == 'g1_left'


def test_parking_room_scenes_load_in_the_room_world():
    data = parking_scenarios.load(str(CONFIG_DIR / 'parking_scenarios.yaml'))
    names = [k for k in data['scenarios'] if k.startswith('room_')]
    assert sum(k.startswith('room_dev_') for k in names) == 10 and sum(k.startswith('room_final_') for k in names) == 64
    lay = parking_scenarios.world_layout(data, names[0], 'isaac', 'parking_room')
    assert abs(lay['g1']['x']) <= 1.0 and abs(lay['g1']['y']) <= 1.0
    with pytest.raises(ValueError):
        parking_scenarios.world_layout(data, names[0], 'isaac', 'parking_demo')


def test_full_width_head_rows_find_an_off_centre_head():
    """room_dev_005 a01: a side view with G1's arms forward puts the head off the box's middle 40 %."""
    import numpy as np
    from ridgeback_autonomy.mission.target_orientation import HEAD_WIDE_COLUMNS_FRACTION, head_observation
    depth = np.full((480, 640), 6.5)                  # background wall
    depth[200:480, 312:345] = 1.58                    # head and body at the box's right edge
    depth[265:285, 220:300] = 1.60                    # extended arms (below the head rows) widen the box
    box = (220, 200, 345, 480)
    optical_to_map = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])   # z forward -> map x
    camera = np.array([0.0, 0.0, 1.03])
    k = (384.0, 384.0, 320.0, 240.0)
    middle = head_observation(depth, box, k, optical_to_map, camera)
    wide = head_observation(depth, box, k, optical_to_map, camera, columns_fraction=HEAD_WIDE_COLUMNS_FRACTION)
    assert middle.range_m > 6.0                      # the default window measures the wall
    assert 1.55 < wide.range_m < 1.75                # the fallback window measures G1


def test_region_f_lateral_sector_is_the_no_rotation_span(cfg_f):
    """room_dev_005 a03: with +-45 deg sides a 50 deg pose ranked as lateral (G1 would have to turn)."""
    from ridgeback_autonomy.mission.parking_planner import preference
    doc = yaml.safe_load(REGION_F.read_text())
    half = math.radians(doc['planned']['lateral_sector_half_deg'])
    assert doc['planned']['lateral_sector_half_deg'] == 20.0
    t = facing(0.0, facing_sectors_rad=(half, math.radians(30), math.radians(30)))
    at = lambda b: (t.x + 0.52 * math.cos(math.radians(b)), t.y + 0.52 * math.sin(math.radians(b)))  # noqa: E731
    assert preference(*at(90.0), t, None)[1] == 'g1_left' and preference(*at(-90.0), t, None)[1] == 'g1_right'
    assert preference(*at(50.0), t, None)[1] == 'g1_other'
    plan = plan_parking(grid(), replace(facing(WEST), facing_sectors_rad=(half, math.radians(30), math.radians(30))),
                        cfg_f, APPROACH_FROM_WEST, rays=False)
    b = abs(relative_bearing_deg(plan.selected.task_x, plan.selected.task_y, plan.target))
    assert plan.ok and 70.0 - 1e-6 <= b <= 110.0 + 1e-6


def test_the_mission_applies_the_regions_lateral_sector(manager_factory):
    node = manager_factory(overrides=[Parameter('parking_placement_region_file', value=str(REGION_F))])
    assert math.degrees(node.facing_sectors_rad[0]) == pytest.approx(20.0)


def test_rviz_layout_hides_the_status_text_and_keeps_the_plan_markers():
    from ridgeback_autonomy.mission import parking_rviz as pr
    assert 'parking/status' in pr.PARKING_HIDDEN_NAMESPACES and 'parking/status' not in pr.PARKING_NAMESPACES
    layout = pr.with_parking_display({'Visualization Manager': {'Displays': []}}, 'parking/visualization')
    ns = next(d for d in layout['Visualization Manager']['Displays'] if d['Name'] == pr.PARKING_DISPLAY_NAME)['Namespaces']
    assert ns['parking/status'] is False and ns['parking/radial_1deg'] is True and ns['parking/selected_path'] is True


def test_parking_layout_disables_the_polar_ray_wedge_display():
    from ridgeback_autonomy.mission import parking_rviz as pr
    layout = pr.with_parking_display({'Visualization Manager': {'Displays': [
        {'Name': 'Target Polar Rays', 'Enabled': True}, {'Name': 'Target Estimates', 'Enabled': True}]}},
        'parking/visualization')
    shown = {d['Name']: d.get('Enabled') for d in layout['Visualization Manager']['Displays']}
    assert shown['Target Polar Rays'] is False and shown['Target Estimates'] is True


def test_near_edge_ranking_is_subordinate_to_direction_validity_and_route_feasibility(cfg_f):
    """Approved pre-freeze rule (2e08e28): among valid, route-feasible candidates of the best direction class,
    the band's near edge wins at 5 mm; clearance then decides among equal reach; no effect without a region."""
    from types import SimpleNamespace as NS
    from ridgeback_autonomy.mission.parking_feasibility import select_path_candidate_explained
    from ridgeback_autonomy.mission.parking_planner import ranking_key
    t = replace(facing(WEST), facing_sectors_rad=(math.radians(20), math.radians(30), math.radians(30)))
    plan = plan_parking(grid(), t, cfg_f, APPROACH_FROM_WEST, rays=False)
    lo = 0.29 + 0.4851 - 0.270
    assert plan.near_edge_m == pytest.approx(lo, abs=1e-4)
    # direction class first: the selected pose is lateral although front/rear candidates exist
    assert plan.selected.preference_label in ('g1_right', 'g1_left')
    c = lambda reach, clearance, length=1.0: NS(reach_m=reach, reach_error_m=abs(reach - lo), clearance_m=clearance,  # noqa: E731
                                              path_length_m=length, base_x=0.0, base_y=0.0)
    near_tight, far_clear = c(0.506, 0.20), c(0.533, 0.32)
    assert select_path_candidate_explained([far_clear, near_tight], 0.05, None, plan.reach_tie_m)[0] is near_tight
    a, b = c(0.506, 0.20), c(0.507, 0.32)                                 # equal reach tier -> clearance decides
    assert select_path_candidate_explained([a, b], 0.05, None, plan.reach_tie_m) == (b, 'clearance')
    # only feasible candidates are passed in: a near-edge pose that is not route-feasible is never selected
    assert select_path_candidate_explained([far_clear], 0.05, None, plan.reach_tie_m) == (far_clear, 'only_candidate')
    # without a region the one-cell reach tie is unchanged
    plain = plan_parking(grid(), t, replace(cfg_f, region=None), APPROACH_FROM_WEST, rays=False)
    assert plain.reach_tie_m == pytest.approx(plain.resolution_m) and plain.near_edge_m is None


def test_with_a_region_the_near_edge_of_the_band_is_preferred(cfg_f):
    """Pre-freeze proposal: the 0.028 m band is narrower than a map cell, so the one-cell reach tie never
    acted; with a region the band's near edge wins at the 5 mm sampling step (development overshoot data)."""
    from ridgeback_autonomy.mission.parking_feasibility import candidate_groups, select_path_candidate_explained
    t = replace(facing(WEST), facing_sectors_rad=(math.radians(20), math.radians(30), math.radians(30)))
    plan = plan_parking(grid(), t, cfg_f, APPROACH_FROM_WEST, rays=False)
    lo = 0.29 + 0.4851 - 0.270
    assert plan.ok and plan.reach_tie_m == pytest.approx(0.005)
    assert plan.selected.reach_m == pytest.approx(lo, abs=1e-3)
    first = candidate_groups(plan, APPROACH_FROM_WEST)[0]
    assert all(c.reach_m == pytest.approx(lo, abs=1e-3) for c in first[:2])
    far = [c for c in plan.candidates if c.status in ('valid', 'selected') and c.reach_m > lo + 0.01]
    near = [c for c in plan.candidates if c.status in ('valid', 'selected') and c.reach_m < lo + 0.001]
    for c in far + near:
        c.path_length_m = 1.0
    chosen, why = select_path_candidate_explained([far[0], near[0]], plan.resolution_m, None, plan.reach_tie_m)
    assert chosen is near[0] and why == 'reach'


def test_rviz_band_legend_and_rings_show_the_active_band(cfg_f):
    """The legend and donut geometry show the ACTIVE planning band (0.505-0.533 m), not the legacy 0.30 m."""
    from builtin_interfaces.msg import Time
    from ridgeback_autonomy.mission.parking_visualization import display_band, legend_sections, plan_markers
    lo, hi = display_band(cfg_f)
    assert lo == pytest.approx(0.29 + 0.4851 - 0.270, abs=1e-4) and hi == pytest.approx(0.533)
    assert '0.505-0.533 m' in legend_sections(cfg_f)[0][0] and '0.30' not in legend_sections(cfg_f)[0][0]
    plan = plan_parking(grid(), facing(WEST), cfg_f, APPROACH_FROM_WEST, rays=True)
    rings = [m for m in plan_markers(plan, cfg_f, Time()).markers if m.ns == 'parking/donut_boundaries']
    radii = sorted(round(math.hypot(m.points[0].x - plan.target.x, m.points[0].y - plan.target.y), 3) for m in rings)
    assert radii == [pytest.approx(lo, abs=2e-3), pytest.approx(hi, abs=2e-3)]
    rays = [p for m in plan_markers(plan, cfg_f, Time()).markers if m.ns == 'parking/radial_1deg' for p in m.points]
    d = [math.hypot(p.x - plan.target.x, p.y - plan.target.y) for p in rays]
    assert min(d) == pytest.approx(lo, abs=2e-3) and max(d) == pytest.approx(hi, abs=2e-3)
    plain = replace(cfg_f, region=None)
    assert display_band(plain) == (plain.reach_min_m, plain.reach_max_m)
