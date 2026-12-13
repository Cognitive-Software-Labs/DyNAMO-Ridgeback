"""Independent evaluation of the FINAL (development) method: task-level checks in true G1-relative geometry.

Separate from the historical evaluator (evaluate.py's verified_parking / verified_mission, unchanged) and from
its `parking.*` map-goal checks. Inputs: ground truth (robot base pose, G1 stage pose = pelvis projection and
heading), the generated placement region the run used (task point, physical region), the recorded mission
diagnostics, and the contact recording with its health. Verdict values: 'pass', 'fail', 'unavailable: why'
(missing evidence is never a pass), 'not_applicable: why'.

Primary checks per parked attempt (the attempt the mission waited at last):
  placement_in_physical_region  true basket-centre distance/bearing inside the kinematically supported region:
                                |bearing| in the physical span, d >= the body-contact lower edge and d <= d_max(|b|)
                                (sampled, step-wise minimum between samples)
  clearance_nonnegative         true footprint vs modelled obstacles and G1 disc, whole parking window, >= 0
  stationary_wait               the existing stationary-wait measurement (duration, translation, rotation)
  no_contact                    healthy contact recording covering the run, zero robot contacts
  route_validated               every parking-leg goal was a validated FollowPath preceded by a successful
                                re-validation (validated_leg 'sent'); no unchecked NavigateToPose leg
  departure_no_approach / departure_left_region_sustained / continued_navigation  (D1-D3; sustained = the
                                outline gap at the departure's settled end >= R)
"""
from __future__ import annotations

import math

U, NA = 'unavailable', 'not_applicable'


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def load_region_doc(path):
    import yaml
    doc = yaml.safe_load(open(path))
    if doc.get('schema') not in ('ridgeback_placement_region/1', 'ridgeback_placement_region/2'):
        raise ValueError(f'{path}: not a placement region file')
    phys = doc['physical']
    out = {'task_x': float(doc['task_point_x_base_m']), 'task_y': float(doc.get('task_point_y_base_m', 0.0)),
           'span': tuple(float(v) for v in phys['bearing_abs_deg']), 'lower': float(phys['lower_edge_m']),
           'd_max': {float(k): float(v) for k, v in phys['d_max_by_bearing_m'].items()},
           'release_height': doc.get('release_height_above_bottom_m'), 'path': str(path),
           'lower_by_bearing': None, 'rotation_d_max': None}
    # Schema 2 (all-around, post-meeting): the body-contact lower edge by |bearing| in G1's current
    # configuration, and the reach edge assumed after G1 turns to bring the basket to its side.
    if phys.get('lower_edge_by_bearing_m'):
        out['lower_by_bearing'] = {float(k): float(v) for k, v in phys['lower_edge_by_bearing_m'].items()}
    rot = doc.get('rotation_assumption') or {}
    if rot.get('d_max_m') is not None:
        out['rotation_d_max'] = float(rot['d_max_m'])
    return out


def basket_vector(robot_world, g1_world, task_x, task_y=0.0):
    """(true basket-centre distance to G1, signed bearing deg from G1's front, + to G1's left)."""
    x, y, yaw = robot_world
    bx = x + math.cos(yaw) * task_x - math.sin(yaw) * task_y
    by = y + math.sin(yaw) * task_x + math.cos(yaw) * task_y
    gx, gy, gyaw = g1_world[:3]
    return math.hypot(bx - gx, by - gy), math.degrees(wrap(math.atan2(by - gy, bx - gx) - gyaw))


def d_max_at(region, bearing_abs):
    """Sampled d_max at |bearing| (step-wise minimum of the bracketing samples), None outside the span."""
    lo, hi = region['span']
    if bearing_abs < lo - 1e-9 or bearing_abs > hi + 1e-9:
        return None
    samples = sorted(region['d_max'])
    below = max((b for b in samples if b <= bearing_abs + 1e-9), default=None)
    above = min((b for b in samples if b >= bearing_abs - 1e-9), default=None)
    if below is None or above is None:
        return None
    return min(region['d_max'][below], region['d_max'][above])


def lower_at(region, bearing_abs):
    """Body-contact lower edge at |bearing|: the larger bracketing sample (conservative), or the single
    schema-1 lower edge."""
    table = region.get('lower_by_bearing')
    if not table:
        return region['lower']
    samples = sorted(table)
    below = max((b for b in samples if b <= bearing_abs + 1e-9), default=samples[0])
    above = min((b for b in samples if b >= bearing_abs - 1e-9), default=samples[-1])
    return max(table[below], table[above])


def placement_check(distance, bearing_signed, region):
    """(verdict, details) for the physical placement region.

    'pass' with configuration 'current' when the true basket centre lies inside the region the study
    supports with G1 as it stands; with schema 2, 'pass' with configuration 'requires_g1_rotation'
    when it lies beyond that reach but inside the lateral reach edge, so G1 would have to turn (the
    thesis assumption for non-lateral parking; G1's rotation is not demonstrated)."""
    b = abs(bearing_signed)
    cap = d_max_at(region, b)
    lower = lower_at(region, b)
    details = {'distance_m': round(distance, 4), 'bearing_deg': round(bearing_signed, 2), 'd_max_m': cap,
               'lower_edge_m': lower, 'side': 'left' if bearing_signed > 0 else 'right'}
    if distance < lower:
        return 'fail', dict(details, why='closer than the body-contact lower edge')
    if cap is not None and distance <= cap + 1e-9:
        return 'pass', dict(details, configuration='current', margin_to_reach_edge_m=round(cap - distance, 4))
    rot = region.get('rotation_d_max')
    if rot is not None and distance <= rot + 1e-9:
        return 'pass', dict(details, configuration='requires_g1_rotation', rotation_d_max_m=rot,
                            margin_to_reach_edge_m=round(rot - distance, 4))
    if cap is None:
        return 'fail', dict(details, why='bearing outside the kinematically supported span')
    return 'fail', dict(details, why='beyond the sampled reach edge at this bearing')


def combine(values):
    values = list(values)
    if not values:
        return f'{U}: no checks'
    if any(v == 'fail' for v in values):
        return 'fail'
    if all(v == 'pass' for v in values):
        return 'pass'
    return next(v for v in values if v != 'pass')


def route_validated(run):
    """'pass' if every parking-leg goal was a validated FollowPath preceded by a 'sent' validated_leg record."""
    goals = [g for g in run.events('navigation_goal') if g.get('state') in
             ('NAVIGATING_TO_PREPARKING', 'NAVIGATING_TO_PARKING') and not g.get('passage_leg')]
    if not goals:
        return f'{U}: no parking-leg goal recorded'
    legs = [e for e in run.events('validated_leg')]
    for g in goals:
        if 'FollowPath' not in str(g.get('action')):
            return 'fail'
        prior = [e for e in legs if e['seq'] < g['seq'] and e.get('state') == g['state'].lower()]
        if not prior or prior[-1].get('result') != 'sent':
            return 'fail'
    return 'pass'


def evaluate_final(run, stages, parked, region, *, approx_clearance, departure_su2, outline_gap, footprint,
                   radius, resolution, wait_check):
    """(checks, verdict, metrics) for one execution."""
    if region is None:
        return {}, f'{NA}: the run did not use a placement region (historical geometry)', {}
    if not parked:
        return {}, None, {}
    checks, metrics = {}, {}
    p = parked[-1]
    ws = p['wait_start_ns']
    settled = run.truth_at(ws)
    if settled is None or not run.g1 or not getattr(run, 'g1_measured', False):
        checks['placement_in_physical_region'] = f'{U}: no true settled pose or measured G1 pose'
    else:
        d, b = basket_vector(settled, run.g1, region['task_x'], region['task_y'])
        v, det = placement_check(d, b, region)
        checks['placement_in_physical_region'] = v
        metrics['placement'] = det
    pre = next((s for s in reversed(stages) if s['purpose'] == 'preparking' and s['attempt'] == p['attempt']), None)
    t0 = pre['goal_sent_ns'] if pre else ws
    clear, pair, scope = approx_clearance(run, t0, p['wait_end_ns'] or ws)
    checks['clearance_nonnegative'] = (f'{U}: {scope}' if clear is None else 'pass' if clear >= 0.0 else 'fail')
    metrics['min_true_clearance_m'] = clear
    checks['stationary_wait'] = wait_check(p)
    contacts = getattr(run, 'contacts', None)
    checks['no_contact'] = (f"{U}: {getattr(run, 'contacts_reason', None) or 'no contact recording'}"
                            if contacts is None else 'pass' if len(contacts) == 0 else 'fail')
    if contacts is not None and getattr(run, 'contacts_reason', None):
        metrics['contact_recording_note'] = run.contacts_reason
    if contacts:
        metrics['contacts'] = [(r.get('sim_time_s'), r.get('category'), r.get('other_path')) for r in contacts[:20]]
    checks['route_validated'] = route_validated(run)
    dep = [s for s in stages if s['purpose'] == 'departure_after_parking']
    if dep and run.g1 and run.truth_timebase == 'sim' and len(run.truth):
        d0 = dep[-1]
        end = d0['terminal_ns'] or run.truth.t[-1]
        g1 = run.g1[:2]
        leg = [outline_gap(q, g1, footprint) for _, q in run.truth.window(d0['goal_sent_ns'], end)]
        after = [outline_gap(q, g1, footprint) for _, q in run.truth.window(d0['goal_sent_ns'], run.truth.t[-1])]
        later = [s for s in stages if s['goal_sent_ns'] > d0['goal_sent_ns']]
        c, m = departure_su2(leg, after, later[0]['terminal_ok'] if later else None, radius, resolution)
        settled_end = [e for e in run.events('departure_clearance')]
        end_gap = outline_gap(run.truth_at(settled_end[-1]['stamp_ns']), g1, footprint) \
            if settled_end and run.truth_at(settled_end[-1]['stamp_ns']) is not None else None
        checks['departure_no_approach'] = c['D1_no_approach']
        checks['departure_left_region_sustained'] = (
            f'{U}: no settled departure record' if end_gap is None else 'pass' if end_gap >= radius else 'fail')
        checks['continued_navigation'] = c['D3_continued_navigation']
        metrics['departure'] = dict(m, settled_end_gap_m=end_gap)
    else:
        for k in ('departure_no_approach', 'departure_left_region_sustained', 'continued_navigation'):
            checks[k] = f'{U}: no departure after parking or no truth'
    return checks, combine(checks.values()), metrics
