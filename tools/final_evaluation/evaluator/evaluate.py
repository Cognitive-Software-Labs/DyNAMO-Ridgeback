#!/usr/bin/env python3
"""Stage 2 of the evaluator: per-execution, per-stage and per-trial results (pure Python, read only).

    evaluate.py OUT_DIR EXEC_DIR[=EXTRACTED_DIR] ... [--protocol PROTOCOL.yaml] [--scenarios FILE]

EXEC_DIR is an execution folder (run_eval_mission.sh layout; EXTRACTED_DIR defaults to
EXEC_DIR/extracted). Older run_scenario.sh folders are read as LEGACY recordings and never enter
benchmark rates. OUT_DIR is created and never overwritten. Outputs:

  runs.csv (one row per execution)        stages.csv (one row per navigation goal)
  parking_attempts.csv                    localization.csv      planning.csv (FR-04..06)
  stops.csv                               fr_assessment.csv     trials.csv
  trajectories/<execution>.csv            availability.json/.md summary.md

Verdicts are three-valued: pass | fail | unavailable (with a reason). Missing or insufficient
independent evidence is 'unavailable', never 'pass'. Executions with an infrastructure failure,
an interruption or an unresolved review are 'excluded' from verification and from rates, but
documented. Logged (mission) and independent (ground-truth) values are separate columns. The
map->world transform is fixed before mission motion (frames.initial_alignment). Clearance is an
APPROXIMATE planar check; its non-negative value is never treated as proof that no contact occurred.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import common  # noqa: E402,F401
from common import FR, SU2, DEFAULT_SCENARIOS, TASK_POINT_BASE  # noqa: E402
import frames as fr  # noqa: E402
from frames import Series, wrap  # noqa: E402
import loaders as ld  # noqa: E402
import final_method as fm  # noqa: E402

REGION_OVERRIDE = None   # --region: placement region file for runs whose parameter dump names none

U, X = 'unavailable', 'excluded'
TERMINAL = ('MISSION_COMPLETE', 'MISSION_FAILED', 'PARKING_PLANNING_FAILED', 'PARKING_EXECUTION_FAILED',
            'MOTION_SETTLEMENT_FAILED')
REFUSAL_CONSERVATIVE = ('no_valid_candidate', 'no_free_donut_cells')
REFUSAL_BOUNDED = ('route_budget_exhausted', 'bounded_search_exhausted', 'planner_timeout')
CONSOLE_TS = re.compile(r'\[(?:INFO|WARN|ERROR)\] \[(\d+\.\d+)\] \[[^\]]*mission_manager_node\]: (.*)')
# Evaluation definitions (not robot thresholds): sample gaps, stationarity and standstill.
MAX_TRUTH_GAP_S = 0.2
WAIT_STATIONARY_XY_M, WAIT_STATIONARY_YAW_RAD = 0.01, 0.01
STANDSTILL_V_MPS, STANDSTILL_W_RADPS, STANDSTILL_HOLD_S, ODOM_FRESH_S = 0.005, 0.005, 1.0, 0.1
TOLERANCE = {'preparking': (FR['preparking_xy_m'], FR['yaw_rad']), 'final': (FR['final_xy_m'], FR['yaw_rad']),
             'departure_after_parking': (FR['departure_xy_m'], FR['departure_yaw_rad']),
             'departure_recovery': (FR['departure_xy_m'], FR['departure_yaw_rad']),
             'return_after_interaction': (FR['return_xy_m'], None), 'guarded_return': (FR['return_xy_m'], None)}


def verdict(value, ok, reason=None):
    return (U if reason is None else f'{U}: {reason}') if value is None else ('pass' if ok else 'fail')


def combine(values):
    """fail if any fail; else unavailable if any unavailable; else pass (empty -> unavailable)."""
    vals = [str(v) for v in values]
    if any(v == 'fail' for v in vals):
        return 'fail'
    if not vals or any(v.startswith(U) for v in vals):
        return U
    return 'pass'


META_FIELDS = ('execution_id', 'trial_id', 'scenario', 'simulator', 'block', 'start_index', 'execution_index', 'pilot')


def _norm(key, v):
    if v is None or v == '':
        return None
    if key in ('start_index', 'execution_index'):
        try:
            return int(v)
        except (TypeError, ValueError):
            return str(v)
    if key == 'pilot':
        return v if isinstance(v, bool) else str(v).strip().lower() in ('true', '1', 'yes')
    return str(v)


def metadata_sources(run_dir, result, manifest, started):
    """Every independent record of an execution's identity -> {source: {field: value}}: the directory
    name, result.json, execution.json, the manifest and its protocol entry, and the batch ledger."""
    entry = (manifest or {}).get('protocol_entry') or {}
    basic = ('execution_id', 'trial_id', 'scenario', 'simulator')
    src = {'directory': {'execution_id': run_dir.name},
           'result.json': {k: (result or {}).get(k) for k in basic},
           'execution.json': {k: (started or {}).get(k) for k in basic},
           'manifest': {k: (manifest or {}).get(k) for k in basic + ('pilot',)},
           'manifest.protocol_entry': {k: entry.get(k) for k in META_FIELDS}}
    ledger = run_dir.parent / 'ledger.csv'
    if ledger.exists():
        rows = [r for r in csv.DictReader(open(ledger)) if r.get('execution_id') == run_dir.name]
        if rows:
            src['ledger'] = {k: rows[-1].get(k) for k in META_FIELDS}
    return {s: {k: _norm(k, v) for k, v in f.items() if _norm(k, v) is not None} for s, f in src.items()}


def metadata_disagreements(sources):
    """Fields on which two sources hold different values (pure; unit-tested)."""
    out = []
    for k in META_FIELDS:
        vals = {s: f[k] for s, f in sources.items() if k in f}
        if len({repr(v) for v in vals.values()}) > 1:
            out.append(f'{k}: ' + ', '.join(f'{s}={v!r}' for s, v in vals.items()))
    return out


class Run:
    def __init__(self, run_dir, extracted=None, scenarios=None):
        self.dir = Path(run_dir)
        x = Path(extracted) if extracted else self.dir / 'extracted'
        self.x = x if x.exists() else None
        self.notes = []
        # D4: robot contacts recorded by the Isaac runner (--contacts-csv, contact_recorder.py) as
        # <exec_dir>/isaac_contacts.csv; None (= unavailable) when the run did not record contacts.
        self.contacts, self.contacts_reason = ld.load_contacts(self.dir)
        self.region = None
        try:
            region_file = REGION_OVERRIDE
            pdump = self.dir / 'params' / 'mission_manager_node.yaml'
            if region_file is None and pdump.exists():
                # The dump may start with ROS log lines: read the one parameter line.
                m = re.search(r'^\s*parking_placement_region_file:\s*(\S+)\s*$', pdump.read_text(), re.M)
                if m and m.group(1) not in ("''", '""'):
                    region_file = m.group(1).strip('\'"')
            self.region = fm.load_region_doc(region_file) if region_file else None
        except Exception as exc:   # an unreadable region file is a note, never a crash or a pass
            self.notes.append(f'placement region unreadable: {exc}')
        self.result, self.manifest = ld.load_json(self.dir / 'result.json'), ld.load_json(self.dir / 'manifest.json')
        self.review, self.integrity = ld.load_json(self.dir / 'review.json'), ld.load_json(self.dir / 'integrity.json')
        legacy_txt = (self.dir / 'result.txt').read_text().split() if (self.dir / 'result.txt').exists() else []
        self.legacy = self.manifest is None and not (self.dir / 'execution.json').exists()
        entry = (self.manifest or {}).get('protocol_entry') or {}
        r = self.result or {}
        started = ld.load_json(self.dir / 'execution.json') or {}
        self.execution_id = r.get('execution_id') or entry.get('execution_id') or started.get('execution_id') or self.dir.name
        self.trial_id = r.get('trial_id') or entry.get('trial_id') or started.get('trial_id')
        self.execution_index = entry.get('execution_index')
        self.block, self.scenario_key = entry.get('block'), entry.get('scenario_key')
        self.start_index, self.noise_seed, self.pilot = entry.get('start_index'), entry.get('noise_seed'), bool(entry.get('pilot'))
        self.simulator = r.get('simulator') or started.get('simulator') or (legacy_txt[1] if len(legacy_txt) > 1 else None)
        self.scenario = r.get('scenario') or started.get('scenario') or (legacy_txt[0] if legacy_txt else None)
        self.world = (self.dir / 'world.txt').read_text().strip() if (self.dir / 'world.txt').exists() else 'parking_demo'
        reviewed = (self.review or {}).get('classification')
        self.interrupted = bool(r.get('interrupted')) or (self.result is None and (self.dir / 'execution.json').exists())
        infra = r.get('infrastructure_failure')
        if r.get('needs_review') and reviewed:
            infra = reviewed == 'infrastructure'
        self.infrastructure_failure = infra
        self.needs_review = bool(r.get('needs_review')) and not reviewed
        self.excluded_reason = ('interrupted' if self.interrupted else 'infrastructure_failure' if infra
                                else 'needs_review' if self.needs_review else None)
        # Independent pilot safeguards and metadata consistency: any pilot indication from any source
        # keeps the execution out of every benchmark statistic; disagreeing or incomplete metadata
        # excludes it (reported, never silently accepted).
        self.metadata = metadata_sources(self.dir, self.result, self.manifest, started)
        self.metadata_disagreements = [] if self.legacy else metadata_disagreements(self.metadata)
        self.pilot_indicators = ([f'{s}.pilot' for s, f in self.metadata.items() if f.get('pilot') is True]
                                 + [f'identifier {i}' for i in dict.fromkeys((self.trial_id, self.execution_id, self.dir.name))
                                    if i and str(i).startswith('pilot_')])
        self.pilot = bool(self.pilot_indicators)
        if r.get('termination') == 'smoke_test':
            self.excluded_reason = self.excluded_reason or 'smoke_test'
        if self.excluded_reason is None and not self.legacy:
            if self.metadata_disagreements:
                self.excluded_reason = 'metadata_inconsistent'
            elif self.manifest is not None and not (self.manifest.get('protocol_entry') or {}):
                self.excluded_reason = 'metadata_incomplete'
        if self.metadata_disagreements:
            self.notes.append('metadata disagree: ' + '; '.join(self.metadata_disagreements))
        self.diag = sorted(ld.diagnostics(self.x), key=lambda d: d.get('seq', 0))
        # Contact evidence must cover the whole evaluated mission interval: from the mission's first
        # diagnostic to its terminal state transition (or its last diagnostic if it never ended).
        stamps = [d['stamp_ns'] for d in self.diag if isinstance(d.get('stamp_ns'), int) and d['stamp_ns'] > 0]
        ends = [d['stamp_ns'] for d in self.diag if d.get('event') == 'transition'
                and d.get('current') in ('MISSION_COMPLETE', 'MISSION_FAILED', 'MISSION_CANCELED')]
        self.contact_window_s = ((min(stamps) / 1e9, (ends[0] if ends else max(stamps)) / 1e9) if stamps else None)
        self.contacts, self.contacts_reason = ld.load_contacts(self.dir, self.contact_window_s)
        if self.contact_window_s is None:
            self.contacts, self.contacts_reason = None, 'no evaluated mission interval (no diagnostics): contact coverage not established'
        self.console = []
        if (self.dir / 'console.log').exists():
            for line in open(self.dir / 'console.log', errors='replace'):
                m = CONSOLE_TS.search(line)
                if m:
                    self.console.append((int(float(m.group(1)) * 1e9), m.group(2)))
        self.truth, self.g1, self.truth_source, self.truth_timebase, notes, self.model_origin = \
            ld.truth(self.dir, self.x, self.simulator)
        self.notes += notes
        self.map_pose = fr.map_pose_series(ld.tf_rows(self.x)) if self.x else Series([])
        self.odom = ld.odom(self.x)
        self.cmds = ld.commands(self.x)
        if self.truth_timebase == 'sim':
            spawn = ld.commanded_spawn(self.manifest)
            self.alignment = fr.initial_alignment(self.truth, self.map_pose, model_origin=self.model_origin,
                                                  expected_spawn=spawn,
                                                  expected_T=fr.expected_T_world_map(self.simulator, spawn))
        else:
            self.alignment = fr.Alignment('unavailable: ground truth not in simulation time' if len(self.truth)
                                          else 'unavailable: no ground truth', model_origin=self.model_origin)
        if self.alignment.T_world_map is not None:
            self.alignment.drift = fr.drift_diagnostics(self.alignment, self.truth, self.map_pose)
        self.layout = self._layout(scenarios)

    def _layout(self, scenarios):
        try:
            from ridgeback_autonomy.mission import parking_scenarios as ps
            path = self.dir / 'scenarios.yaml' if (self.dir / 'scenarios.yaml').exists() else Path(scenarios or DEFAULT_SCENARIOS)
            layout = ps.world_layout(ps.load(str(path)), self.scenario, self.simulator or 'gz', self.world)
            if self.g1 is None:
                g = layout['g1']
                self.g1 = (g['x'], g['y'], math.radians(g['yaw_deg']), 'configured scenario pose (not measured)')
            return layout
        except Exception as exc:
            self.notes.append(f'scenario layout unavailable: {exc}')
            return None

    @property
    def g1_measured(self):
        return self.g1 is not None and self.g1[3].startswith('measured')

    def events(self, name):
        return [d for d in self.diag if d.get('event') == name]

    def transitions(self):
        t = [(d['stamp_ns'], d['previous'], d['current'], d['reason'], 'sim') for d in self.events('transition')]
        if t:
            return t
        out = []
        for ns, text in self.console:
            m = re.match(r'Mission state transition: (\w+) -> (\w+); reason=(.*)', text)
            if m:
                out.append((ns, m.group(1), m.group(2), m.group(3), 'wall'))
        return out

    def truth_at(self, t):
        if t is None or self.truth_timebase != 'sim':
            return None
        return self.truth.at(t, max_gap_ns=int(MAX_TRUTH_GAP_S * 1e9))

    def truth_covered(self, t0, t1):
        return bool(self.truth_timebase == 'sim' and len(self.truth) and self.truth.coverage(t0, t1) <= MAX_TRUTH_GAP_S)

    def truth_start(self):
        """The true initial pose (first sample, before the alignment's first motion)."""
        if not len(self.truth) or self.truth_timebase != 'sim':
            return None
        return self.truth.p[0]


# ---- geometry ------------------------------------------------------------------------------

def basket_distance(robot_world, g1):
    if robot_world is None or g1 is None:
        return None
    x, y, yaw = robot_world
    bx = x + math.cos(yaw) * TASK_POINT_BASE[0] - math.sin(yaw) * TASK_POINT_BASE[1]
    by = y + math.sin(yaw) * TASK_POINT_BASE[0] + math.cos(yaw) * TASK_POINT_BASE[1]
    return math.hypot(bx - g1[0], by - g1[1])


def approx_clearance(run, t0=None, t1=None):
    """(signed distance, pair, scope) of the true footprint over [t0, t1]; the distance is None when
    the window cannot be assessed COMPLETELY (missing world geometry, truth gaps): partial evidence
    is never returned as a value."""
    if run.truth_timebase != 'sim' or not len(run.truth) or run.layout is None:
        return None, None, 'no simulation-time ground truth or layout'
    t0 = run.truth.t[0] if t0 is None else t0
    t1 = run.truth.t[-1] if t1 is None else t1
    if not run.truth_covered(t0, t1):
        return None, None, f'ground-truth gap > {MAX_TRUTH_GAP_S} s in the window'
    import scene_geometry as sg
    try:
        world = sg.world_boxes(run.world)
    except (FileNotFoundError, OSError):
        return None, None, 'world collision geometry unavailable (e.g. depot Fuel meshes): partial scope not used'
    boxes = world + sg.object_boxes(run.layout, float(run.layout['workstation']['floor_z']))
    fp = sg.parking_footprint()
    best = (math.inf, None)
    g1 = run.g1[:2] if run.g1 else None
    for t, p in run.truth.window(t0, t1):
        d = sg.robot_clearance(p, boxes, g1_xy=g1, footprint=fp)
        if d[0] < best[0]:
            best = d
    scope = 'world boxes + scenario objects + G1 disc' + ('' if run.g1_measured else ' (G1 at its configured pose)')
    if run.simulator == 'isaac':
        scope += '; Isaac assumed to share the Gazebo hospital geometry'
    return (None, None, 'no samples') if best[1] is None else (best[0], best[1], scope)


def mission_window(run):
    """(t0, t1, reason): the whole mission, from its first state transition to its terminal state,
    so every attempt, departure and return is inside it. Without a recorded terminal state the end of
    the robot's motion is not established, and the window is unavailable (never the truth's span)."""
    tr = [t for t in run.transitions() if t[4] == 'sim']
    if not tr:
        return None, None, 'no simulation-time state transitions'
    end = next((t for t, _, c, _, _ in reversed(tr) if c in TERMINAL), None)
    if end is None:
        return None, None, 'no terminal state: the end of the mission motion is not recorded'
    return tr[0][0], end, None


def whole_mission_clearance(run):
    t0, t1, why = mission_window(run)
    if why:
        return None, None, why, (None, None)
    clear, pair, scope = approx_clearance(run, t0, t1)
    return clear, pair, scope, (t0, t1)


def penetration_text(clear, pair, scope):
    if clear is None:
        return f'{U}: {scope}'
    if clear < 0:
        return f'modelled geometric penetration {-clear:.3f} m ({pair}); approximate, not a contact measurement'
    return 'no modelled penetration (approximate planar model; not proof that no contact occurred)'


# The final mission-success indicator (verified_mission) is 'pass' only if EVERY one of these is
# 'pass' for the execution; any 'fail' makes it 'fail', otherwise any 'unavailable' makes it
# 'unavailable'. Parking verification (verified_parking) stays a separate indicator.
MISSION_SUCCESS_CONDITIONS = (
    'parking.* (every check of the best parked attempt: pre-parking and final pose at arrival, final '
    'pose after settlement, actual basket distance, stationary wait, approximate clearance in that attempt)',
    'departure_xy, departure_yaw (departure after parking, ground truth)',
    'return_to_true_start (return after the interaction, against the true initial pose)',
    'attempts_le_3', 'no_unchecked_continuation (FR-09 sequencing after vetoes)',
    'no_modelled_penetration_whole_mission (approximate signed clearance >= 0 over the whole mission '
    'window, including unsuccessful attempts, departure and return)',
    'software_reported_complete (terminal state MISSION_COMPLETE)')


# ---- stages ------------------------------------------------------------------------------------

def legacy_purpose(goal):
    s = goal.get('state')
    if s == 'NAVIGATING_TO_PREPARKING':
        return 'preparking'
    if s == 'NAVIGATING_TO_PARKING':
        return 'final'
    if goal.get('departure_route_map'):
        return 'departure_after_parking' if s == 'RETURNING_TO_START' else 'departure_recovery'
    if s == 'RETURNING_TO_START':
        return 'return_after_interaction'
    if s == 'RETURNING_TO_OBSERVATION':
        return 'reobservation'
    return (s or 'unknown').lower()


def stage_rows(run):
    A, rows = run.alignment, []
    goals = run.events('navigation_goal')
    terms = {t.get('generation'): t for t in run.events('navigation_terminal')}
    arrivals = {a.get('generation'): a for a in run.events('arrival') if a.get('generation') is not None}
    stops = run.events('stop_confirmed')
    selected = run.events('candidate_selected')
    start = run.truth_start()
    for i, g in enumerate(goals):
        gen, purpose = g.get('generation'), g.get('purpose') or legacy_purpose(g)
        nxt = goals[i + 1]['stamp_ns'] if i + 1 < len(goals) else math.inf
        term, arr = terms.get(gen), arrivals.get(gen)
        goal_map = tuple(g['goal_map']) if g.get('goal_map') else None
        goal_w = A.to_world(goal_map)
        tol_xy, tol_yaw = TOLERANCE.get(purpose, (None, None))
        row = {'execution_id': run.execution_id, 'attempt': g.get('attempt'), 'generation': gen, 'purpose': purpose,
               'candidate_id': g.get('candidate_id'), 'goal_map': goal_map, 'goal_world': goal_w,
               'goal_sent_ns': g['stamp_ns'], 'terminal_ns': (term or {}).get('stamp_ns'),
               'terminal_ok': (term or {}).get('ok'), 'cancelled': (term or {}).get('cancelled'),
               'terminal_detail': (term or {}).get('detail'), 'arrived': arr is not None,
               'logged_error_xy_m': None if arr is None else arr.get('reported_error_xy_m'),
               'logged_error_yaw_rad': None if arr is None else arr.get('reported_error_yaw_rad'),
               'tolerance_xy_m': tol_xy, 'tolerance_yaw_rad': tol_yaw}
        actual = run.truth_at(arr['stamp_ns']) if arr else None
        # The mission records `arrival` only for pre-parking, final, departure and return legs; a leg
        # that Nav2 completed without such a record (reobservation turns) is not an incomplete leg.
        no_arrival = ('no arrival record (the mission records arrivals only for pre-parking, final, departure '
                      'and return legs)' if (term or {}).get('ok') and not (term or {}).get('cancelled')
                      else 'no arrival (leg not completed)')
        why = (no_arrival if arr is None else A.status if goal_w is None
               else 'no ground truth at arrival' if actual is None else None)
        exy = None if why else math.hypot(actual[0] - goal_w[0], actual[1] - goal_w[1])
        eyaw = None if why else abs(wrap(actual[2] - goal_w[2]))
        row.update(independent_error_xy_m=exy, independent_error_yaw_rad=eyaw, independent_reason=why)
        if purpose in ('return_after_interaction', 'guarded_return'):
            # the return is judged against the TRUE initial pose, not the map-frame goal
            ret = None if (arr is None or actual is None or start is None) else math.hypot(actual[0] - start[0], actual[1] - start[1])
            row['return_error_to_true_start_m'] = ret
            row['xy_verdict'] = verdict(ret, ret is not None and ret <= tol_xy,
                                        'no arrival' if arr is None else 'no ground truth')
            row['yaw_verdict'] = 'not required'
        elif tol_xy is not None:
            row['xy_verdict'] = verdict(exy, exy is not None and exy <= tol_xy, why)
            row['yaw_verdict'] = verdict(eyaw, eyaw is not None and eyaw <= tol_yaw, why)
        else:
            row['xy_verdict'] = row['yaw_verdict'] = 'not required'
        if purpose == 'final' and arr is not None:
            settle = next((s for s in stops if s.get('context') == 'parked' and arr['stamp_ns'] <= s['stamp_ns'] < nxt), None)
            settled = run.truth_at(settle['stamp_ns']) if settle else None
            swhy = ('no confirmed stop record' if settle is None else A.status if goal_w is None
                    else 'no ground truth at the confirmed stop' if settled is None else None)
            sxy = None if swhy else math.hypot(settled[0] - goal_w[0], settled[1] - goal_w[1])
            syaw = None if swhy else abs(wrap(settled[2] - goal_w[2]))
            row.update(settled_ns=None if settle is None else settle['stamp_ns'], settled_error_xy_m=sxy,
                       settled_error_yaw_rad=syaw, settled_xy_verdict=verdict(sxy, sxy is not None and sxy <= tol_xy, swhy),
                       settled_yaw_verdict=verdict(syaw, syaw is not None and syaw <= tol_yaw, swhy))
        # at-rest accuracy (secondary; the arrival event is primary): first rest onset after arrival,
        # before the next goal, 1 mm for >= 1 s (frames.rest_onset)
        rest_t = fr.rest_onset(run.truth, arr['stamp_ns'], nxt if nxt is not math.inf else run.truth.t[-1]) \
            if (arr and run.truth_timebase == 'sim' and len(run.truth)) else None
        rest = run.truth_at(rest_t) if rest_t is not None else None
        row['rest_ns'] = rest_t
        row['rest_delay_s'] = None if rest_t is None else (rest_t - arr['stamp_ns']) * 1e-9
        if purpose in ('return_after_interaction', 'guarded_return'):
            row['rest_error_to_true_start_m'] = (None if rest is None or start is None
                                                 else math.hypot(rest[0] - start[0], rest[1] - start[1]))
            row['rest_reason'] = ('no arrival' if arr is None else 'no rest onset before the next goal or the end'
                                  if rest is None else None)
        else:
            rwhy = ('no arrival' if arr is None else A.status if goal_w is None
                    else 'no rest onset before the next goal or the end' if rest is None else None)
            row['rest_error_xy_m'] = None if rwhy else math.hypot(rest[0] - goal_w[0], rest[1] - goal_w[1])
            row['rest_error_yaw_rad'] = None if rwhy else abs(wrap(rest[2] - goal_w[2]))
            row['rest_reason'] = rwhy
        # deviation from the reference segment of THIS leg only
        ref, ref_kind = None, None
        sel = next((s for s in reversed(selected) if s['stamp_ns'] <= g['stamp_ns']), None)
        route = [tuple(p) for p in sel.get('validated_route_map') or []] if sel else []
        if purpose == 'preparking' and len(route) >= 2:
            ref, ref_kind = route[:-1], 'validated route to the pre-parking pose'
        elif purpose == 'final' and len(route) >= 2:
            ref, ref_kind = route[-2:], 'validated straight connector pre-parking -> final'
        elif purpose.startswith('departure') and g.get('departure_route_map'):
            ref, ref_kind = [tuple(p) for p in g['departure_route_map']], 'checked departure step'
        row['reference_segment'] = ref_kind
        end = row['terminal_ns'] or nxt
        if ref and A.T_world_map is not None and end is not math.inf and run.truth_covered(g['stamp_ns'], end):
            ref_w = [A.to_world(p if len(p) == 3 else (p[0], p[1], 0.0)) for p in ref]
            pts = [p for _, p in run.truth.window(g['stamp_ns'], end)]
            row['max_cross_track_m'] = max(fr.cross_track(ref_w, p) for p in pts) if pts else None
            row['max_heading_deviation_rad'] = (max(abs(wrap(p[2] - goal_w[2])) for p in pts)
                                                if pts and purpose != 'preparking' and goal_w else None)
            row['deviation_reason'] = None
        else:
            row['max_cross_track_m'] = row['max_heading_deviation_rad'] = None
            row['deviation_reason'] = ('no reference segment for this purpose' if not ref else A.status
                                       if A.T_world_map is None else 'leg not finished or ground-truth gaps')
        row['vetoes'] = sum(v.get('generation') == gen for v in run.events('motion_veto'))
        rows.append(row)
    return rows


def parking_rows(run, stages):
    """One row per parked attempt (wait_start), with every parking check."""
    out = []
    ends = run.events('wait_end')
    for ws in run.events('wait_start'):
        key = ws.get('parked_settled_ns')
        we = next((e for e in ends if key is not None and e.get('parked_settled_ns') == key), None)
        if we is None and key is None:
            we = next((e for e in ends if e.get('attempt') == ws.get('attempt') and e['stamp_ns'] >= ws['stamp_ns']), None)
        att = ws.get('attempt')
        final = next((s for s in reversed(stages) if s['purpose'] == 'final' and s['attempt'] == att
                      and s['goal_sent_ns'] <= ws['stamp_ns']), None)
        pre = next((s for s in reversed(stages) if s['purpose'] == 'preparking' and s['attempt'] == att
                    and s['goal_sent_ns'] <= ws['stamp_ns']), None)
        settled = run.truth_at(ws['stamp_ns'])
        dist = basket_distance(settled, run.g1) if run.g1 else None
        if dist is None:
            dist_v = verdict(None, False, 'no ground truth at the parked pose' if run.g1 else 'no G1 pose')
        elif not run.g1_measured:
            dist_v = f'{U}: G1 pose configured, not measured'
        else:
            dist_v = verdict(dist, FR['actual_reach_m'][0] <= dist <= FR['actual_reach_m'][1])
        # stationary wait: same attempt, duration, continuous coverage, no translation or rotation
        if we is None:
            wait_v, waited, disp, rot = f'{U}: no wait_end for this attempt', None, None, None
        else:
            waited = (we['stamp_ns'] - ws['stamp_ns']) * 1e-9
            if not run.truth_covered(ws['stamp_ns'], we['stamp_ns']):
                wait_v, disp, rot = f'{U}: ground-truth coverage gap > {MAX_TRUTH_GAP_S} s during the wait', None, None
            else:
                pts = [p for _, p in run.truth.window(ws['stamp_ns'], we['stamp_ns'])]
                disp = max(math.hypot(p[0] - pts[0][0], p[1] - pts[0][1]) for p in pts)
                rot = max(abs(wrap(p[2] - pts[0][2])) for p in pts)
                wait_v = verdict(waited, waited >= FR['wait_s'] and disp <= WAIT_STATIONARY_XY_M and rot <= WAIT_STATIONARY_YAW_RAD)
        t0 = pre['goal_sent_ns'] if pre else ws['stamp_ns']
        clear, pair, scope = approx_clearance(run, t0, we['stamp_ns'] if we else ws['stamp_ns'])
        checks = {
            'preparking_xy': pre['xy_verdict'] if pre else f'{U}: no pre-parking stage',
            'preparking_yaw': pre['yaw_verdict'] if pre else f'{U}: no pre-parking stage',
            'final_at_arrival_xy': final['xy_verdict'] if final else f'{U}: no final stage',
            'final_at_arrival_yaw': final['yaw_verdict'] if final else f'{U}: no final stage',
            'final_settled_xy': (final or {}).get('settled_xy_verdict', f'{U}: no settled measurement'),
            'final_settled_yaw': (final or {}).get('settled_yaw_verdict', f'{U}: no settled measurement'),
            'actual_basket_distance': dist_v, 'stationary_wait': wait_v,
            'approx_clearance_nonnegative': verdict(clear, clear is not None and clear >= 0.0, scope if clear is None else None)}
        out.append({'execution_id': run.execution_id, 'attempt': att, 'wait_start_ns': ws['stamp_ns'],
                    'wait_end_ns': None if we is None else we['stamp_ns'], 'waited_s': waited,
                    'wait_max_translation_m': disp, 'wait_max_rotation_rad': rot,
                    'actual_basket_distance_m': dist, 'g1_reference': None if run.g1 is None else run.g1[3],
                    'approx_min_clearance_m': clear, 'approx_clearance_pair': pair, 'approx_clearance_scope': scope,
                    'checks': checks, 'verdict': combine(checks.values())})
    return out


# ---- run-level outcome --------------------------------------------------------------------------

def ideal_model_check(run):
    if run.layout is None:
        return 'unavailable: no scenario layout'
    try:
        import scene_geometry as sg
        import validate_scenarios as vs
        boxes = sg.world_boxes(run.world) + sg.object_boxes(run.layout, float(run.layout['workstation']['floor_z']))
        g1 = dict(run.layout['g1'])
        if run.g1_measured:
            g1.update(x=run.g1[0], y=run.g1[1], yaw_deg=math.degrees(run.g1[2]))
        return int(vs.predict(boxes, g1)['valid_total'])
    except (FileNotFoundError, OSError) as exc:
        return f'unavailable: {exc}'


def unchecked_continuations(run):
    """Goals sent after a veto without the vetoed goal's terminal result and a confirmed stop."""
    if not run.diag:
        return None
    bad = 0
    for v in run.events('motion_veto'):
        nxt = next((g for g in run.events('navigation_goal') if g['stamp_ns'] > v['stamp_ns']), None)
        if nxt is None:
            continue
        stop = any(v['stamp_ns'] < s['stamp_ns'] <= nxt['stamp_ns'] for s in run.events('stop_confirmed'))
        term = any(t.get('generation') == v.get('generation') and v['stamp_ns'] <= t['stamp_ns'] <= nxt['stamp_ns']
                   for t in run.events('navigation_terminal'))
        bad += not (stop and term)
    return bad


def outline_gap(pose, g1_xy, footprint):
    """Distance from G1's axis to the robot outline at ``pose`` (0 when inside)."""
    x, y, yaw = pose[:3]
    c, sn = math.cos(yaw), math.sin(yaw)
    poly = [(x + c * a - sn * b, y + sn * a + c * b) for a, b in footprint]
    px, py = g1_xy
    inside, best = False, math.inf
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > py) != (y2 > py) and px < x1 + (py - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
        dx, dy = x2 - x1, y2 - y1
        n = dx * dx + dy * dy
        t = 0.0 if n == 0 else max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / n))
        best = min(best, math.hypot(px - x1 - t * dx, py - y1 - t * dy))
    return 0.0 if inside else best


def departure_su2(gaps_leg, gaps_after, next_goal_ok, radius, resolution):
    """D1-D3 from gap series (G1 axis to true outline): ``gaps_leg`` over the departure leg (first =
    parked), ``gaps_after`` from the departure start to the end of the record. Pure, for tests."""
    if not gaps_leg:
        return {'D1_no_approach': f'{U}: no truth during the departure',
                'D2_left_interaction_region': f'{U}: no truth during the departure',
                'D3_continued_navigation': verdict(next_goal_ok, bool(next_goal_ok), 'no next navigation goal')}, {}
    parked, low = gaps_leg[0], min(gaps_leg)
    reach_leg, reach_any = max(gaps_leg), max(gaps_after or gaps_leg)
    metrics = {'parked_gap_m': parked, 'min_gap_departure_m': low, 'max_gap_departure_leg_m': reach_leg,
               'max_gap_after_departure_m': reach_any, 'interaction_radius_m': radius,
               'left_region_within_departure_leg': reach_leg >= radius}
    checks = {'D1_no_approach': verdict(low - parked, low >= parked - resolution),
              'D2_left_interaction_region': verdict(reach_any, reach_any >= radius),
              'D3_continued_navigation': verdict(next_goal_ok, bool(next_goal_ok), 'no next navigation goal')}
    return checks, metrics


def task_scope_su2(run, stages, parked, mission_checks):
    """SU-2 verdict: parking checks, D1-D4, attempts, unchecked continuation, modelled penetration;
    no departure-waypoint or return-pose accuracy. Contact (D4) is unavailable without contact logs."""
    if not parked:
        return {}, None, {}
    import scene_geometry as sg
    checks = {k: v for k, v in mission_checks.items() if k.startswith('parking.')}
    dep = [s for s in stages if s['purpose'] == 'departure_after_parking']
    metrics = {}
    if dep and run.g1 and run.truth_timebase == 'sim' and len(run.truth):
        d = dep[-1]
        end = d['terminal_ns'] or run.truth.t[-1]
        fp = [tuple(v) for v in sg.parking_footprint()]
        g1 = run.g1[:2]
        leg = [outline_gap(p, g1, fp) for _, p in run.truth.window(d['goal_sent_ns'], end)]
        after = [outline_gap(p, g1, fp) for _, p in run.truth.window(d['goal_sent_ns'], run.truth.t[-1])]
        later = [s for s in stages if s['goal_sent_ns'] > d['goal_sent_ns']]
        nxt = later[0]['terminal_ok'] if later else None
        c, metrics = departure_su2(leg, after, nxt, SU2['interaction_radius_m'], SU2['no_approach_resolution_m'])
        checks.update(c)
    else:
        why = 'no departure after parking' if not dep else 'no G1 pose or simulation-time truth'
        checks.update({k: f'{U}: {why}' for k in ('D1_no_approach', 'D2_left_interaction_region',
                                                  'D3_continued_navigation')})
    contacts = getattr(run, 'contacts', None)
    checks['D4_no_contact'] = (f"{U}: {getattr(run, 'contacts_reason', None) or 'no contact recording'}"
                               if contacts is None else verdict(len(contacts), len(contacts) == 0))
    for k in ('attempts_le_3', 'no_unchecked_continuation', 'no_modelled_penetration_whole_mission'):
        if k in mission_checks:
            checks[k] = mission_checks[k]
    return checks, combine(checks.values()), metrics


# States from which the parking-specific evaluation has begun (first target confirmation).
CONFIRMED_STATES = {'STOPPING_EXPLORATION', 'SETTLING_MOTION', 'LOCALIZE_G1', 'G1_LOCALIZED',
                    'PARKING_CANDIDATES_READY', 'EVALUATING_PARKING_PATHS', 'PARKING_PATH_FEASIBLE',
                    'NAVIGATING_TO_PREPARKING', 'NAVIGATING_TO_PARKING', 'PARKED', 'RETURNING_TO_START',
                    'RETURNING_TO_OBSERVATION', 'EXPLORING_AROUND_G1', 'PARKING_PLANNING_FAILED',
                    'PARKING_EXECUTION_FAILED', 'MISSION_COMPLETE'}


def p3_exclusion(*, pilot, smoke, infrastructure_failure, metadata_problem, interrupted, needs_review,
                 reached_states, terminal, timeout):
    """P3 exclusion rule (draft protocol section 6, resolved 2026-12-10); pure and outcome-blind.

    (excluded, reason). Excludable only: not a benchmark execution (pilot/smoke); harness-detected
    recording/orchestration failure (infrastructure_failure True - independent of the mission);
    pre-evaluation metadata integrity failure; and, BEFORE the first target confirmation, an inherited
    search failure, an interruption or an unclassifiable stack exit. AFTER the first confirmation an
    interruption, an unclassifiable stack exit (needs_review) or any timeout counts as a failure of the
    execution: no manual review can turn it into an exclusion.
    """
    confirmed = bool(set(reached_states) & CONFIRMED_STATES)
    if pilot or smoke:
        return True, 'not_a_benchmark_execution'
    if infrastructure_failure is True:
        return True, 'infrastructure_failure (harness-detected, mission-independent)'
    if metadata_problem:
        return True, f'metadata_integrity: {metadata_problem}'
    if not confirmed:
        if interrupted or needs_review:
            return True, 'interrupted_or_unclassified_before_confirmation'
        if terminal or timeout:
            return True, 'inherited_search_failure (reported in the inherited-search denominator)'
        return True, 'no_outcome_before_confirmation'
    if interrupted or needs_review:
        return False, 'counted: interrupted or unclassified stack exit after confirmation'
    return False, None


def evaluate(run):
    tr = run.transitions()
    reached = {c for _, _, c, _, _ in tr}
    terminal = next((c for _, _, c, _, _ in reversed(tr) if c in TERMINAL), None) or (run.result or {}).get('terminal_state')
    failure = next((d['code'] for d in reversed(run.events('planning_failure'))), None)
    if terminal and terminal != 'MISSION_COMPLETE' and failure is None:
        failure = next((r for _, _, c, r, _ in reversed(tr) if c == terminal), None)
    stages = stage_rows(run)
    parked = parking_rows(run, stages)
    attempts = max((s['attempt'] or 0 for s in stages), default=0) if run.diag else None
    timeout = bool((run.result or {}).get('timeout'))
    # parking verification
    if run.excluded_reason:
        verified_parking = X
    elif parked:
        vs = [p['verdict'] for p in parked]
        verified_parking = 'pass' if 'pass' in vs else 'fail' if 'fail' in vs and U not in vs else (
            'fail' if all(v == 'fail' for v in vs) else U)
    elif 'PARKED' in reached:
        verified_parking = f'{U}: parked per the mission log, no wait records'
    elif terminal or timeout:
        verified_parking = 'not_parked'
    else:
        verified_parking = U
    # mission verification: every required stage, the software's own completion, FR-09 sequencing
    unchecked = unchecked_continuations(run)
    dep = [s for s in stages if s['purpose'] == 'departure_after_parking']
    ret = [s for s in stages if s['purpose'] == 'return_after_interaction']
    mission_checks = {}
    whole_clear, whole_pair, whole_scope, whole_window = whole_mission_clearance(run)
    if parked:
        best = next((p for p in parked if p['verdict'] == 'pass'), parked[-1])
        mission_checks = {f'parking.{k}': v for k, v in best['checks'].items()}
        mission_checks['departure_xy'] = dep[-1]['xy_verdict'] if dep else f'{U}: no departure after parking'
        mission_checks['departure_yaw'] = dep[-1]['yaw_verdict'] if dep else f'{U}: no departure after parking'
        mission_checks['return_to_true_start'] = ret[-1]['xy_verdict'] if ret else f'{U}: no return'
        mission_checks['attempts_le_3'] = verdict(attempts, attempts is not None and attempts <= FR['max_attempts'])
        mission_checks['no_unchecked_continuation'] = verdict(unchecked, unchecked == 0, 'no diagnostics')
        mission_checks['no_modelled_penetration_whole_mission'] = verdict(
            whole_clear, whole_clear is not None and whole_clear >= 0.0, whole_scope)
        mission_checks['software_reported_complete'] = ('pass' if terminal == 'MISSION_COMPLETE'
                                                        else 'fail' if terminal else f'{U}: no terminal state')
    if run.excluded_reason:
        verified_mission = X
    elif parked:
        verified_mission = combine(mission_checks.values())
    elif 'PARKED' in reached:
        verified_mission = f'{U}: parked per the mission log, stages not measurable'
    elif terminal or timeout:
        verified_mission = 'fail'          # known: the mission did not park (refusal, failure or timeout)
    else:
        verified_mission = U
    # contradictions between the reported terminal state and independently verified stages
    contradictions = []
    stage_fail = [k for k, v in mission_checks.items() if v == 'fail' and k != 'software_reported_complete']
    if terminal == 'MISSION_COMPLETE' and stage_fail:
        contradictions.append('reported complete but independently failed: ' + ','.join(stage_fail))
    stage_vals = [v for k, v in mission_checks.items() if k != 'software_reported_complete']
    if terminal and terminal != 'MISSION_COMPLETE' and stage_vals and all(v == 'pass' for v in stage_vals):
        contradictions.append(f'terminal state {terminal} although every verified stage passed')
    if terminal == 'MISSION_COMPLETE' and 'PARKED' not in reached and tr:
        contradictions.append('reported complete without reaching PARKED')
    # outcome category
    if run.excluded_reason:
        category = run.excluded_reason
    elif 'PARKED' in reached:
        category = 'parked'
    elif failure in REFUSAL_BOUNDED:
        category = 'bounded_search_exhaustion'
    elif failure in REFUSAL_CONSERVATIVE:
        category = 'conservative_refusal'
        ideal = ideal_model_check(run)
        run.notes.append(f'idealized model check: {ideal}')
        if isinstance(ideal, int) and ideal == 0:
            category = 'verified_infeasible_ideal_model'
        elif isinstance(ideal, int):
            run.notes.append('refusal although the idealized model has admissible poses: needs review before any '
                             'claim of an incorrect refusal')
    elif timeout:
        category = 'timeout'
    elif terminal:
        category = 'execution_failure'
    else:
        category = 'unverifiable'
    vals = list(mission_checks.values())
    status = (X if run.excluded_reason else 'unverifiable' if not parked and 'PARKED' in reached
              else 'not_applicable' if not parked
              else 'verified' if vals and not any(str(v).startswith(U) for v in vals)
              else 'unverifiable' if all(str(v).startswith(U) for v in vals) else 'partially_verifiable')
    row = {
        'execution_id': run.execution_id, 'trial_id': run.trial_id, 'execution_index': run.execution_index,
        'block': run.block, 'pilot': run.pilot, 'pilot_indicators': run.pilot_indicators,
        'metadata_disagreements': run.metadata_disagreements, 'legacy_recording': run.legacy, 'simulator': run.simulator,
        'world': run.world, 'scenario': run.scenario, 'scenario_key': run.scenario_key, 'start_index': run.start_index,
        'noise_seed': run.noise_seed, 'termination': (run.result or {}).get('termination'),
        'reported_terminal_state': terminal, 'reported_complete': terminal == 'MISSION_COMPLETE',
        'verified_parking': verified_parking, 'verified_mission': verified_mission, 'verification_status': status,
        'parking_success_but_mission_failed': verified_parking == 'pass' and verified_mission == 'fail',
        'contradictions': contradictions, 'outcome_category': category, 'failure_reason': failure,
        'infrastructure_failure': run.infrastructure_failure, 'interrupted': run.interrupted,
        'needs_review': run.needs_review, 'timeout': timeout, 'attempts': attempts,
        'actual_basket_distance_m': parked[-1]['actual_basket_distance_m'] if parked else None,
        'approx_min_clearance_whole_run_m': whole_clear, 'approx_clearance_scope': whole_scope,
        'approx_clearance_whole_run_pair': whole_pair, 'whole_mission_window_ns': list(whole_window),
        'whole_mission_modelled_penetration': penetration_text(whole_clear, whole_pair, whole_scope),
        'contact_events': (f'unavailable ({run.contacts_reason})' if run.contacts is None else len(run.contacts)),
        'basket_pose_source': 'derived: true base_link pose + planner task point (-0.28, 0) in base_link',
        'alignment_status': run.alignment.status, 'alignment_T_world_map': run.alignment.T_world_map,
        'alignment_method': run.alignment.method, 'alignment_robust': run.alignment.robust,
        'alignment_cross_check': run.alignment.cross_check, 'alignment_sensitivity': run.alignment.sensitivity,
        'alignment_spread_xy_m': run.alignment.spread_xy_m, 'alignment_spread_yaw_rad': run.alignment.spread_yaw_rad,
        'model_origin': run.alignment.model_origin,
        'max_drift_xy_m': max((d['delta_xy_m'] for d in run.alignment.drift), default=None),
        'max_drift_yaw_rad': max((abs(d['delta_yaw_rad']) for d in run.alignment.drift), default=None),
        'truth_source': run.truth_source, 'g1_reference': None if run.g1 is None else run.g1[3],
        'mission_checks': mission_checks, 'notes': '; '.join(run.notes)}
    excluded_p3, why_p3 = p3_exclusion(
        pilot=run.pilot, smoke=(run.result or {}).get('termination') == 'smoke_test',
        infrastructure_failure=run.infrastructure_failure,
        metadata_problem=(run.excluded_reason if run.excluded_reason in ('metadata_inconsistent', 'metadata_incomplete')
                          else None),
        interrupted=run.interrupted, needs_review=run.needs_review, reached_states=reached,
        terminal=terminal, timeout=timeout)
    row['p3_excluded'], row['p3_exclusion_reason'] = excluded_p3, why_p3
    import scene_geometry as sg
    fchecks, fverdict, fmetrics = fm.evaluate_final(
        run, stages, parked, run.region, approx_clearance=approx_clearance, departure_su2=departure_su2,
        outline_gap=outline_gap, footprint=[tuple(v) for v in sg.parking_footprint()],
        radius=SU2['interaction_radius_m'], resolution=SU2['no_approach_resolution_m'],
        wait_check=lambda attempt: attempt['checks']['stationary_wait'])
    if excluded_p3:
        final_verdict = X
    elif run.region is None:
        final_verdict = fverdict
    elif parked:
        final_verdict = fverdict
    elif 'PARKED' in reached:
        final_verdict = f'{U}: parked per the mission log, no wait records'
    elif terminal or timeout:
        final_verdict = 'fail'       # after confirmation the mission did not park: refusal, failure or timeout
    else:
        final_verdict = U
    row['task_checks_final'], row['verified_task_final'] = fchecks, final_verdict
    row['final_metrics'] = fmetrics
    row['placement_region'] = None if run.region is None else run.region['path']
    su2_checks, su2_verdict, su2_metrics = task_scope_su2(run, stages, parked, mission_checks)
    row['task_checks_su2'] = su2_checks
    # P3 exclusion (not the historical excluded_reason); unparked after confirmation counts as fail.
    row['verified_task_su2'] = (X if excluded_p3 else su2_verdict if parked
                                else 'fail' if (terminal or timeout) and 'PARKED' not in reached
                                else verified_mission)
    row['su2_departure'] = su2_metrics
    return row, stages, parked


# ---- localization, planning (FR-04..06), stops --------------------------------------------------

def localization_rows(run):
    out = []
    for d in run.events('target_observed'):
        est = d.get('position_map')
        w = run.alignment.to_world((est[0], est[1], 0.0)) if est else None
        reason = (run.alignment.status if w is None else None if run.g1_measured
                  else 'G1 truth not measured (configured pose only)' if run.g1 else 'no G1 pose')
        err = None if reason else math.hypot(w[0] - run.g1[0], w[1] - run.g1[1])
        hy = d.get('heading_yaw_rad')
        herr = None if reason or hy is None else abs(wrap(hy + run.alignment.T_world_map[2] - run.g1[2]))
        out.append({'execution_id': run.execution_id, 'stamp_ns': d['stamp_ns'], 'position_source': d.get('position_source'),
                    'estimate_map': est, 'estimate_world': w, 'position_error_m': err, 'heading_status': d.get('heading_status'),
                    'heading_error_rad': herr, 'camera_range_m': d.get('camera_range_m'),
                    'depth_frames': d.get('depth_frames'), 'unavailable_reason': reason})
    for d in run.events('target_unverified'):
        out.append({'execution_id': run.execution_id, 'stamp_ns': d['stamp_ns'], 'position_source': 'unverified',
                    'unavailable_reason': d.get('reason')})
    return out


def fr05_exact(run, rnd, sel):
    """The three FR-05 criteria on the EXACT planning grid of the round (identity verified first)."""
    import hashlib
    import numpy as np
    from ridgeback_autonomy.mission import parking_planner as pp
    from ridgeback_autonomy.mission.parking_geometry import rotated_footprint_vertices
    import scene_geometry as sg
    snap = (rnd.get('map') or {}).get('snapshot') or {}
    md5 = snap.get('md5_int8')
    path = ld.planning_grids(run.x).get(md5) if md5 else None
    na = f'{U}: exact planning grid not recorded'
    if not snap.get('published') or path is None:
        return {'grid_identity': na, 'fr05_no_nonfree_cells': na, 'fr05_occupied_center_clearance': na,
                'fr05_g1_reference_gap': na}
    m = np.load(path)
    data = m['data']
    raw = np.ascontiguousarray(data, dtype=np.int8).tobytes()
    info = rnd['map']
    if (hashlib.md5(raw).hexdigest() != md5 or data.shape != (info['height'], info['width'])
            or abs(float(m['resolution']) - info['resolution']) > 1e-9 or str(m['frame_id']) != info['frame_id']
            or any(abs(a - b) > 1e-6 for a, b in zip(m['origin'], info['origin']))):
        bad = 'fail: snapshot content or geometry differs from the planning record'
        return {'grid_identity': bad, 'fr05_no_nonfree_cells': f'{U}: grid identity', 'fr05_occupied_center_clearance':
                f'{U}: grid identity', 'fr05_g1_reference_gap': f'{U}: grid identity'}
    grid = pp.GridSnapshot(str(m['frame_id']), int(m['stamp_ns']), float(m['resolution']), data.shape[1], data.shape[0],
                           float(m['origin'][0]), float(m['origin'][1]), float(m['origin'][2]), data)
    polygon = rotated_footprint_vertices(tuple(map(tuple, sg.parking_footprint())), *sel['final_pose_map'])
    nonfree = pp.footprint_rejection_reason(polygon, grid, pp.ORIGINAL_OCCUPIED_THRESHOLD)
    rows, cols = np.nonzero(data >= pp.ORIGINAL_OCCUPIED_THRESHOLD)
    cx, cy = grid.cell_centers(cols, rows)
    clear = float(pp.points_to_polygon_distance(cx, cy, polygon).min()) if len(cx) else None
    tx, ty = rnd['target_map']
    gap = float(pp.points_to_polygon_distance([tx], [ty], polygon)[0])
    return {'grid_identity': 'pass', 'nonfree_reason': nonfree,
            'fr05_no_nonfree_cells': 'pass' if nonfree is None else 'fail',
            'occupied_center_clearance_m': clear,
            'fr05_occupied_center_clearance': verdict(clear, clear is not None and clear >= FR['occupied_center_clearance_m'] - 1e-9,
                                                      'no occupied cells in the grid'),
            'g1_reference_gap_m': gap, 'fr05_g1_reference_gap': verdict(gap, gap >= FR['g1_reference_gap_m'] - 1e-9)}


def planning_rows(run):
    out = []
    tr = run.transitions()
    rounds = run.events('planning_round')
    for i, r in enumerate(rounds):
        k = r['planning_round']
        t0 = r['stamp_ns']
        t1 = rounds[i + 1]['stamp_ns'] if i + 1 < len(rounds) else math.inf
        inr = lambda e: e.get('planning_round') == k
        req = [e for e in run.events('route_check_request') if inr(e)]
        res = [e for e in run.events('route_check_result') if inr(e)]
        batches = [e for e in run.events('route_batch') if inr(e)]
        bends = [e for e in run.events('route_batch_end') if inr(e)]
        sel = next((e for e in run.events('candidate_selected') if inr(e)), None)
        fail = next((e for e in run.events('planning_failure') if t0 <= e['stamp_ns'] < t1), None)
        # The node sets the round's route-evaluation deadline when geometric candidates are ready
        # and sets it AGAIN if it first had to wait for post-planning motion settlement; the last
        # record before the round ended is the deadline in force.
        end_seq = (sel or fail or {}).get('seq', math.inf)
        deadlines = [e for e in run.events('route_evaluation_deadline')
                     if t0 <= e['stamp_ns'] < t1 and e.get('seq', 0) <= end_seq]
        deadline = deadlines[-1] if deadlines else None
        pending = Counter(e.get('candidate_id') for e in req)
        for e in res:
            pending[e.get('candidate_id')] -= 1
        unaccounted = sum(v for v in pending.values() if v > 0)
        outcomes = Counter(e.get('outcome') for e in res)
        completed = [e for e in res if e.get('outcome') in ('valid', 'rejected', 'goal_rejected', 'cancelled')]
        durations = [e.get('duration_monotonic_s') for e in completed if e.get('duration_monotonic_s') is not None]
        over = [d for d in durations if d > FR['request_timeout_s']]
        enforce_lat = []
        for e in res:
            if e.get('outcome') == 'timeout_enforced':
                q = next((q for q in req if q.get('candidate_id') == e.get('candidate_id')), None)
                if q and q.get('request_deadline_monotonic_s') is not None and e.get('monotonic_s') is not None:
                    enforce_lat.append(e['monotonic_s'] - q['request_deadline_monotonic_s'])
        cancel_lat = []
        for c in [e for e in run.events('route_check_cancel_request') if inr(e)]:
            after = next((e for e in res if e.get('candidate_id') == c.get('candidate_id') and e.get('seq', 0) > c.get('seq', 0)), None)
            if after and after.get('monotonic_s') is not None and c.get('monotonic_s') is not None:
                cancel_lat.append(after['monotonic_s'] - c['monotonic_s'])
        dl = None if deadline is None else deadline.get('deadline_monotonic_s')
        end_m = (sel or fail or {}).get('monotonic_s')
        anchor = None if dl is None else dl - deadline['timeout_s']
        window_used_s = eval_s = before_eval_s = timeout_cause = enforce_round = None
        late_starts, short_starts = [], []
        if deadline is None:
            deadline_v = f'{U}: no deadline record'
        elif end_m is None or dl is None:
            deadline_v = f'{U}: round end or deadline not recorded'
        else:
            window_used_s = end_m - anchor
            eval_s = None if deadline.get('monotonic_s') is None else end_m - deadline['monotonic_s']
            before_eval_s = None if deadline.get('monotonic_s') is None else deadline['monotonic_s'] - anchor
            if fail is not None and fail['code'] == 'planner_timeout':
                # Two different limits end a round under the same code: the shared round deadline,
                # or the 3 s limit of the one request in flight (tick check or late result).
                stopped = [e for e in res if e.get('outcome') in ('timeout_enforced', 'late_discarded')]
                q = None if not stopped else next(
                    (q for q in reversed(req) if q.get('candidate_id') == stopped[-1].get('candidate_id')), None)
                req_dl = None if q is None else q.get('request_deadline_monotonic_s')
                if end_m >= dl - 1e-9:
                    timeout_cause, enforce_round = 'round_deadline', end_m - dl
                    deadline_v = 'pass'
                elif req_dl is not None and end_m >= req_dl - 1e-9:
                    timeout_cause = 'request_timeout'
                    deadline_v = ('not applicable: the round ended by an individual request timeout '
                                  'before the round deadline')
                else:
                    timeout_cause = 'unexplained'
                    deadline_v = 'fail'
            else:
                deadline_v = 'pass' if end_m <= dl + 1e-9 else 'fail'
            # With a feasible route in hand no check may start unless it can finish before the
            # deadline; without one a check may start with less than one request timeout left.
            for q in req:
                qdl = q.get('request_deadline_monotonic_s')
                if qdl is None or qdl <= dl + 1e-9:
                    continue
                in_hand = any(e.get('outcome') == 'valid' and e.get('seq', 0) < q.get('seq', 0) for e in res)
                (late_starts if in_hand else short_starts).append(q.get('candidate_id'))
        late_rule = ('not applicable (no requests)' if not req else f'{U}: no deadline' if dl is None
                     else 'fail' if late_starts else 'pass')
        start = next((t for t, _, c, _, _ in reversed(tr) if c == 'G1_LOCALIZED' and t <= t0), None)
        end = next((t for t, _, c, _, _ in tr if t >= t0 and c in ('PARKING_PATH_FEASIBLE', 'PARKING_PLANNING_FAILED',
                                                                      'EXPLORING_AROUND_G1', 'RETURNING_TO_START')), None)
        cands = r.get('candidates') or []
        reach = None if sel is None else sel.get('planned_reach_m')
        size = lambda b: b.get('size', len(b.get('candidate_ids', [])))
        row = {
            'execution_id': run.execution_id, 'planning_round': k, 'stamp_ns': t0,
            'candidates': len(cands), 'valid': sum(c['status'] in ('valid', 'selected') for c in cands),
            'rejections': dict(Counter(c['reason'] for c in cands if c['status'] not in ('valid', 'selected'))),
            'valid_by_class': dict(Counter(c.get('preference') for c in cands if c['status'] in ('valid', 'selected'))),
            'route_requests': len(req), 'route_results': len(res), 'unaccounted_requests': unaccounted,
            'outcomes': dict(outcomes), 'batches': len(batches), 'max_batch_size': max((size(b) for b in batches), default=0),
            'batch_durations_s': [b.get('duration_monotonic_s') for b in bends],
            'route_request_durations_s': durations, 'route_check_effort_s': sum(durations) if durations else 0.0,
            'timeout_enforcement_latency_s': enforce_lat, 'cancellation_latency_s': cancel_lat,
            'route_deadline_records': len(deadlines), 'route_deadline_renewed': len(deadlines) > 1,
            'route_window_used_s': window_used_s, 'before_route_evaluation_s': before_eval_s,
            'route_evaluation_s': eval_s, 'planner_timeout_cause': timeout_cause,
            'round_deadline_enforcement_latency_s': enforce_round,
            'checks_started_with_less_than_a_request_timeout_left': short_starts,
            'checks_started_past_the_deadline_with_a_route_in_hand': late_starts,
            'planning_round_s': None if start is None or end is None else (end - start) * 1e-9,
            'selected_sector': None if sel is None else sel.get('preference'), 'selected_planned_reach_m': reach,
            'failure_code': None if fail is None else fail['code'],
            'fr04_planned_reach': verdict(reach, reach is not None and FR['effective_reach_m'][0] - 1e-9 <= reach
                                          <= FR['effective_reach_m'][1] + 1e-9, 'no selection in this round'),
            'fr06_route_checks_le_16': 'pass' if len(req) <= FR['max_route_checks'] else 'fail',
            'fr06_batch_le_6': 'pass' if all(size(b) <= FR['batch_size'] for b in batches) else 'fail',
            'fr06_request_timeout': ('fail' if over else f'{U}: {unaccounted} requests without a result' if unaccounted
                                     else 'pass' if req else 'not applicable (no requests)'),
            'fr06_route_evaluation_deadline': deadline_v if req else 'not applicable (no requests)',
            'fr06_no_check_started_past_the_deadline_with_a_route_in_hand': late_rule}
        if sel is not None:
            row.update(fr05_exact(run, r, sel))
        else:
            row['grid_identity'] = 'not applicable (no selection)'
        out.append(row)
    explore = [(t, c) for t, _, c, _, _ in tr]
    total = sum((t2 - t) * 1e-9 for (t, c), (t2, _) in zip(explore, explore[1:]) if c == 'EXPLORING_AROUND_G1')
    for row in out:
        row['focused_exploration_total_s'] = total
        row['focused_exploration_rounds'] = sum(c == 'EXPLORING_AROUND_G1' for _, c in explore)
    return out


def stop_rows(run):
    out = []
    goals = run.events('navigation_goal')
    stops = run.events('stop_confirmed')
    for v in run.events('motion_veto'):
        t = v['stamp_ns']
        end = next((g['stamp_ns'] for g in goals if g['stamp_ns'] > t), math.inf)
        vel = [(tt, p) for tt, p in zip(run.odom.t, run.odom.p) if t - int(ODOM_FRESH_S * 1e9) <= tt <= end]
        near = min((abs(tt - t) for tt, _ in vel), default=math.inf) * 1e-9
        row = {'execution_id': run.execution_id, 'attempt': v.get('attempt'), 'generation': v.get('generation'),
               'context': v.get('context'), 'stamp_ns': t, 'reason': v.get('reason'),
               'scan_inputs': ('from this check' if v.get('inputs_from_this_check')
                               else 'stale or unavailable (the veto reason is an input problem)'),
               'scan_age_s': v.get('scan_age_s') if v.get('inputs_from_this_check') else None,
               'nearest_return_m': v.get('nearest_return_m'), 'live_g1_gap_m': v.get('g1_gap_m')}
        if near > ODOM_FRESH_S:
            row['standstill_reason'] = f'{U}: no odometry within {ODOM_FRESH_S} s of the decision'
        else:
            at = min(vel, key=lambda q: abs(q[0] - t))[1]
            row['speed_at_decision_mps'], row['yaw_rate_at_decision_radps'] = math.hypot(at[0], at[1]), abs(at[2])
            after = [(tt, p) for tt, p in vel if tt >= t]
            low = lambda p: math.hypot(p[0], p[1]) < STANDSTILL_V_MPS and abs(p[2]) < STANDSTILL_W_RADPS
            first_low = next((tt for tt, p in after if low(p)), None)
            confirmed = None
            for i, (ti, p) in enumerate(after):
                if not low(p):
                    continue
                seg = [q for q in after[i:] if q[0] <= ti + int(STANDSTILL_HOLD_S * 1e9)]
                if (seg[-1][0] - ti >= STANDSTILL_HOLD_S * 1e9 * 0.95 and all(low(q[1]) for q in seg)
                        and max((b[0] - a[0] for a, b in zip(seg, seg[1:])), default=0) <= ODOM_FRESH_S * 1e9):
                    confirmed = ti
                    break
            row['first_low_speed_s'] = None if first_low is None else (first_low - t) * 1e-9
            row['confirmed_standstill_s'] = None if confirmed is None else (confirmed - t) * 1e-9
            row['standstill_reason'] = None if confirmed else f'{U}: no sustained standstill before the next goal'
            if confirmed and run.truth_covered(t, confirmed):
                pts = [p for _, p in run.truth.window(t, confirmed)]
                row['net_translation_m'] = math.hypot(pts[-1][0] - pts[0][0], pts[-1][1] - pts[0][1])
                row['path_length_m'] = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
                row['net_rotation_rad'] = abs(wrap(pts[-1][2] - pts[0][2]))
                row['cumulative_rotation_rad'] = sum(abs(wrap(b[2] - a[2])) for a, b in zip(pts, pts[1:]))
            else:
                row['motion_after_veto_reason'] = f'{U}: no standstill or ground-truth gaps'
        mission_stop = next((s for s in stops if t < s['stamp_ns'] <= end), None)
        row['mission_stop_confirmed_s'] = None if mission_stop is None else (mission_stop['stamp_ns'] - t) * 1e-9
        for name, rows in run.cmds.items():
            z = next((tt for tt, s, w in rows if t <= tt <= end and s < 1e-4 and abs(w) < 1e-4), None)
            row[f'first_zero_cmd_{name}_s'] = None if z is None else (z - t) * 1e-9
        out.append(row)
    return out


def fr_rows(run, row, stages, parked, loc, plan, stops):
    def r(fr_id, measure, value, status, evidence):
        return {'execution_id': run.execution_id, 'fr': fr_id, 'measure': measure, 'value': value,
                'status': X if run.excluded_reason else status, 'evidence': evidence}
    tr = run.transitions()
    base = tr[0][4] if tr else None
    t0 = next((t for t, p, c, _, _ in tr if c == 'SEARCH_G1'), None)
    td = next((t for t, p, c, rs, _ in tr if 'target confirmed' in rs), None)
    out = [r('FR-01', 'time to detection [s]', None if t0 is None or td is None else (td - t0) * 1e-9,
             'measured' if t0 and td else U, f"transitions ({'simulation time' if base == 'sim' else 'host clock' if base else 'none'})"),
           r('FR-02', 'detection confirmed', td is not None if tr else None, 'measured' if tr else U, 'transitions')]
    errs = [x for x in loc if x.get('position_error_m') is not None]
    out.append(r('FR-03', 'last position error [m]', errs[-1]['position_error_m'] if errs else None,
                 'measured' if errs else U, 'target_observed, measured G1 truth, initial alignment'))
    for p in plan:
        out.append(r('FR-04', f"round {p['planning_round']} planned reach [m]", p['selected_planned_reach_m'],
                     p['fr04_planned_reach'], 'candidate_selected'))
        for key, val in (('fr05_no_nonfree_cells', p.get('nonfree_reason')),
                         ('fr05_occupied_center_clearance', p.get('occupied_center_clearance_m')),
                         ('fr05_g1_reference_gap', p.get('g1_reference_gap_m'))):
            out.append(r('FR-05', f"round {p['planning_round']} {key}", val, p.get(key, p.get('grid_identity')),
                         f"exact planning grid, identity {p.get('grid_identity')}"))
        for key in ('fr06_route_checks_le_16', 'fr06_batch_le_6', 'fr06_request_timeout', 'fr06_route_evaluation_deadline',
                    'fr06_no_check_started_past_the_deadline_with_a_route_in_hand'):
            out.append(r('FR-06', f"round {p['planning_round']} {key}", None, p[key], 'route diagnostics'))
    for s in stages:
        if s['purpose'] in ('preparking', 'final'):
            out.append(r('FR-07', f"attempt {s['attempt']} {s['purpose']} xy/yaw at arrival",
                         f"{s['independent_error_xy_m']}/{s['independent_error_yaw_rad']}",
                         combine([s['xy_verdict'], s['yaw_verdict']]), s['independent_reason'] or 'truth + initial alignment'))
        if s['purpose'] == 'final' and 'settled_xy_verdict' in s:
            out.append(r('FR-07', f"attempt {s['attempt']} final xy/yaw after settlement",
                         f"{s['settled_error_xy_m']}/{s['settled_error_yaw_rad']}",
                         combine([s['settled_xy_verdict'], s['settled_yaw_verdict']]), 'truth at the confirmed stop'))
    for p in parked:
        out.append(r('FR-08', f"attempt {p['attempt']} actual basket distance [m]", p['actual_basket_distance_m'],
                     p['checks']['actual_basket_distance'], p['g1_reference']))
        out.append(r('FR-08', f"attempt {p['attempt']} stationary wait [s]", p['waited_s'], p['checks']['stationary_wait'],
                     'wait_start/wait_end of the same attempt + truth coverage and stationarity'))
    for s in stages:
        if s['purpose'] in ('departure_after_parking', 'departure_recovery', 'return_after_interaction', 'guarded_return'):
            out.append(r('FR-08', f"{s['purpose']} (generation {s['generation']})",
                         s.get('return_error_to_true_start_m', s['independent_error_xy_m']),
                         combine([s['xy_verdict']] + ([] if s['yaw_verdict'] == 'not required' else [s['yaw_verdict']])),
                         'true initial pose' if 'return' in s['purpose'] else 'truth + initial alignment'))
    unchecked = unchecked_continuations(run)
    out.append(r('FR-09', 'goals after a veto without terminal result and confirmed stop', unchecked,
                 verdict(unchecked, unchecked == 0, 'no diagnostics'), 'diagnostics sequence'))
    out.append(r('FR-09', 'parking attempts', row['attempts'],
                 verdict(row['attempts'], row['attempts'] is not None and row['attempts'] <= FR['max_attempts'], 'no diagnostics'),
                 'navigation goals'))
    v = row['approx_min_clearance_whole_run_m']
    out.append(r('FR-09', 'approximate signed clearance over the whole mission window [m] (negative = modelled '
                 'geometric penetration)', v, verdict(v, v is not None and v >= 0, row['approx_clearance_scope']),
                 'APPROXIMATE planar check, not contact evidence; contact events unavailable'))
    return out


# ---- trials, rates and reporting ----------------------------------------------------------------

EXCLUDED = ('infrastructure_failure', 'interrupted', 'needs_review', 'metadata_inconsistent', 'metadata_incomplete',
            'smoke_test')


def is_pilot_row(r):
    """Pilot by flag OR by identifier prefix (independent safeguards)."""
    return bool(r.get('pilot')) or any(str(r.get(k) or '').startswith('pilot_') for k in ('trial_id', 'execution_id'))


def select_trials(rows, planned=None):
    """One eligible execution per planned trial (the first by execution index). Pilots and legacy
    recordings never enter; unresolved trials are reported explicitly."""
    by = defaultdict(list)
    for r in rows:
        if r['legacy_recording'] or is_pilot_row(r) or not r['trial_id']:
            continue
        by[r['trial_id']].append(r)
    trials = []
    for tid in (planned or sorted(by)):
        execs = sorted(by.get(tid, []), key=lambda r: r['execution_index'] or 0)
        eligible = [r for r in execs if r['outcome_category'] not in EXCLUDED]
        sel = eligible[0] if eligible else None
        ref = sel or (execs[0] if execs else {})
        trials.append({'trial_id': tid, 'executions': len(execs),
                       'infrastructure_failures': sum(r['outcome_category'] == 'infrastructure_failure' for r in execs),
                       'interrupted': sum(r['outcome_category'] == 'interrupted' for r in execs),
                       'needs_review': sum(r['outcome_category'] == 'needs_review' for r in execs),
                       'selected_execution': None if sel is None else sel['execution_id'],
                       'status': 'selected' if sel else ('not executed' if not execs else 'unresolved'),
                       'block': ref.get('block'), 'scenario': ref.get('scenario'), 'start_index': ref.get('start_index')})
    return trials


def wilson(k, n, z=1.959964):
    if n == 0:
        return None
    p, d = k / n, 1 + z * z / n
    c, h = (p + z * z / (2 * n)) / d, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def summary_md(rows, trials, planned_count):
    byid = {r['execution_id']: r for r in rows}
    L = ['# Evaluation summary (descriptive)', '',
         'One selected execution per planned trial (the first eligible one); infrastructure failures, '
         'interruptions and unreviewed executions are excluded but listed. Pilots and legacy recordings are '
         'never included. Every rate states its denominator; k/n intervals are Wilson 95 % ranges used '
         'descriptively. Scenarios share start poses (paired design); no hypothesis test is applied.', '']
    n_sel = sum(t['status'] == 'selected' for t in trials)
    L.append(f'Planned trials: {planned_count if planned_count is not None else "not given (no --protocol)"}. '
             f'Selected: {n_sel}. Unresolved: {sum(t["status"] == "unresolved" for t in trials)}. '
             f'Not executed: {sum(t["status"] == "not executed" for t in trials)}.')
    L.append('')
    sel = [byid[t['selected_execution']] for t in trials if t['selected_execution']]
    groups = defaultdict(list)
    for r in sel:
        groups[(r['block'], r['simulator'], r['scenario'])].append(r)
    L += ['| Block | Simulator | Scenario | n = selected trials | reported complete k/n | verified parking pass/fail/not parked/unavailable '
          '| verified mission pass/fail/unavailable | categories |', '|---|---|---|---|---|---|---|---|']
    for (blk, sim, sc), rr in sorted(groups.items(), key=lambda kv: str(kv[0])):
        n = len(rr)
        k = sum(r['reported_complete'] for r in rr)
        w = wilson(k, n)
        cnt = lambda key, v: sum(str(r[key]).startswith(v) for r in rr)
        L.append(f"| {blk} | {sim} | {sc} | {n} | {k}/{n} [{w[0]:.2f}, {w[1]:.2f}] | "
                 f"{cnt('verified_parking', 'pass')}/{cnt('verified_parking', 'fail')}/{cnt('verified_parking', 'not_parked')}/"
                 f"{cnt('verified_parking', U)} of {n} | "
                 f"{cnt('verified_mission', 'pass')}/{cnt('verified_mission', 'fail')}/{cnt('verified_mission', U)} of {n} | "
                 f"{dict(Counter(r['outcome_category'] for r in rr))} |")
    for blk in sorted({r['block'] for r in sel if r['block']}):
        rr = [r for r in sel if r['block'] == blk]
        starts = sorted({r['start_index'] for r in rr if r['start_index'] is not None})
        scen = sorted({r['scenario'] for r in rr})
        L += ['', f'## Paired view, block {blk} (start index x scenario: category / verified parking)', '',
              '| Start | ' + ' | '.join(scen) + ' |', '|---|' + '---|' * len(scen)]
        for s in starts:
            cells = []
            for sc in scen:
                m = [r for r in rr if r['start_index'] == s and r['scenario'] == sc]
                cells.append(','.join(f"{r['outcome_category']}/{r['verified_parking']}" for r in m) or '—')
            L.append(f'| {s} | ' + ' | '.join(cells) + ' |')
    L += ['', '## Replacements and unresolved trials', '',
          '| Trial | executions | infrastructure | interrupted | needs review | status |', '|---|---|---|---|---|---|']
    for t in trials:
        if t['executions'] != 1 or t['status'] != 'selected':
            L.append(f"| {t['trial_id']} | {t['executions']} | {t['infrastructure_failures']} | {t['interrupted']} | "
                     f"{t['needs_review']} | {t['status']} |")
    L += ['', '## Indicators', '',
          '`verified_parking` verifies the parking position of the best parked attempt only. `verified_mission` '
          'is pass only if every one of these conditions passes (any fail: fail; otherwise any unavailable: '
          'unavailable):', '']
    L += [f'- {c}' for c in MISSION_SUCCESS_CONDITIONS]
    L += ['', 'Negative approximate clearance is reported as modelled geometric penetration; non-negative '
          'approximate clearance is not proof that no contact occurred. Simulator contact events: unavailable '
          '(no contact sensing).']
    other = [r for r in rows if is_pilot_row(r) or r['legacy_recording']]
    L += ['', f'Pilot or legacy executions evaluated but excluded from every rate: {len(other)}.']
    return '\n'.join(L) + '\n'


def write_csv(path, rows):
    keys = list(dict.fromkeys(k for r in rows for k in r)) or ['empty']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: (json.dumps(v) if isinstance(v, (list, tuple, dict)) else U if v is None else v)
                        for k, v in r.items()})


def availability(run):
    x = run.x
    have = lambda n: bool(x and (x / n).exists())
    return {'execution_id': run.execution_id, 'legacy_recording': run.legacy, 'excluded_reason': run.excluded_reason,
            'integrity_ok': (run.integrity or {}).get('ok'), 'integrity_problems': (run.integrity or {}).get('problems'),
            'diagnostics_records': len(run.diag), 'tf': have('tf.csv'), 'clock': have('clock.csv'),
            'cmd_chain': [have(f'cmd_{n}.csv') for n in ('nav', 'smoothed', 'final')],
            'truth_source': run.truth_source, 'truth_samples': len(run.truth), 'truth_resets': run.truth.resets,
            'truth_median_interval_s': (statistics.median(b - a for a, b in zip(run.truth.t, run.truth.t[1:])) * 1e-9
                                        if len(run.truth) > 2 else None),
            'g1_reference': None if run.g1 is None else run.g1[3], 'alignment': run.alignment.status,
            'model_origin': run.model_origin, 'contacts': 'unavailable (no contact sensing)', 'notes': run.notes}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('out')
    ap.add_argument('runs', nargs='+', help='EXEC_DIR or EXEC_DIR=EXTRACTED_DIR')
    ap.add_argument('--scenarios')
    ap.add_argument('--protocol', help='protocol YAML: lists the planned trials for the denominators')
    ap.add_argument('--region', help='placement region file for runs whose parameter dump names none')
    args = ap.parse_args(argv)
    global REGION_OVERRIDE
    REGION_OVERRIDE = args.region
    out = Path(args.out)
    if out.exists() and any(out.iterdir()):
        raise SystemExit(f'output directory not empty, refusing to overwrite: {out}')
    (out / 'trajectories').mkdir(parents=True, exist_ok=True)
    runs, stages, parked_all, loc, plan, stops, frs, avail = [], [], [], [], [], [], [], []
    for spec in args.runs:
        rd, _, xd = spec.partition('=')
        run = Run(rd, xd or None, args.scenarios)
        row, st, pk = evaluate(run)
        runs.append(row); stages += st; parked_all += pk
        lr, pr, sr = localization_rows(run), planning_rows(run), stop_rows(run)
        loc += lr; plan += pr; stops += sr
        frs += fr_rows(run, row, st, pk, lr, pr, sr)
        avail.append(availability(run))
        traj = []
        for t, p in zip(run.truth.t, run.truth.p):
            m = run.map_pose.at(t) if len(run.map_pose) else None
            mw = run.alignment.to_world(m)
            traj.append({'stamp_ns': t, 'truth_x': p[0], 'truth_y': p[1], 'truth_yaw': p[2],
                         'mission_world_x': None if mw is None else mw[0], 'mission_world_y': None if mw is None else mw[1],
                         'mission_world_yaw': None if mw is None else mw[2]})
        write_csv(out / 'trajectories' / f'{run.execution_id}.csv', traj)
    planned = None
    if args.protocol:
        import batch_runner as br
        planned = [t['trial_id'] for t in br.plan_trials(br.load_protocol(args.protocol))]
    trials = select_trials(runs, planned)
    for name, rows in (('runs', runs), ('stages', stages), ('parking_attempts', parked_all), ('localization', loc),
                       ('planning', plan), ('stops', stops), ('fr_assessment', frs), ('trials', trials)):
        write_csv(out / f'{name}.csv', rows)
    json.dump(avail, open(out / 'availability.json', 'w'), indent=1, default=str)
    md = ['# Measurement availability and integrity', '',
          '| Execution | legacy | excluded | integrity ok | diagnostics | TF | clock | truth | resets | alignment | G1 reference |',
          '|---|---|---|---|---|---|---|---|---|---|---|']
    for a in avail:
        md.append(f"| {a['execution_id']} | {a['legacy_recording']} | {a['excluded_reason']} | {a['integrity_ok']} | "
                  f"{a['diagnostics_records']} | {a['tf']} | {a['clock']} | {a['truth_source']} ({a['truth_samples']}) | "
                  f"{a['truth_resets']} | {a['alignment']} | {a['g1_reference']} |")
    (out / 'availability.md').write_text('\n'.join(md) + '\n')
    (out / 'summary.md').write_text(summary_md(runs, trials, None if planned is None else len(planned)))
    # Final-method verdicts with the P3 exclusion rule (the historical summary above is unchanged).
    counted = [r for r in runs if not r.get('p3_excluded')]
    final = {'executions': len(runs), 'p3_excluded': {r['execution_id']: r['p3_exclusion_reason'] for r in runs
                                                      if r.get('p3_excluded')},
             'counted': len(counted),
             'verdicts': {v: sum(str(r.get('verified_task_final')).split(':')[0] == v for r in counted)
                          for v in ('pass', 'fail', U, 'not_applicable')},
             'per_execution': {r['execution_id']: r.get('verified_task_final') for r in runs}}
    json.dump(final, open(out / 'final_method_summary.json', 'w'), indent=1, default=str)
    print(f'{len(runs)} executions evaluated, {sum(t["status"] == "selected" for t in trials)} trials selected -> {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
