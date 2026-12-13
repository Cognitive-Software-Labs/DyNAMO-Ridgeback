"""Physical contact recording for the evaluation (Isaac Sim PhysX contact reports), with health.

Applies PhysxContactReportAPI (threshold 0) to every rigid body under the robot root and logs each
contact report that involves the robot and something that is neither the robot itself nor the
ground: G1 (any prim path containing ``g1``) or a scenario/world object. One CSV row per contact
header: simulation time, category, robot and other prim paths, the largest impulse and its normal.

Health (``<csv>.health.json``, validation stage 2026-12-10). A recording counts as evidence of "no
contact" ONLY if its health file says status ``complete`` and shows: the subscription attached,
the monitored bodies and colliders (basket walls, basket floor and chassis covered), zero callback
errors, the recorded simulation interval and the CSV's final row count and SHA-256. The file is
rewritten at attach ("recording") and at detach ("complete"); a crash leaves "recording", an
attach failure "unavailable" (and no CSV). The evaluator treats anything else as not evaluable.

The classification, the CSV and the health bookkeeping are pure (no Kit import) and unit-tested.
A recorded contact is evidence of contact in the SIMULATOR model (colliders as authored), not a
statement about the physical robot. Wheel-ground and robot-internal contacts are not recorded but
are counted (``filtered_reports``); in practice none are delivered (0 in contact-free runs), so liveness
comes from the heartbeat (``heartbeat_sim_s``), written from the simulation loop every 2 s of simulated time.
"""
from __future__ import annotations

import csv
import hashlib
import json
import math
import os
from dataclasses import dataclass

GROUND_TOKENS = ('groundplane', 'ground_plane', 'defaultgroundplane', '/ground', 'floor')
FIELDS = ['sim_time_s', 'category', 'robot_path', 'other_path', 'max_impulse_ns', 'normal_x', 'normal_y',
          'normal_z', 'position_x', 'position_y', 'position_z']
REQUIRED_COLLIDERS = ('basket_support', 'basket_floor', 'basket_front_wall', 'basket_rear_wall', 'basket_left_wall',
                      'basket_right_wall', 'chassis')
HEALTH_SCHEMA = 'isaac_contact_recording/1'


@dataclass(frozen=True)
class ContactRow:
    sim_time_s: float
    category: str
    robot_path: str
    other_path: str
    max_impulse_ns: float | None
    normal: tuple[float, float, float] | None
    position: tuple[float, float, float] | None


def classify(paths, robot_root='/ridgeback'):
    """(category, robot_path, other_path) for a contact between the prim paths of one header, or
    None when it does not involve the robot, is robot-internal, or is robot-ground."""
    robot = [p for p in paths if p == robot_root or p.startswith(robot_root + '/')]
    other = [p for p in paths if p not in robot]
    if not robot or not other:
        return None
    o = other[0]
    if any(t in o.lower() for t in GROUND_TOKENS):
        return None
    category = 'robot_g1' if 'g1' in o.lower() else 'robot_object'
    return category, robot[0], o


def contact_rows(headers, contact_data, sim_time_s, path_of, robot_root='/ridgeback'):
    """(ContactRows, number of filtered reports) from one PhysX contact-report callback
    (pure given ``path_of``: int id -> path)."""
    rows, filtered = [], 0
    data = list(contact_data)
    for header in headers:
        paths = []
        for field in ('actor0', 'actor1', 'collider0', 'collider1'):
            path = path_of(getattr(header, field, 0))
            if path and path not in paths:
                paths.append(path)
        c = classify(paths, robot_root)
        if c is None:
            filtered += 1
            continue
        impulse = normal = position = None
        offset = getattr(header, 'contact_data_offset', 0)
        count = getattr(header, 'num_contact_data', 0)
        for datum in data[offset:offset + count]:
            v = datum.impulse
            m = math.sqrt(v.x ** 2 + v.y ** 2 + v.z ** 2)
            if impulse is None or m >= impulse:
                impulse = m
                normal = (float(datum.normal.x), float(datum.normal.y), float(datum.normal.z))
                position = (float(datum.position.x), float(datum.position.y), float(datum.position.z))
        rows.append(ContactRow(float(sim_time_s), c[0], c[1], c[2], impulse, normal, position))
    return rows, filtered


# How each required collider is recognised in the robot USD: the basket boxes by their prim names,
# the chassis by the vendor hull's collision meshes (V0 attempt 1, 2026-12-10: matching "chassis" in
# the prim NAME found none; every collider's parent is chassis_link, so a path match would be vacuous).
COLLIDER_PATTERNS = {'basket_support': '/basket_support', 'basket_floor': '/basket_floor', 'basket_front_wall': '/basket_front_wall',
                     'basket_rear_wall': '/basket_rear_wall', 'basket_left_wall': '/basket_left_wall',
                     'basket_right_wall': '/basket_right_wall', 'chassis': '/vendor_chassis/base_link/collisions/'}


def coverage(collider_paths):
    """{required collider: covered} from the monitored collider prim paths."""
    paths = [p.lower() for p in collider_paths]
    return {req: any(COLLIDER_PATTERNS[req] in p for p in paths) for req in REQUIRED_COLLIDERS}


class ContactLog:
    """CSV + health bookkeeping (pure). ``start`` only after a successful subscription."""

    def __init__(self, csv_path):
        self.csv_path = str(csv_path)
        self.health_path = self.csv_path + '.health.json'
        self.health = {'schema': HEALTH_SCHEMA, 'status': 'unavailable', 'subscribed': False,
                       'subscription_api': None, 'monitored_bodies': [], 'monitored_colliders': [],
                       'coverage': {}, 'callbacks': 0, 'callback_errors': 0, 'last_error': None,
                       'filtered_reports': 0, 'rows': 0, 'start_sim_s': None, 'end_sim_s': None,
                       'csv_sha256': None}
        self._fh = None
        self._w = None

    @property
    def rows(self):
        return self.health['rows']

    def _write_health(self):
        tmp = self.health_path + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(self.health, f, indent=1)
        os.replace(tmp, self.health_path)

    def unavailable(self, why):
        self.health.update(status='unavailable', last_error=str(why))
        self._write_health()

    def start(self, api, bodies, colliders, sim_time_s):
        self._fh = open(self.csv_path, 'w', newline='')
        self._w = csv.writer(self._fh)
        self._w.writerow(FIELDS)
        self._fh.flush()
        self.health.update(status='recording', subscribed=True, subscription_api=api,
                           monitored_bodies=sorted(bodies), monitored_colliders=sorted(colliders),
                           coverage=coverage(colliders), start_sim_s=float(sim_time_s))
        self._write_health()

    def callback(self, rows, filtered, sim_time_s):
        self.health['callbacks'] += 1
        self.health['filtered_reports'] += int(filtered)
        self.health['end_sim_s'] = float(sim_time_s)
        for r in rows:
            n, p = r.normal or (None,) * 3, r.position or (None,) * 3
            self._w.writerow([f'{r.sim_time_s:.4f}', r.category, r.robot_path, r.other_path,
                              '' if r.max_impulse_ns is None else f'{r.max_impulse_ns:.6g}', *n, *p])
            self.health['rows'] += 1
        if rows:
            self._fh.flush()

    HEARTBEAT_S = 2.0

    def heartbeat(self, sim_time_s):
        """Every HEARTBEAT_S of simulated time while recording: flush the CSV and rewrite the health file
        (status stays 'recording') with heartbeat_sim_s, the rows written so far and their SHA-256. A run whose
        shutdown never reaches finish() (room_dev_005 a03, PC01 a02) then still documents how far the
        recording demonstrably covered; the evaluator decides whether that covers the evaluated interval."""
        if self._fh is None or self.health.get('status') != 'recording':
            return False
        last = self.health.get('heartbeat_sim_s')
        if last is not None and sim_time_s - last < self.HEARTBEAT_S:
            return False
        self._fh.flush()
        self.health['heartbeat_sim_s'] = float(sim_time_s)
        self.health['heartbeat_rows'] = self.health['rows']
        self.health['heartbeat_csv_sha256'] = hashlib.sha256(open(self.csv_path, 'rb').read()).hexdigest()
        self._write_health()
        return True

    def error(self, exc):
        self.health['callback_errors'] += 1
        self.health['last_error'] = str(exc)

    def finish(self, sim_time_s):
        if self._fh is None:
            return
        self._fh.close()
        self._fh = None
        self.health['end_sim_s'] = float(sim_time_s)
        self.health['csv_sha256'] = hashlib.sha256(open(self.csv_path, 'rb').read()).hexdigest()
        self.health['status'] = 'complete'
        self._write_health()


class ContactRecorder:  # pragma: no cover - needs Isaac Sim (Kit); validated by tools/isaac/validate_contact_recording.py
    def __init__(self, stage, timeline, out_csv, robot_root='/ridgeback'):
        self.stage, self.timeline, self.robot_root = stage, timeline, robot_root
        self.log = ContactLog(out_csv)
        self._subscription = None

    @property
    def csv(self):
        return self.log

    def attach(self):
        try:
            from pxr import PhysxSchema, Usd, UsdPhysics, PhysicsSchemaTools
            import omni.physx
            interface = omni.physx.get_physx_simulation_interface()
            name = next((n for n in ('subscribe_physics_contact_report_events', 'subscribe_contact_report_events')
                         if getattr(interface, n, None)), None)
            if name is None:
                self.log.unavailable('no contact-report subscription API in this Isaac build')
                return False
            root = self.stage.GetPrimAtPath(self.robot_root)
            bodies, colliders = [], []
            for prim in Usd.PrimRange(root):
                if prim.HasAPI(UsdPhysics.RigidBodyAPI) or prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                    api = PhysxSchema.PhysxContactReportAPI.Apply(prim)
                    api.CreateThresholdAttr().Set(0.0)
                    bodies.append(str(prim.GetPath()))
                if prim.HasAPI(UsdPhysics.CollisionAPI):
                    colliders.append(str(prim.GetPath()))
            if not bodies:
                self.log.unavailable(f'no rigid bodies under {self.robot_root}')
                return False

            def path_of(identifier):
                if not identifier:
                    return ''
                try:
                    return str(PhysicsSchemaTools.intToSdfPath(identifier))
                except Exception:
                    return ''

            def on_contact(*args):
                try:
                    now = self.timeline.get_current_time()
                    rows, filtered = contact_rows(args[0], args[1] if len(args) > 1 else [], now,
                                                  path_of, self.robot_root)
                    self.log.callback(rows, filtered, now)
                except Exception as exc:          # never take the simulation down; recorded in health
                    self.log.error(exc)

            self._subscription = getattr(interface, name)(on_contact)
            self.log.start(name, bodies, colliders, self.timeline.get_current_time())
            print(f'contact recorder: {len(bodies)} bodies, {len(colliders)} colliders, '
                  f'coverage {self.log.health["coverage"]}', flush=True)
            return True
        except Exception as exc:
            self.log.unavailable(f'attach failed: {exc}')
            return False

    def heartbeat(self, sim_time_s):
        try:
            return self.log.heartbeat(sim_time_s)
        except Exception as exc:          # never stop the simulation for the bookkeeping
            self.log.error(exc)
            return False

    def detach(self):
        self._subscription = None
        self.log.finish(self.timeline.get_current_time())
