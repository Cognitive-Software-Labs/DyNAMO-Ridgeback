#!/usr/bin/env python3
"""Controlled validation of the evaluation contact recorder (PREPARED; run only when simulation runs
are authorized). No repository asset is modified; everything lives on an in-memory stage.

Known contacts: two dynamic 0.10 m cubes are dropped from 0.30 m onto the robot's deck/basket region:
  /World/contact_probe  -> must give >= 1 'robot_object' row
  /World/G1_probe       -> must give >= 1 'robot_g1' row (name contains 'g1', as G1 prims do)
Negative control: /World/control_probe is dropped 1.5 m beside the robot -> must give no row, and no
row may name the ground plane. The robot is the production USD referenced at /ridgeback, as in
isaac_runner.py. Pass = all three conditions; the CSV and a JSON verdict are written to OUT_DIR.

    OMNI_KIT_ACCEPT_EULA=YES isaac_venv/bin/python3 tools/isaac/validate_contact_recording.py OUT_DIR \
        [--robot-usd PATH] [--seconds 3.0] [--physics-hz 120]
"""
import argparse
import csv
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'src/ridgeback_autonomy_isaac/sim/isaac'))


def _f(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return float('nan')


def verdict(rows, health=None, failed_health=None):
    """Pure pass/fail over the recorded rows and health (unit-tested)."""
    others = [r['other_path'] for r in rows]
    h = health or {}
    checks = {
        'health_complete': h.get('status') == 'complete' and bool(h.get('subscribed')),
        'coverage_complete': bool(h.get('coverage')) and all(h['coverage'].values()),
        'no_callback_errors': h.get('callback_errors') == 0,
        'row_count_matches': h.get('rows') == len(rows),
        'failed_recorder_reports_unavailable': (failed_health is None
                                                or failed_health.get('status') == 'unavailable'),
        'contact_probe_recorded': any(r['category'] == 'robot_object' and r['other_path'].startswith('/World/contact_probe')
                                      for r in rows),
        'g1_probe_recorded_as_g1': any(r['category'] == 'robot_g1' and r['other_path'].startswith('/World/G1_probe')
                                       for r in rows),
        'control_probe_absent': not any(o.startswith('/World/control_probe') for o in others),
        # basket F (post-meeting): a cube thrown at the fixed support box's rear face is recorded there. The
        # robot path is the rigid BODY (chassis_link: every basket box is a collider of it), so the support is
        # identified by the contact position: on its rear face (x <= -0.465) between the deck and the basket
        # floor plate (base frame z 0.29-0.61). (Attempt 1 wrongly matched 'basket_support' in the body path.)
        'support_probe_recorded_on_support': any(r['other_path'].startswith('/World/support_probe')
                                                 and _f(r.get('position_x')) <= -0.465
                                                 and 0.29 <= _f(r.get('position_z')) <= 0.61 for r in rows),
        'heartbeat_written': h.get('heartbeat_sim_s') is not None,
        'no_ground_rows': not any('ground' in o.lower() for o in others),
    }
    return all(checks.values()), checks


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--robot-usd', default=str(REPO / 'src/ridgeback_autonomy_isaac/sim/isaac/usd/robots/ridgeback_r100/ridgeback_r100.usda'))
    ap.add_argument('--seconds', type=float, default=3.0)
    ap.add_argument('--physics-hz', type=float, default=120.0)
    args = ap.parse_args()
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    import omni.timeline
    import omni.usd
    from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
    from contact_recorder import ContactRecorder

    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.Scene.Define(stage, '/World/physicsScene')
    ground = UsdGeom.Cube.Define(stage, '/World/defaultGroundPlane')
    ground.CreateSizeAttr(1.0)
    UsdGeom.XformCommonAPI(ground).SetScale(Gf.Vec3f(20.0, 20.0, 0.02))
    UsdGeom.XformCommonAPI(ground).SetTranslate(Gf.Vec3d(0.0, 0.0, -0.01))
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    robot = stage.DefinePrim('/ridgeback', 'Xform')
    robot.GetReferences().AddReference(args.robot_usd)

    def cube(path, xyz, velocity=None):
        c = UsdGeom.Cube.Define(stage, path)
        c.CreateSizeAttr(0.10)
        UsdGeom.XformCommonAPI(c).SetTranslate(Gf.Vec3d(*xyz))
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        body = UsdPhysics.RigidBodyAPI.Apply(c.GetPrim())
        if velocity is not None:
            body.CreateVelocityAttr(Gf.Vec3f(*velocity))
        UsdPhysics.MassAPI.Apply(c.GetPrim()).CreateMassAttr(0.5)
        PhysxSchema.PhysxContactReportAPI.Apply(c.GetPrim()).CreateThresholdAttr().Set(0.0)

    cube('/World/contact_probe', (0.10, 0.10, 0.70))     # onto the deck
    cube('/World/G1_probe', (-0.30, 0.0, 1.00))          # into the basket
    cube('/World/control_probe', (0.0, 1.50, 0.30))      # beside the robot: must not touch it
    cube('/World/support_probe', (-0.75, 0.0, 0.45), velocity=(1.5, 0.0, 0.0))   # into the support's rear face

    timeline = omni.timeline.get_timeline_interface()
    recorder = ContactRecorder(stage, timeline, out / 'isaac_contacts.csv', '/ridgeback')
    attached = recorder.attach()
    # Negative control: a recorder on a root without bodies must report unavailable and write no CSV.
    failing = ContactRecorder(stage, timeline, out / 'failing_contacts.csv', '/no_such_robot')
    failing_attached = failing.attach()
    timeline.set_end_time(1.0e9); timeline.set_looping(False); timeline.play()
    steps = int(args.seconds * args.physics_hz)
    for _ in range(max(steps, 60)):
        app.update()
        recorder.heartbeat(timeline.get_current_time())
    recorder.detach()
    timeline.stop()
    rows = list(csv.DictReader(open(out / 'isaac_contacts.csv')))
    health = json.load(open(str(out / 'isaac_contacts.csv') + '.health.json'))
    failed_health = json.load(open(str(out / 'failing_contacts.csv') + '.health.json'))
    ok, checks = verdict(rows, health, failed_health)
    checks['failing_recorder_not_attached'] = (not failing_attached
                                               and not (out / 'failing_contacts.csv').exists())
    ok = ok and checks['failing_recorder_not_attached']
    result = {'pass': bool(ok and attached), 'subscription': attached, 'checks': checks, 'rows': len(rows),
              'robot_usd': args.robot_usd}
    (out / 'contact_validation.json').write_text(json.dumps(result, indent=1))
    print(json.dumps(result, indent=1), flush=True)
    app.close()
    return 0 if result['pass'] else 1


if __name__ == '__main__':
    sys.exit(main())
