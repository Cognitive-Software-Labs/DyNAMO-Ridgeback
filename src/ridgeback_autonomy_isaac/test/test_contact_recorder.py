"""Contact recording for the evaluation: classification, CSV and health bookkeeping (no Isaac Sim)."""
import csv
import json
from types import SimpleNamespace as NS

from contact_recorder import ContactLog, classify, contact_rows, coverage

V = lambda x, y, z: NS(x=x, y=y, z=z)
PATHS = {1: '/ridgeback/base_link', 2: '/World/G1_benchmark/pelvis', 3: '/World/worktable/top',
         4: '/World/defaultGroundPlane/collision', 5: '/ridgeback/front_left_wheel'}
COLLIDERS = ['/ridgeback/base_link/basket_floor', '/ridgeback/base_link/basket_front_wall',
             '/ridgeback/base_link/basket_rear_wall', '/ridgeback/base_link/basket_left_wall',
             '/ridgeback/base_link/basket_right_wall',
             '/ridgeback/Geometry/base_link/chassis_link/vendor_chassis/base_link/collisions/mesh_0',
             '/ridgeback/base_link/basket_support']


def header(a, b, offset=0, count=1):
    return NS(actor0=a, actor1=b, collider0=0, collider1=0, contact_data_offset=offset, num_contact_data=count)


def datum(impulse):
    return NS(impulse=V(impulse, 0.0, 0.0), normal=V(1.0, 0.0, 0.0), position=V(0.5, 0.0, 0.3))


def test_robot_g1_and_robot_object_are_recorded_ground_and_internal_are_not():
    assert classify(['/ridgeback/base_link', '/World/G1_benchmark/pelvis'])[0] == 'robot_g1'
    assert classify(['/ridgeback/base_link', '/World/worktable/top'])[0] == 'robot_object'
    assert classify(['/ridgeback/front_left_wheel', '/World/defaultGroundPlane/collision']) is None
    assert classify(['/ridgeback/base_link', '/ridgeback/basket']) is None
    assert classify(['/World/G1_benchmark/pelvis', '/World/worktable/top']) is None


def test_rows_keep_the_largest_impulse_and_count_filtered_reports():
    rows, filtered = contact_rows([header(1, 2, 0, 2), header(5, 4, 2, 1), header(1, 3, 3, 1)],
                                  [datum(0.2), datum(0.9), datum(5.0), datum(0.1)], 12.5, PATHS.get)
    assert [(r.category, r.other_path) for r in rows] == [
        ('robot_g1', '/World/G1_benchmark/pelvis'), ('robot_object', '/World/worktable/top')]
    assert rows[0].max_impulse_ns == 0.9 and rows[0].sim_time_s == 12.5 and filtered == 1


def test_coverage_requires_every_basket_box_and_the_chassis():
    assert all(coverage(COLLIDERS).values())
    assert not coverage(COLLIDERS[1:])['basket_floor']
    # every collider's parent is chassis_link: that alone must not count as chassis coverage
    assert not coverage(['/ridgeback/Geometry/base_link/chassis_link/camera_mast'])['chassis']


def test_a_complete_recording_has_health_rows_and_checksum(tmp_path):
    log = ContactLog(tmp_path / 'c.csv')
    log.start('subscribe_contact_report_events', ['/ridgeback/base_link'], COLLIDERS, 1.0)
    assert json.load(open(log.health_path))['status'] == 'recording'       # a crash leaves this
    log.callback(contact_rows([header(1, 2)], [datum(0.3)], 2.0, PATHS.get)[0], 3, 2.0)
    assert len(list(csv.DictReader(open(tmp_path / 'c.csv')))) == 1       # flushed before finish
    log.finish(9.0)
    h = json.load(open(log.health_path))
    assert h['status'] == 'complete' and h['rows'] == 1 and h['filtered_reports'] == 3
    assert h['start_sim_s'] == 1.0 and h['end_sim_s'] == 9.0 and len(h['csv_sha256']) == 64


def test_an_attach_failure_writes_unavailable_health_and_no_csv(tmp_path):
    log = ContactLog(tmp_path / 'c.csv')
    log.unavailable('no rigid bodies')
    assert json.load(open(log.health_path))['status'] == 'unavailable'
    assert not (tmp_path / 'c.csv').exists()


def test_the_prepared_isaac_validation_verdict():
    import importlib.util
    from pathlib import Path
    spec = importlib.util.spec_from_file_location(
        'vcr', Path(__file__).resolve().parents[3] / 'tools/isaac/validate_contact_recording.py')
    vcr = importlib.util.module_from_spec(spec); spec.loader.exec_module(vcr)
    good = [{'category': 'robot_object', 'other_path': '/World/contact_probe'},
            {'category': 'robot_g1', 'other_path': '/World/G1_probe'},
            {'category': 'robot_object', 'other_path': '/World/support_probe',
             'robot_path': '/ridgeback/Geometry/base_link/chassis_link', 'position_x': '-0.4701', 'position_z': '0.36'}]
    health = {'status': 'complete', 'subscribed': True, 'coverage': coverage(COLLIDERS),
              'callback_errors': 0, 'rows': 3, 'heartbeat_sim_s': 2.0}
    assert not vcr.verdict(good[:2], dict(health, rows=2), {'status': 'unavailable'})[0]   # support not hit
    assert vcr.verdict(good, health, {'status': 'unavailable'})[0]
    assert not vcr.verdict(good + [{'category': 'robot_object', 'other_path': '/World/control_probe'}],
                           dict(health, rows=4))[0]
    assert not vcr.verdict(good[:1], dict(health, rows=1))[0]
    assert not vcr.verdict(good, dict(health, status='recording'))[0]
    assert not vcr.verdict(good, dict(health, callback_errors=1))[0]


def test_the_heartbeat_documents_coverage_without_a_clean_detach(tmp_path):
    log = ContactLog(tmp_path / 'c.csv')
    log.start('subscribe_contact_report_events', ['/ridgeback/base_link'], COLLIDERS, 1.0)
    assert log.heartbeat(1.5)                                   # first heartbeat
    assert not log.heartbeat(2.5)                               # < 2 s of simulated time later
    log.callback(contact_rows([header(1, 2)], [datum(0.3)], 3.0, PATHS.get)[0], 5, 3.0)
    assert log.heartbeat(4.0)
    h = json.load(open(log.health_path))
    assert h['status'] == 'recording' and h['heartbeat_sim_s'] == 4.0 and h['heartbeat_rows'] == 1
    assert len(h['heartbeat_csv_sha256']) == 64
    log.finish(9.0)
    assert not log.heartbeat(20.0) and json.load(open(log.health_path))['status'] == 'complete'
