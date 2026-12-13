"""Parking launch contracts and scene failures, without running physics or navigation."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import math

import pytest
import yaml

from launch.actions import DeclareLaunchArgument, EmitEvent
from launch import LaunchContext
from simulation_interfaces.msg import Result
from simulation_interfaces.srv import SpawnEntity

from ridgeback_autonomy.mission.simulation_config import demo_worlds, simulation_setup_path
from ridgeback_autonomy.mission.simulation_startup import (
    NAV2_NODES, DEMO_G1, DEMO_TABLE, SimulationStartup, demo_specs, missing_readiness, spawn_demo_scene,
    check_demo_entities,
)
from test_scene_control import FakeClock, FakeSimulator, FakeServiceClient, _failed
from test_mission_manager import manager_factory  # noqa: F401
from ridgeback_autonomy.benchmarking.scene_control import SceneControlClient, SceneControlError


ROOT = Path(__file__).resolve().parents[3]


def launch_module():
    spec = importlib.util.spec_from_file_location('parking_launch',
        ROOT / 'src/ridgeback_autonomy/launch/ridgeback_mission.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def defaults(**overrides):
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in launch_module().generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context


@pytest.mark.parametrize('backend,world,odom', [
    ('gz', 'depot', 'platform/odom/filtered'),
    ('isaac', 'initial_test_world', 'platform/odom'),
])
def test_backend_defaults_and_explicit_odometry_override(backend, world, odom):
    context = defaults(backend=backend)
    assert context.launch_configurations['world'] == world
    assert context.launch_configurations['odometry_topic'] == odom
    assert defaults(backend=backend, odometry_topic='test/odom').launch_configurations['odometry_topic'] == 'test/odom'
    assert context.launch_configurations['parking_navigation_enabled'] == 'false'


@pytest.mark.parametrize('backend', ['gz', 'isaac'])
def test_demo_loads_the_hospital_ward_by_default(backend):
    context = defaults(backend=backend, demo_scene_enabled='true')
    assert context.launch_configurations['world'] == 'parking_demo'


def test_the_warehouse_stays_an_explicit_gazebo_demo_world():
    assert defaults(backend='gz', demo_scene_enabled='true',
                    world='depot').launch_configurations['world'] == 'depot'
    assert demo_worlds('gz') == ('parking_demo', 'depot', 'robocup_hcc_arena')
    assert demo_worlds('isaac') == ('parking_demo', 'parking_demo_s2', 'parking_room')   # + post-meeting room


@pytest.mark.parametrize('backend', ['gz', 'isaac'])
def test_default_robot_config_is_the_checkout_independent_of_cwd(backend, monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    selected = simulation_setup_path(str(ROOT/'install/ridgeback_autonomy/share/ridgeback_autonomy'),
                                    '', backend=backend, namespace='r100_0001')
    assert selected == str(ROOT / 'clearpath') + '/'


def test_isaac_refuses_sensor_rig_different_from_committed_usd(tmp_path):
    config = yaml.safe_load((ROOT/'clearpath/robot.yaml').read_text())
    config['sensors']['camera'][0]['xyz'][2] += 0.125
    (tmp_path/'robot.yaml').write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match='simulator sensor rig'):
        simulation_setup_path(str(ROOT), str(tmp_path), backend='isaac', namespace='r100_0001')


def test_namespace_mismatch_is_refused():
    with pytest.raises(ValueError, match='namespace differs'):
        simulation_setup_path(str(ROOT), '', backend='gz', namespace='other_robot')


def test_demo_only_accepts_known_world_and_stationary_plan_mode():
    module = launch_module()
    with pytest.raises(ValueError, match='other worlds may already contain'):
        module._configure_simulation(defaults(backend='isaac', demo_scene_enabled='true',
            mission_management_enabled='true', world='initial_test_world'))
    with pytest.raises(ValueError, match='demo_plan_only requires'):
        module._configure_simulation(defaults(demo_scene_enabled='true',
            mission_management_enabled='true', demo_plan_only='true', exploration_enabled='true'))


def ready_inputs():
    samples = dict.fromkeys(('clock','front_scan','rear_scan','odometry','detections','measurements'), 10.)
    lifecycle = {name: (3, 10.) for name in NAV2_NODES}
    return samples, lifecycle, ({'paused': True}, 10.)


def test_delayed_readiness_needs_received_data_clock_and_active_collision_monitor():
    samples, lifecycle, guard = ready_inputs()
    assert missing_readiness(10., samples, True, lifecycle, guard, hold_explorer=True) == []
    assert 'advancing /clock' in missing_readiness(10., samples, False, lifecycle, guard, hold_explorer=True)
    lifecycle['collision_monitor'] = (2, 10.)
    assert 'collision_monitor active' in missing_readiness(10., samples, True, lifecycle, guard, hold_explorer=True)
    assert 'fresh rear_scan' in missing_readiness(13., samples, True, lifecycle, guard, hold_explorer=True)
    with pytest.raises(RuntimeError, match='not initially paused'):
        missing_readiness(10., samples, True, lifecycle, ({'paused':False},10.), hold_explorer=True)


def test_stationary_stub_is_latched_and_real_guard_requires_fresh_status():
    samples, lifecycle, _ = ready_inputs()
    guard = ({'ownership_mode': 'stationary_mock', 'paused': False}, 0.)
    assert missing_readiness(10., samples, True, lifecycle, guard, hold_explorer=False) == []
    assert 'fresh mission/status' in missing_readiness(
        10., samples, True, lifecycle, ({'paused': True},0.), hold_explorer=True)


def test_repeated_odometry_stamp_does_not_refresh_startup_evidence(monkeypatch):
    from nav_msgs.msg import Odometry
    monkeypatch.setattr('ridgeback_autonomy.mission.simulation_startup.time.monotonic', lambda: 5.)
    node = SimpleNamespace(sample_stamps={}, samples={}, clock_ns=1_100_000_000)
    msg = Odometry()
    msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
    msg.header.stamp.sec = 1
    SimulationStartup.on_sample(node, 'odometry', msg)
    assert not node.samples
    msg.header.stamp.nanosec = 10_000_000
    SimulationStartup.on_sample(node, 'odometry', msg)
    assert node.samples['odometry'] == 5.
    monkeypatch.setattr('ridgeback_autonomy.mission.simulation_startup.time.monotonic', lambda: 10.)
    SimulationStartup.on_sample(node, 'odometry', msg)
    assert node.samples['odometry'] == 5.


def test_exploration_release_precedes_detection_admission():
    events = []
    class Service:
        def __init__(self, name): self.name = name
        def service_is_ready(self): return True
    def wait(missing): assert missing() == []
    def call(client, request):
        events.append(client.name)
        return SimpleNamespace(success=True, message='ready')
    node = SimpleNamespace(
        managers=lambda: ['mission_manager_node'],
        mission={'startup_paused': True, 'start_pose_saved': True, 'target_committed': False},
        guard=({'healthy': True}, 0.), args=SimpleNamespace(demo=True, hold_explorer=True),
        resume=Service('resume'), start_mission=Service('admit'), wait=wait, call=call,
        get_logger=lambda: SimpleNamespace(info=lambda message: None))
    SimulationStartup.release(node)
    assert events == ['resume', 'admit']


def test_existing_or_duplicate_manager_is_refused_before_any_scene_mutation():
    node = SimpleNamespace(managers=lambda: ['mission_manager_node'])
    with pytest.raises(RuntimeError, match='refusing a second manager'):
        SimulationStartup.prepare(node)
    node = SimpleNamespace(managers=lambda: ['mission_manager_node']*2,
        wait=lambda missing: missing(), mission=None)
    with pytest.raises(RuntimeError, match='exactly one required'):
        SimulationStartup.release(node)


def scene():
    clock = FakeClock()
    simulator = FakeSimulator(clock)
    clients = {name: FakeServiceClient(simulator, name) for name in simulator.available}
    return simulator, SceneControlClient(clients, lambda dt: clock.advance(dt), clock=clock,
                                         ready_timeout_sec=.1, retry_sleep_sec=.01)


def specs(backend='gz', world=None):
    return demo_specs(backend, world=world, share=lambda package: str(ROOT/'src'/package))


def test_real_asset_catalogs_supply_the_two_models_and_world_floor_heights():
    # The ward's floor slab tops out at 0.05 m in both simulators; the warehouse floor is 0.
    for backend, world, floor in [('gz', None, .05), ('isaac', None, .05), ('gz', 'depot', 0.)]:
        g1, table = specs(backend, world)
        assert (g1.name, table.name) == (DEMO_G1, DEMO_TABLE)
        assert g1.z == table.z == floor
        assert Path(g1.uri).is_file() and Path(table.uri).is_file()
        # G1 faces its worktable 0.75 m ahead.
        ahead = (table.x - g1.x) * math.cos(g1.yaw) + (table.y - g1.y) * math.sin(g1.yaw)
        assert ahead == pytest.approx(0.75)


def test_every_scenario_spawns_catalog_assets_in_both_simulators():
    from ridgeback_autonomy.mission.simulation_startup import load_scenarios
    names = load_scenarios(share=lambda package: str(ROOT/'src'/package))['scenarios']
    # Validation stage 2026-12-10: the development pilot scenes (dev_*) are additions; they spawn
    # through the same checks below.
    # Post-meeting 2026-12-10: the generated single-room scenes (room_*) are additions too.
    assert {n for n in names if not n.startswith(('dev_', 'room_'))} == {'standard', 'right_blocked', 'left_blocked', 'both_sides_blocked',
                          'restricted', 'no_feasible', 'heading_90', 'heading_away',
                          'open_space', 'standard_table_clear', 'wall_adjacent_a', 'wall_adjacent_b',
                          'right_blocked_clutter'}
    for backend, world in (('gz', 'parking_demo'), ('gz', 'depot'), ('isaac', 'parking_demo'),
                           ('isaac', 'parking_demo_s2'), ('isaac', 'parking_room')):
        for name in names:
            if backend not in names[name].get('backends', ('gz', 'isaac')):
                with pytest.raises(ValueError, match='does not fit'):
                    demo_specs(backend, name, world, share=lambda package: str(ROOT/'src'/package))
                continue
            if world not in names[name].get('worlds', (world,)):
                with pytest.raises(ValueError, match='is defined for world'):
                    demo_specs(backend, name, world, share=lambda package: str(ROOT/'src'/package))
                continue
            spawned = demo_specs(backend, name, world, share=lambda package: str(ROOT/'src'/package))
            assert spawned[0].name == DEMO_G1
            assert all(Path(s.uri).is_file() for s in spawned)
            assert len({s.name for s in spawned}) == len(spawned)
            check_demo_entities([])          # names are owned, never pre-existing


@pytest.mark.parametrize('backend,world', [('gz', None), ('isaac', None), ('gz', 'depot')])
def test_g1_works_out_of_sight_of_the_robot_start(backend, world):
    # The robot spawns at the origin facing +x with a 79.6 deg colour camera: the
    # workstation lies outside that view and several metres away, so G1 must be found.
    g1 = specs(backend, world)[0]
    assert math.hypot(g1.x, g1.y) > 4.0
    assert abs(math.degrees(math.atan2(g1.y, g1.x))) > 40.0


def test_scenarios_share_one_layout_around_g1_in_both_worlds():
    def relative(backend, name, world=None):
        spawned = demo_specs(backend, name, world, share=lambda package: str(ROOT/'src'/package))
        g1 = spawned[0]
        heading = math.atan2(spawned[1].y - g1.y, spawned[1].x - g1.x)   # toward the worktable
        return [(round((s.x - g1.x) * math.cos(heading) + (s.y - g1.y) * math.sin(heading), 3),
                 round(-(s.x - g1.x) * math.sin(heading) + (s.y - g1.y) * math.cos(heading), 3))
                for s in spawned]
    for name in ('standard', 'right_blocked', 'no_feasible', 'restricted'):
        assert relative('gz', name) == relative('isaac', name) == relative('gz', name, 'depot')


def test_both_simulators_place_the_hospital_scene_identically():
    for name in ('standard', 'no_feasible', 'restricted'):
        gz, isaac = specs_for('gz', name), specs_for('isaac', name)
        assert [(s.name, s.x, s.y, s.z, s.yaw) for s in gz] == [(s.name, s.x, s.y, s.z, s.yaw) for s in isaac]


def specs_for(backend, name, world=None):
    return demo_specs(backend, name, world, share=lambda package: str(ROOT/'src'/package))


def test_a_world_the_backend_does_not_load_is_refused():
    with pytest.raises(ValueError, match='supports world'):
        specs('isaac', 'depot')
    with pytest.raises(ValueError, match='supports world'):
        specs('gz', 'initial_test_world')


def test_g1_turns_relative_to_its_worktable():
    def turn(name):
        g1, table = demo_specs('gz', name, share=lambda package: str(ROOT/'src'/package))[:2]
        bearing = math.atan2(table.y - g1.y, table.x - g1.x)
        return round(math.degrees(math.remainder(g1.yaw - bearing, 2 * math.pi)))
    assert (turn('standard'), turn('heading_90'), abs(turn('heading_away'))) == (0, 90, 180)


def test_an_unknown_scenario_is_refused():
    with pytest.raises(ValueError, match='unknown demo scenario'):
        demo_specs('gz', 'nowhere', share=lambda package: str(ROOT/'src'/package))


def test_successful_spawns_are_verified_in_order_and_never_renamed():
    simulator, client = scene()
    spawned = []
    spawn_demo_scene(client, specs(), simulator.entities, spawned)
    assert spawned == [DEMO_G1, DEMO_TABLE]
    calls = [name for name, _ in simulator.calls]
    first, second = [i for i,name in enumerate(calls) if name == 'spawn_entity']
    assert 'get_entities_states' in calls[first+1:second]
    assert all(not r.allow_renaming for r in simulator.calls_to('spawn_entity'))


@pytest.mark.parametrize('failed_entity', [DEMO_G1, DEMO_TABLE])
def test_spawn_failure_is_reported_and_only_owned_entities_are_rolled_back(failed_entity):
    simulator, client = scene()
    def fail_table(request):
        if request.name == failed_entity:
            return _failed(SpawnEntity.Response(), Result.RESULT_OPERATION_FAILED, 'spawn failed')
        return simulator.spawn_entity(request)
    simulator.overrides['spawn_entity'] = fail_table
    spawned = []
    with pytest.raises(SceneControlError, match='spawn failed'):
        spawn_demo_scene(client, specs(), simulator.entities, spawned)
    assert spawned == ([DEMO_G1] if failed_entity == DEMO_TABLE else [])
    assert not client.rollback(spawned)
    assert DEMO_G1 not in simulator.entities
    assert 'r100_0001/robot' in simulator.entities


@pytest.mark.parametrize('name', [DEMO_G1, 'g1_stationary_eval', 'default_g1_far_right_room', DEMO_TABLE])
def test_duplicate_target_prevents_any_spawn_or_deletion(name):
    simulator, client = scene()
    simulator.entities[name] = (0.,0.,0.,0.)
    with pytest.raises(RuntimeError, match='existing G1/table'):
        spawn_demo_scene(client, specs(), simulator.entities, [])
    assert simulator.calls == []


def test_gate_failure_shuts_down_without_starting_a_manager():
    module = launch_module()
    context = LaunchContext()
    sentinel = object()
    failed = module._after_gate(SimpleNamespace(returncode=1), context, [sentinel])
    assert sentinel not in failed and any(isinstance(action, EmitEvent) for action in failed)
    assert module._after_gate(SimpleNamespace(returncode=0), context, [sentinel]) == [sentinel]


def test_readiness_deadline_reports_unmet_condition_without_starting_anything(monkeypatch):
    monkeypatch.setattr('ridgeback_autonomy.mission.simulation_startup.rclpy.ok', lambda: True)
    node = SimpleNamespace(remaining=lambda: 0.,
        get_logger=lambda: SimpleNamespace(info=lambda text: None))
    with pytest.raises(RuntimeError, match='startup deadline expired; missing: test prerequisite'):
        SimulationStartup.wait(node, lambda: ['test prerequisite'])


def test_one_manager_and_two_success_gates_and_odometry_is_passed():
    module = launch_module()
    context = defaults(mission_management_enabled='true')
    nodes = module._startup_nodes(context)
    assert len(nodes) == 3
    text = (ROOT/'src/ridgeback_autonomy/launch/ridgeback_mission.launch.py').read_text()
    assert text.count("executable='mission_manager_node.py'") == 1
    assert "'parking_navigation_enabled', 'odometry_topic'" in text
    assert defaults().launch_configurations['mission_management_enabled'] == 'false'


def test_demo_dds_profile_has_only_loopback_discovery():
    tree = ET.parse(ROOT/'src/ridgeback_autonomy/config/parking_demo_cyclonedds.xml')
    assert tree.find('.//{*}NetworkInterface').get('name') == 'lo'
    assert tree.find('.//{*}AllowMulticast').text == 'false'
    assert [p.get('Address') for p in tree.findall('.//{*}Peer')] == ['127.0.0.1']


def test_demo_manager_captures_start_but_cannot_commit_before_release(manager_factory):
    from rclpy.parameter import Parameter
    from std_srvs.srv import Trigger
    from test_mission_manager import start_search, confirm_target
    manager = manager_factory(overrides=[Parameter('startup_paused', value=True)])
    start_search(manager)
    assert manager.start_pose is not None
    confirm_target(manager)
    assert not manager.target_committed
    response = manager._start_mission(Trigger.Request(), Trigger.Response())
    assert response.success
    confirm_target(manager)
    assert manager.target_committed


def test_initial_planning_uses_clock_time_tf_without_accepting_future_data(manager_factory):
    from test_mission_manager import planning_manager, occupancy_map, PLAN_NOW_NS
    manager, _ = planning_manager(manager_factory)
    manager._on_map(occupancy_map())
    lookup = manager.tf_buffer.lookup_transform
    def clock_aligned(target, source, stamp):
        result = lookup(target, source, stamp)
        ns = stamp.nanoseconds or PLAN_NOW_NS + 100_000_000
        result.header.stamp.sec, result.header.stamp.nanosec = divmod(ns, 10**9)
        return result
    manager.tf_buffer.lookup_transform = clock_aligned
    manager.try_plan_parking(0., now_ns=PLAN_NOW_NS)
    assert manager.parking_plan is not None
    assert ('map', 'base_link', PLAN_NOW_NS) in manager.tf_buffer.calls


def test_the_ward_no_feasible_bed_leaves_a_passage_at_any_heading():
    # Between the bed behind G1 and the ward's corridor wall the robot must pass however
    # it is turned: its footprint is 1.05 m across its diagonal, and a 1.10 m strip
    # wedged it sideways on 2026-11-17. Collision boxes from parking_demo.sdf and the
    # asset catalog (the bed is 0.9 m deep).
    bed = next(s for s in specs_for('gz', 'no_feasible') if s.name.endswith('rear_bed'))
    world = ET.parse(ROOT / 'src/ridgeback_autonomy_gz/sim/worlds/parking_demo.sdf').getroot()
    wall = next(m for m in world.iter('model') if m.get('name') == 'south_seg_1')
    wall_x, wall_y = (float(v) for v in wall.findtext('pose').split()[:2])
    length, depth = (float(v) for v in wall.find('.//collision/geometry/box/size').text.split()[:2])
    assert wall_x - length / 2 < bed.x < wall_x + length / 2
    assert abs(math.cos(bed.yaw)) == pytest.approx(1.0, abs=1e-6)   # long side along the wall
    strip = (wall_y - depth / 2) - (bed.y + 0.45)
    assert strip >= 1.35, strip


def startup_world(monkeypatch, backend, world, backend_name):
    """The --world the parking startup gate receives after the backend include renamed
    ``world`` in the shared launch context (Gazebo's depot is Clearpath's warehouse)."""
    from types import SimpleNamespace
    module = launch_module()
    context = defaults(backend=backend, demo_scene_enabled='true', mission_management_enabled='true',
                       exploration_enabled='true', world=world)
    for action in module._configure_simulation(context):
        if type(action).__name__ == 'SetLaunchConfiguration':
            action.execute(context)
    context.launch_configurations['world'] = backend_name          # as the backend include does
    nodes = []
    monkeypatch.setattr(module, 'Node', lambda **kw: nodes.append(kw) or SimpleNamespace(**kw))
    monkeypatch.setattr(module, 'OnProcessExit', lambda **kw: kw)
    monkeypatch.setattr(module, 'RegisterEventHandler', lambda handler: handler)
    module._startup_nodes(context)
    gates = [n['arguments'] for n in nodes if n.get('executable') == 'parking_simulation_startup']
    assert len(gates) == 2                                          # prepare and release
    return {args[args.index('--world') + 1] for args in gates}


@pytest.mark.parametrize('backend,world,backend_name', [
    ('gz', 'depot', 'warehouse'),                                  # 2026-11-21: refused as warehouse
    ('gz', 'parking_demo', 'parking_demo'),
    ('isaac', 'parking_demo', 'parking_demo'),
])
def test_the_parking_startup_keeps_the_requested_world(monkeypatch, backend, world, backend_name):
    assert startup_world(monkeypatch, backend, world, backend_name) == {world}


@pytest.mark.parametrize('backend,world', [('gz', 'warehouse'), ('gz', 'robocup_hcc_arena_x'),
                                           ('isaac', 'depot')])
def test_unsupported_parking_worlds_are_still_refused(backend, world):
    with pytest.raises(ValueError, match='other worlds may already contain'):
        launch_module()._configure_simulation(defaults(
            backend=backend, demo_scene_enabled='true', mission_management_enabled='true', world=world))


def test_rviz_frames_the_requested_world_workstation(monkeypatch):
    module = launch_module()
    context = defaults(backend='gz', demo_scene_enabled='true', mission_management_enabled='true',
                       world='depot', exploration_rviz='true')
    for action in module._configure_simulation(context):
        if type(action).__name__ == 'SetLaunchConfiguration':
            action.execute(context)
    seen = []
    from ridgeback_autonomy.mission import parking_scenarios
    real = parking_scenarios.world_layout
    monkeypatch.setattr(parking_scenarios, 'world_layout',
                        lambda data, scenario, backend, world: seen.append(world) or real(data, scenario, backend, world))
    module._parking_rviz(context)
    assert seen == ['depot']


# The RoboCup HCC arena: a Gazebo parking world (2026-11-21), checked against its collision mesh.

ARENA = ROOT / 'src/ridgeback_autonomy_gz/sim/worlds'


def arena_triangles(band=(0.03, 1.6)):
    """The arena's collision triangles (and its closed exits) that reach the robot's height."""
    import re
    import struct
    import numpy as np
    raw = (ARENA / 'meshes/robocup_hcc_arena_collision.stl').read_bytes()
    count = struct.unpack('<I', raw[80:84])[0]
    rows = np.frombuffer(raw[84:84 + 50 * count], dtype=np.dtype(
        [('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v'].reshape(-1, 3, 3).astype(float)
    keep = (rows[:, :, 2].max(1) >= band[0]) & (rows[:, :, 2].min(1) <= band[1])
    tris = [t[:, :2] for t in rows[keep]]
    sdf = (ARENA / 'robocup_hcc_arena.sdf').read_text()
    for pose, size in re.findall(r'<model name="closed_exit_\d+">.*?<pose>([^<]+)</pose>.*?<size>([^<]+)</size>',
                                 sdf, re.S):
        x, y = map(float, pose.split()[:2])
        sx, sy = map(float, size.split()[:2])
        a, b, c, d = (x - sx / 2, y - sy / 2), (x + sx / 2, y - sy / 2), (x + sx / 2, y + sy / 2), (x - sx / 2, y + sy / 2)
        tris += [np.array([a, b, c]), np.array([a, c, d])]
    return tris


def touches(tris, points, radius):
    """Whether any triangle comes within ``radius`` of any point."""
    from matplotlib.path import Path as MPath
    import numpy as np
    pts = np.asarray(points, float)
    for t in tris:
        lo, hi = t.min(0) - radius, t.max(0) + radius
        near = pts[(pts[:, 0] >= lo[0]) & (pts[:, 0] <= hi[0]) & (pts[:, 1] >= lo[1]) & (pts[:, 1] <= hi[1])]
        if len(near) and (MPath(t).contains_points(near, radius=radius).any()
                          or MPath(t[::-1]).contains_points(near, radius=radius).any()):
            return True
    return False


def test_the_arena_standard_scene_stands_clear_of_the_arena():
    import math
    import numpy as np
    from ridgeback_autonomy.mission import parking_scenarios
    data = parking_scenarios.load(str(ROOT / 'src/ridgeback_autonomy/config/parking_scenarios.yaml'))
    layout = parking_scenarios.world_layout(data, 'standard', 'gz', 'robocup_hcc_arena')
    assert layout['workstation']['floor_z'] == 0.0          # the mesh's floor top, z 0.0-0.001
    tris = arena_triangles()
    g1 = layout['g1']
    assert not touches(tris, [(g1['x'], g1['y'])], 0.35)      # G1 and room around its feet
    table = next(o for o in layout['objects'] if o['asset'] == 'table')
    yaw = math.radians(table['yaw_deg'])
    u, v = np.mgrid[-0.6:0.61:0.05, -0.35:0.36:0.05]          # the 1.2 x 0.7 m top, in its frame
    pts = np.stack([table['x'] + u.ravel() * math.cos(yaw) - v.ravel() * math.sin(yaw),
                    table['y'] + u.ravel() * math.sin(yaw) + v.ravel() * math.cos(yaw)], 1)
    assert not touches(tris, pts, 0.10)
    assert not touches(tris, [(0.0, 0.0)], 0.6)              # the start: the robot can turn there
    assert touches(tris, [(g1['x'], g1['y'])], 4.5)           # sanity: the mesh is read


def test_the_arena_is_a_gazebo_parking_world_only():
    module = launch_module()
    module._configure_simulation(defaults(backend='gz', demo_scene_enabled='true',
        mission_management_enabled='true', world='robocup_hcc_arena'))
    with pytest.raises(ValueError, match='other worlds may already contain'):
        module._configure_simulation(defaults(backend='isaac', demo_scene_enabled='true',
            mission_management_enabled='true', world='robocup_hcc_arena'))
    assert (ARENA / 'robocup_hcc_arena.sdf').is_file()        # gazebo.launch's world search dir


@pytest.mark.parametrize('name,world,wall_x', [('wall_adjacent_a', 'parking_demo', 6.9),
                                               ('wall_adjacent_b', 'parking_demo_s2', 7.1)])
def test_wall_adjacent_g1_stands_0_52_m_from_the_room_divider_on_its_left(name, world, wall_x):
    from ridgeback_autonomy.mission import parking_scenarios as ps
    layout = ps.world_layout(ps.load(str(ROOT/'src/ridgeback_autonomy/config/parking_scenarios.yaml')),
                             name, 'isaac', world)
    g1 = layout['g1']
    yaw = math.radians(g1['yaw_deg'])
    left = (-math.sin(yaw), math.cos(yaw))
    assert abs(wall_x - g1['x']) == pytest.approx(0.52, abs=1e-6)
    assert (wall_x - g1['x']) * left[0] > 0           # the wall is on G1's left
    assert layout['objects'] == []
    other = 'parking_demo_s2' if world == 'parking_demo' else 'parking_demo'
    with pytest.raises(ValueError, match='is defined for world'):
        ps.world_layout(ps.load(str(ROOT/'src/ridgeback_autonomy/config/parking_scenarios.yaml')), name, 'isaac', other)


def test_evaluation_s2_and_s4_share_the_worktable_pose():
    from ridgeback_autonomy.mission import parking_scenarios as ps
    data = ps.load(str(ROOT/'src/ridgeback_autonomy/config/parking_scenarios.yaml'))
    table = lambda n: next(o for o in data['scenarios'][n]['objects'] if o['name'] == 'worktable')
    assert table('standard_table_clear') == table('right_blocked_clutter')
    assert table('standard_table_clear')['left'] == -0.15
