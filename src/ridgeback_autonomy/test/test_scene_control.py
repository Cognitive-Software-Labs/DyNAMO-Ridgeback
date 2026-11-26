"""Scene-control client against an in-memory standard-services provider."""

from __future__ import annotations

import ast
import math
from pathlib import Path
import re
import subprocess
import sys

import pytest
from simulation_interfaces.msg import EntityState, Result, SimulatorFeatures
from simulation_interfaces.srv import (
    DeleteEntity,
    GetEntities,
    GetEntitiesStates,
    GetSimulatorFeatures,
    SetEntityState,
    SpawnEntity,
)

from ridgeback_autonomy.benchmarking.scene_control import (
    BENCHMARK_ENTITY_PREFIX,
    CLOCK_TOPIC,
    ROLLBACK_INTERRUPT_BUDGET_SEC,
    POSE_TOLERANCE_M,
    ROLLBACK_INTERRUPT_CALL_SEC,
    SCENE_OPERATION_SERVICES,
    SERVICE_TYPES,
    SceneControlClient,
    SceneControlError,
    SceneControlFailure,
    SimulationClockObserver,
    SpawnSpec,
    create_scene_control_client,
    posix_ere_literal,
    scene_control_service_names,
)
from ridgeback_autonomy.benchmarking.simulation import (
    compute_ground_truth_instances,
)


ROBOT = 'r100_0001/robot'
WORLD_ENTITIES = ('calibration_floor', 'wall_north', 'wall_south', ROBOT)
REQUIRED_FEATURES = (
    SimulatorFeatures.SPAWNING,
    SimulatorFeatures.DELETING,
    SimulatorFeatures.ENTITY_STATE_GETTING,
)
PENDING = object()
COMMON_MODULES = (
    'asset_catalog.py', 'scene_control.py', 'background.py', 'background_session.py',
    'scene_state.py')
BENCHMARK_ROOT = Path(__file__).parents[1] / 'ridgeback_autonomy' / 'benchmarking'
SIMULATOR_PACKAGES = (
    'ridgeback_autonomy_gz',
    'ridgeback_autonomy_isaac',
    'ros_gz_sim',
    'ros_gz_bridge',
    'ros_gz_interfaces',
    'gz',
    'omni',
    'isaacsim',
    'pxr',
    'carb',
)


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now

    def advance(self, seconds: float) -> None:
        self.now += seconds


class TickingClock(FakeClock):
    def __call__(self) -> float:
        self.now += 1e-6
        return self.now


class FakeFuture:
    def __init__(self, response=None, error=None, pending=False) -> None:
        self._response = response
        self._error = error
        self._pending = pending
        self.cancelled = False

    def done(self) -> bool:
        return not self._pending or self.cancelled

    def result(self):
        return self._response

    def exception(self):
        return self._error

    def cancel(self) -> None:
        self.cancelled = True


class FakeServiceClient:
    def __init__(self, simulator: 'FakeSimulator', suffix: str) -> None:
        self.simulator = simulator
        self.suffix = suffix
        self.removed = []

    def wait_for_service(self, timeout_sec=None) -> bool:
        return self.suffix in self.simulator.available

    def service_is_ready(self) -> bool:
        return self.suffix in self.simulator.available

    def call_async(self, request) -> FakeFuture:
        outcome = self.simulator.handle(self.suffix, request)
        if outcome is PENDING:
            return FakeFuture(pending=True)
        if isinstance(outcome, BaseException):
            return FakeFuture(error=outcome)
        return FakeFuture(response=outcome)

    def remove_pending_request(self, future) -> None:
        self.removed.append(future)


def _ok(response):
    response.result.result = Result.RESULT_OK
    return response


def _failed(response, code: int, message: str):
    response.result.result = code
    response.result.error_message = message
    return response


class FakeSimulator:
    """Serves the six standard services from a name -> pose dictionary.

    Behaves like the qualified Gazebo server where the standard leaves room:
    deleting an absent entity is a generic failure, not NOT_FOUND, and a name
    filter must match the whole name. ``filter_match`` switches to providers
    that accept a match anywhere in the name.
    """

    def __init__(self, clock: FakeClock) -> None:
        self.clock = clock
        self.entities = {name: (0.0, 0.0, 0.0, 0.0) for name in WORLD_ENTITIES}
        self.features = list(REQUIRED_FEATURES)
        self.formats = ['sdf']
        self.available = set(SERVICE_TYPES)
        self.overrides = {}
        self.calls = []
        self.stamp = (72, 462_000_000)
        self.frame_id = 'world'
        self.hidden_states = {}
        self.lingering = {}
        self.filter_match = re.Pattern.fullmatch
        # Snapshots that still show an entity where it was before a state set.
        self.move_lag = 0
        self.pending_moves = {}

    def handle(self, suffix: str, request):
        self.calls.append((suffix, request))
        if suffix in self.overrides:
            return self.overrides[suffix](request)
        return getattr(self, suffix)(request)

    def calls_to(self, suffix: str) -> list:
        return [request for name, request in self.calls if name == suffix]

    def get_simulator_features(self, request):
        response = GetSimulatorFeatures.Response()
        response.features.features = self.features
        response.features.spawn_formats = self.formats
        return response

    def spawn_entity(self, request):
        response = SpawnEntity.Response()
        if request.name in self.entities:
            return _failed(response, SpawnEntity.Response.NAME_NOT_UNIQUE, 'name taken')
        self.commit_spawn(request)
        response.entity_name = request.name
        return _ok(response)

    def commit_spawn(self, request) -> None:
        pose = request.initial_pose.pose
        yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)
        self.entities[request.name] = (pose.position.x, pose.position.y, pose.position.z, yaw)

    def delete_entity(self, request):
        response = DeleteEntity.Response()
        if request.entity not in self.entities:
            return _failed(response, Result.RESULT_OPERATION_FAILED,
                           'Error while trying to remove entity')
        del self.entities[request.entity]
        return _ok(response)

    def get_entities(self, request):
        response = GetEntities.Response()
        pattern = re.compile(request.filters.filter)
        names = [*self.entities, *(name for name, polls in self.lingering.items() if polls)]
        for name in self.lingering:
            self.lingering[name] = max(0, self.lingering[name] - 1)
        response.entities = [
            name for name in names
            if not request.filters.filter or self.filter_match(pattern, name)
        ]
        return _ok(response)

    def set_entity_state(self, request):
        response = SetEntityState.Response()
        if request.entity not in self.entities:
            return _failed(response, Result.RESULT_NOT_FOUND, 'no such entity')
        twist = request.state.twist
        if any((twist.linear.x, twist.linear.y, twist.linear.z,
                twist.angular.x, twist.angular.y, twist.angular.z)):
            return _failed(response, Result.RESULT_OPERATION_FAILED, 'non-zero twist')
        pose = request.state.pose
        yaw = 2.0 * math.atan2(pose.orientation.z, pose.orientation.w)
        self.pending_moves[request.entity] = [
            self.move_lag, (pose.position.x, pose.position.y, pose.position.z, yaw)]
        return _ok(response)

    def get_entities_states(self, request):
        response = GetEntitiesStates.Response()
        # A move lands after its lag; each snapshot leaves the simulation one
        # step further on.
        for name, move in list(self.pending_moves.items()):
            if move[0] <= 0:
                self.entities[name] = move[1]
                del self.pending_moves[name]
            else:
                move[0] -= 1
        for name, (x, y, z, yaw) in self.entities.items():
            if self.hidden_states.get(name, 0) > 0:
                self.hidden_states[name] -= 1
                continue
            state = EntityState()
            state.header.frame_id = self.frame_id
            state.header.stamp.sec, state.header.stamp.nanosec = self.stamp
            state.pose.position.x, state.pose.position.y, state.pose.position.z = x, y, z
            state.pose.orientation.z = math.sin(0.5 * yaw)
            state.pose.orientation.w = math.cos(0.5 * yaw)
            response.entities.append(name)
            response.states.append(state)
        sec, nanosec = self.stamp
        self.stamp = (sec, nanosec + 1_000_000)
        return _ok(response)


@pytest.fixture
def simulator() -> FakeSimulator:
    return FakeSimulator(FakeClock())


def make_client(simulator: FakeSimulator, **options) -> tuple[SceneControlClient, dict]:
    clients = {suffix: FakeServiceClient(simulator, suffix) for suffix in SERVICE_TYPES}
    client = SceneControlClient(
        clients,
        simulator.clock.advance,
        service_names=scene_control_service_names('/sim'),
        clock=simulator.clock,
        **options,
    )
    return client, clients


def spec(name: str, x: float = 2.0, y: float = 0.5, yaw: float = math.pi) -> SpawnSpec:
    return SpawnSpec(
        name=name, uri='/assets/model.sdf', resource_format='sdf', x=x, y=y, z=0.0, yaw=yaw)


def test_service_names_compose_the_standard_suffixes_under_the_provider_namespace() -> None:
    assert scene_control_service_names('/gzserver/') == {
        'get_simulator_features': '/gzserver/get_simulator_features',
        'spawn_entity': '/gzserver/spawn_entity',
        'delete_entity': '/gzserver/delete_entity',
        'get_entities': '/gzserver/get_entities',
        'get_entities_states': '/gzserver/get_entities_states',
        'set_entity_state': '/gzserver/set_entity_state',
    }
    assert scene_control_service_names('/')['spawn_entity'] == '/spawn_entity'
    # A relative name would resolve under the runner's robot namespace.
    with pytest.raises(ValueError, match='absolute'):
        scene_control_service_names('gzserver')


def test_missing_service_fails_discovery_naming_it(simulator) -> None:
    simulator.available.discard('spawn_entity')
    client, _clients = make_client(simulator)

    with pytest.raises(SceneControlError) as error:
        client.wait_for_services(timeout_sec=5.0)

    assert error.value.failure is SceneControlFailure.UNAVAILABLE
    assert '/sim/spawn_entity' in str(error.value)
    assert '/sim/delete_entity' not in str(error.value)


def test_capability_gate_accepts_required_features_and_formats(simulator) -> None:
    simulator.features = [*REQUIRED_FEATURES, SimulatorFeatures.SPAWNING_RESOURCE_STRING]
    simulator.formats = ['SDF', 'urdf']
    client, _clients = make_client(simulator)

    capabilities = client.require_capabilities({'sdf'})

    assert capabilities.spawn_formats == ('sdf', 'urdf')
    assert SimulatorFeatures.SPAWNING_RESOURCE_STRING in capabilities.features
    assert client.capabilities == capabilities


@pytest.mark.parametrize('missing_feature, label', [
    (SimulatorFeatures.SPAWNING, 'SPAWNING'),
    (SimulatorFeatures.DELETING, 'DELETING'),
    (SimulatorFeatures.ENTITY_STATE_GETTING, 'ENTITY_STATE_GETTING'),
])
def test_capability_gate_rejects_a_missing_required_feature(
        simulator, missing_feature, label) -> None:
    simulator.features = [f for f in REQUIRED_FEATURES if f != missing_feature]
    client, _clients = make_client(simulator)

    with pytest.raises(SceneControlError) as error:
        client.require_capabilities()

    assert error.value.failure is SceneControlFailure.MISSING_CAPABILITY
    assert label in str(error.value)
    assert client.capabilities is None


def test_capability_gate_rejects_an_unadvertised_resource_format(simulator) -> None:
    client, _clients = make_client(simulator)

    with pytest.raises(SceneControlError, match='spawn format "usd"') as error:
        client.require_capabilities({'sdf', 'usd'})

    assert error.value.failure is SceneControlFailure.MISSING_CAPABILITY


def test_spawn_sends_an_exact_world_frame_request_and_returns_the_canonical_name(
        simulator) -> None:
    client, _clients = make_client(simulator)

    name = client.spawn_entity(spec('bench_run_t0_target_0', x=3.0, y=-0.4, yaw=math.pi / 2))

    assert name == 'bench_run_t0_target_0'
    request = simulator.calls_to('spawn_entity')[0]
    assert request.allow_renaming is False
    assert request.uri == '/assets/model.sdf'
    assert request.initial_pose.header.frame_id == 'world'
    assert (request.initial_pose.pose.position.x, request.initial_pose.pose.position.y,
            request.initial_pose.pose.position.z) == (3.0, -0.4, 0.0)
    orientation = request.initial_pose.pose.orientation
    assert (orientation.x, orientation.y) == (0.0, 0.0)
    assert orientation.z == pytest.approx(math.sin(math.pi / 4))
    assert orientation.w == pytest.approx(math.cos(math.pi / 4))


def test_the_returned_canonical_name_is_used_for_later_calls(simulator) -> None:
    def canonicalizing_spawn(request):
        response = FakeSimulator.spawn_entity(simulator, request)
        simulator.entities[f'{request.name}_canonical'] = simulator.entities.pop(request.name)
        response.entity_name = f'{request.name}_canonical'
        return response

    simulator.overrides['spawn_entity'] = canonicalizing_spawn
    client, _clients = make_client(simulator)

    with client.scene([spec('bench_run_t0_target_0')]) as names:
        assert names == ('bench_run_t0_target_0_canonical',)

    assert [r.entity for r in simulator.calls_to('delete_entity')] == [
        'bench_run_t0_target_0_canonical']
    assert 'bench_run_t0_target_0_canonical' not in simulator.entities


@pytest.mark.parametrize('code, failure', [
    (SpawnEntity.Response.NAME_NOT_UNIQUE, SceneControlFailure.NAME_CONFLICT),
    (SpawnEntity.Response.NAME_INVALID, SceneControlFailure.INVALID_NAME),
    (SpawnEntity.Response.UNSUPPORTED_FORMAT, SceneControlFailure.UNSUPPORTED_FORMAT),
    (SpawnEntity.Response.RESOURCE_PARSE_ERROR, SceneControlFailure.INVALID_RESOURCE),
    (SpawnEntity.Response.MISSING_ASSETS, SceneControlFailure.INVALID_RESOURCE),
    (SpawnEntity.Response.INVALID_POSE, SceneControlFailure.INVALID_POSE),
    (Result.RESULT_FEATURE_UNSUPPORTED, SceneControlFailure.UNSUPPORTED_FEATURE),
    (Result.RESULT_INCORRECT_STATE, SceneControlFailure.INCORRECT_STATE),
    (Result.RESULT_OPERATION_FAILED, SceneControlFailure.OPERATION_FAILED),
    (77, SceneControlFailure.OPERATION_FAILED),
])
def test_spawn_result_codes_normalize_and_keep_the_provider_message(
        simulator, code, failure) -> None:
    simulator.overrides['spawn_entity'] = lambda request: _failed(
        SpawnEntity.Response(), code, f'provider says {code}')
    client, _clients = make_client(simulator)

    with pytest.raises(SceneControlError) as error:
        client.spawn_entity(spec('bench_run_t0_obj_0'))

    assert error.value.failure is failure
    assert error.value.result_code == code
    assert error.value.entity == 'bench_run_t0_obj_0'
    assert f'provider says {code}' in str(error.value)


def test_duplicate_name_is_rejected_instead_of_renamed(simulator) -> None:
    client, _clients = make_client(simulator)
    client.spawn_entity(spec('bench_run_t0_obj_0'))

    with pytest.raises(SceneControlError) as error:
        client.spawn_entity(spec('bench_run_t0_obj_0'))

    assert error.value.failure is SceneControlFailure.NAME_CONFLICT
    assert all(request.allow_renaming is False for request in simulator.calls_to('spawn_entity'))


def test_a_known_unsupported_format_fails_before_the_provider_is_asked(simulator) -> None:
    client, _clients = make_client(simulator)
    client.require_capabilities()
    usd = SpawnSpec('bench_run_t0_obj_0', '/assets/model.usda', 'usd', 0.0, 0.0, 0.0, 0.0)

    with pytest.raises(SceneControlError) as error:
        client.spawn_entity(usd)

    assert error.value.failure is SceneControlFailure.UNSUPPORTED_FORMAT
    assert simulator.calls_to('spawn_entity') == []


def test_an_unanswered_call_times_out_inside_its_budget_and_is_withdrawn(simulator) -> None:
    simulator.overrides['spawn_entity'] = lambda request: PENDING
    client, clients = make_client(simulator, call_timeout_sec=10.0)

    with pytest.raises(SceneControlError) as error:
        client.spawn_entity(spec('bench_run_t0_target_0'))

    assert error.value.failure is SceneControlFailure.TIMEOUT
    assert '/sim/spawn_entity' in str(error.value)
    assert 10.0 <= simulator.clock.now <= 10.0 + 0.11
    withdrawn = clients['spawn_entity'].removed
    assert len(withdrawn) == 1 and withdrawn[0].cancelled


def test_a_transport_exception_is_an_operation_failure(simulator) -> None:
    simulator.overrides['get_entities_states'] = lambda request: RuntimeError('middleware')
    client, _clients = make_client(simulator)

    with pytest.raises(SceneControlError, match='middleware') as error:
        client.get_scene_snapshot([ROBOT])

    assert error.value.failure is SceneControlFailure.OPERATION_FAILED


def test_partial_scene_spawn_rolls_back_in_reverse_order(simulator) -> None:
    def fail_third(request):
        if request.name.endswith('obj_1'):
            return _failed(SpawnEntity.Response(), SpawnEntity.Response.RESOURCE_PARSE_ERROR,
                           'bad model')
        return FakeSimulator.spawn_entity(simulator, request)

    simulator.overrides['spawn_entity'] = fail_third
    client, _clients = make_client(simulator)
    specs = [spec('bench_run_t0_target_0'), spec('bench_run_t0_obj_0'), spec('bench_run_t0_obj_1')]

    with pytest.raises(SceneControlError) as error:
        with client.scene(specs):
            pytest.fail('a failed spawn must not enter the scene body')

    assert error.value.failure is SceneControlFailure.INVALID_RESOURCE
    assert [r.entity for r in simulator.calls_to('delete_entity')] == [
        'bench_run_t0_obj_0', 'bench_run_t0_target_0']
    assert not [name for name in simulator.entities if name.startswith(BENCHMARK_ENTITY_PREFIX)]


@pytest.mark.parametrize('interruption', [RuntimeError('capture failed'), KeyboardInterrupt()])
def test_a_failure_inside_the_scene_rolls_back_and_propagates(simulator, interruption) -> None:
    client, _clients = make_client(simulator)
    specs = [spec('bench_run_t0_target_0'), spec('bench_run_t0_obj_0')]

    with pytest.raises(type(interruption)):
        with client.scene(specs):
            raise interruption

    assert [r.entity for r in simulator.calls_to('delete_entity')] == [
        'bench_run_t0_obj_0', 'bench_run_t0_target_0']
    assert set(simulator.entities) == set(WORLD_ENTITIES)


def test_rollback_failures_are_attached_to_the_original_error(simulator) -> None:
    simulator.overrides['delete_entity'] = lambda request: _failed(
        DeleteEntity.Response(), Result.RESULT_INCORRECT_STATE, 'paused')
    client, _clients = make_client(simulator, delete_timeout_sec=1.0)

    with pytest.raises(RuntimeError, match='capture failed') as error:
        with client.scene([spec('bench_run_t0_target_0')]):
            raise RuntimeError('capture failed')

    assert any('bench_run_t0_target_0' in note for note in error.value.__notes__)


def test_a_clean_scene_with_a_stuck_entity_raises_after_trying_every_removal(
        simulator) -> None:
    def refuse_target(request):
        if request.entity.endswith('target_0'):
            return _failed(DeleteEntity.Response(), Result.RESULT_INCORRECT_STATE, 'paused')
        return FakeSimulator.delete_entity(simulator, request)

    simulator.overrides['delete_entity'] = refuse_target
    client, _clients = make_client(simulator, delete_timeout_sec=1.0)

    with pytest.raises(SceneControlError) as error:
        with client.scene([spec('bench_run_t0_target_0'), spec('bench_run_t0_obj_0')]):
            pass

    assert error.value.failure is SceneControlFailure.CLEANUP_INCOMPLETE
    assert 'bench_run_t0_target_0' in str(error.value)
    assert 'bench_run_t0_obj_0' not in simulator.entities


def test_a_spawn_with_no_response_is_still_rolled_back(simulator) -> None:
    def commit_without_answering(request):
        simulator.commit_spawn(request)
        return PENDING

    simulator.overrides['spawn_entity'] = commit_without_answering
    client, _clients = make_client(simulator, call_timeout_sec=1.0)
    spawned = []

    with pytest.raises(SceneControlError) as error:
        client.spawn_entities([spec('bench_run_t0_target_0')], spawned)

    assert error.value.failure is SceneControlFailure.TIMEOUT
    assert spawned == ['bench_run_t0_target_0']
    assert client.rollback(spawned) == []
    assert 'bench_run_t0_target_0' not in simulator.entities


@pytest.mark.parametrize('response_failure', ['missing_name', 'transport_error'])
def test_a_spawn_with_an_uncertain_response_is_still_rolled_back(
        simulator, response_failure) -> None:
    def commit_with_unusable_response(request):
        simulator.commit_spawn(request)
        if response_failure == 'transport_error':
            return RuntimeError('response transport lost')
        return _ok(SpawnEntity.Response())

    simulator.overrides['spawn_entity'] = commit_with_unusable_response
    client, _clients = make_client(simulator)
    name = 'bench_run_t0_target_0'

    with pytest.raises(SceneControlError):
        with client.scene([spec(name)]):
            pytest.fail('an uncertain spawn must not enter the scene body')

    assert [request.entity for request in simulator.calls_to('delete_entity')] == [name]
    assert name not in simulator.entities


def test_an_unexpected_delete_error_does_not_strand_the_remaining_entities(simulator) -> None:
    # After an interrupt the transport itself can fail -- an invalid context
    # raises from call_async, not as a scene-control result.
    def fail_first(request):
        if request.entity.endswith('obj_1'):
            raise RuntimeError('publisher context is invalid')
        return FakeSimulator.delete_entity(simulator, request)

    names = ['bench_run_t0_target_0', 'bench_run_t0_obj_0', 'bench_run_t0_obj_1']
    for name in names:
        simulator.entities[name] = (1.0, 0.0, 0.0, 0.0)
    simulator.overrides['delete_entity'] = fail_first
    client, _clients = make_client(simulator)

    failures = client.rollback(names)

    assert [str(failure) for failure in failures] == ['publisher context is invalid']
    assert [r.entity for r in simulator.calls_to('delete_entity')] == list(reversed(names))
    assert 'bench_run_t0_target_0' not in simulator.entities
    assert 'bench_run_t0_obj_0' not in simulator.entities


def test_an_interrupted_rollback_skips_entities_whose_services_are_not_ready(simulator) -> None:
    names = ['bench_run_t0_target_0', 'bench_run_t0_obj_0']
    for name in names:
        simulator.entities[name] = (1.0, 0.0, 0.0, 0.0)
    simulator.available.discard('delete_entity')
    client, _clients = make_client(simulator)

    failures = client.rollback(names, deadline=simulator.clock() + 4.0)

    assert simulator.calls_to('delete_entity') == []
    assert [failure.entity for failure in failures] == list(reversed(names))
    assert all(failure.failure is SceneControlFailure.UNAVAILABLE for failure in failures)
    assert all('/sim/delete_entity' in str(failure) for failure in failures)
    assert simulator.clock.now == 0.0


def test_an_interrupted_rollback_shares_one_deadline_across_entities(simulator) -> None:
    names = ['bench_run_t0_target_0', 'bench_run_t0_obj_0', 'bench_run_t0_obj_1']
    for name in names:
        simulator.entities[name] = (1.0, 0.0, 0.0, 0.0)
    # Accepted but never applied, so every absence wait would run its full
    # delete budget without the deadline.
    simulator.overrides['delete_entity'] = lambda request: _ok(DeleteEntity.Response())
    client, _clients = make_client(simulator, delete_timeout_sec=15.0)

    failures = client.rollback(names, deadline=simulator.clock() + 4.0)

    assert 4.0 <= simulator.clock.now <= 4.0 + 0.11
    assert [failure.entity for failure in failures] == list(reversed(names))
    assert failures[0].failure is SceneControlFailure.CLEANUP_INCOMPLETE
    assert [failure.failure for failure in failures[1:]] == [SceneControlFailure.TIMEOUT] * 2


def test_an_interrupted_rollback_gives_up_once_the_provider_stops_answering(
        simulator) -> None:
    names = ['bench_run_t0_target_0', 'bench_run_t0_obj_0', 'bench_run_t0_obj_1']
    for name in names:
        simulator.entities[name] = (1.0, 0.0, 0.0, 0.0)
    # Going down with the launch: the services are still discovered, but
    # nothing answers.
    for suffix in ('delete_entity', 'get_entities'):
        simulator.overrides[suffix] = lambda request: PENDING
    # A real clock moves between any two reads; a deadline comparison that
    # only holds for a frozen clock would spin forever here.
    simulator.clock = TickingClock()
    client, _clients = make_client(simulator)

    failures = client.rollback(names, deadline=simulator.clock() + ROLLBACK_INTERRUPT_BUDGET_SEC)

    assert ROLLBACK_INTERRUPT_CALL_SEC <= simulator.clock.now <= ROLLBACK_INTERRUPT_CALL_SEC + 0.11
    assert len(simulator.calls_to('delete_entity')) == 1
    assert simulator.calls_to('get_entities') == []
    assert [failure.entity for failure in failures] == list(reversed(names))
    assert [failure.failure for failure in failures] == (
        [SceneControlFailure.CLEANUP_INCOMPLETE] + [SceneControlFailure.UNAVAILABLE] * 2)


def test_isaac_unresponsive_cleanup_still_has_a_bounded_service_wait(simulator):
    from ridgeback_autonomy.benchmarking.shutdown_policy import shutdown_policy

    policy = shutdown_policy('isaac')
    names = ['bench_run_target_0', 'bench_run_target_1']
    simulator.entities.update({name: (1, 0, 0, 0) for name in names})
    simulator.overrides['delete_entity'] = lambda request: PENDING
    client, _ = make_client(
        simulator, rollback_interrupt_budget_sec=policy.cleanup_timeout_sec,
        rollback_interrupt_call_sec=policy.call_timeout_sec)

    failures = client.rollback(names, deadline=client.begin_interrupted_cleanup())

    assert policy.call_timeout_sec <= simulator.clock.now <= policy.call_timeout_sec + 0.11
    assert simulator.clock.now < policy.cleanup_timeout_sec
    assert len(simulator.calls_to('delete_entity')) == 1
    assert len(failures) == len(names)


def test_an_interrupt_while_a_spawn_is_unanswered_still_rolls_it_back(simulator) -> None:
    held = []

    def commit_and_hold(request):
        simulator.commit_spawn(request)
        held.append(request.name)
        return PENDING

    def spin_once(seconds):
        simulator.clock.advance(seconds)
        if held and not interrupted:
            interrupted.append(True)
            raise KeyboardInterrupt

    interrupted = []
    clients = {suffix: FakeServiceClient(simulator, suffix) for suffix in SERVICE_TYPES}
    client = SceneControlClient(
        clients, spin_once, service_names=scene_control_service_names('/sim'),
        clock=simulator.clock)
    simulator.overrides['spawn_entity'] = commit_and_hold

    with pytest.raises(KeyboardInterrupt):
        with client.scene([spec('bench_run_t0_target_0')]):
            pytest.fail('an interrupted spawn must not enter the scene body')

    assert [r.entity for r in simulator.calls_to('delete_entity')] == ['bench_run_t0_target_0']
    assert 'bench_run_t0_target_0' not in simulator.entities
    assert simulator.clock.now <= ROLLBACK_INTERRUPT_BUDGET_SEC + 0.11


def test_each_spawn_waits_for_state_readiness_before_the_next(simulator) -> None:
    client, _clients = make_client(simulator, retry_sleep_sec=0.5)
    original_spawn = simulator.spawn_entity

    def spawn_hidden_for_two_snapshots(request):
        simulator.hidden_states[request.name] = 2
        return original_spawn(request)

    simulator.overrides['spawn_entity'] = spawn_hidden_for_two_snapshots
    spawned = []

    client.spawn_entities([spec('bench_run_t0_target_0'), spec('bench_run_t0_obj_0')], spawned)

    assert spawned == ['bench_run_t0_target_0', 'bench_run_t0_obj_0']
    order = [name for name, _request in simulator.calls]
    assert order == ['spawn_entity', *['get_entities_states'] * 3] * 2


def test_readiness_times_out_as_missing_state(simulator) -> None:
    simulator.overrides['spawn_entity'] = lambda request: _ok(
        SpawnEntity.Response(entity_name=request.name))
    client, _clients = make_client(simulator, ready_timeout_sec=2.0)
    spawned = []

    with pytest.raises(SceneControlError) as error:
        client.spawn_entities([spec('bench_run_t0_target_0')], spawned)

    assert error.value.failure is SceneControlFailure.MISSING_STATE
    assert spawned == ['bench_run_t0_target_0']
    assert 2.0 <= simulator.clock.now <= 2.0 + 0.6


def test_one_snapshot_converts_into_the_ground_truth_pose_contract(simulator) -> None:
    simulator.entities[ROBOT] = (0.5, -0.25, 0.0759, 0.0)
    simulator.entities['bench_run_t0_target_0'] = (3.75, -0.25, 0.0, math.pi)
    simulator.entities['bench_run_t0_target_1'] = (2.0, 1.0, 0.0, math.pi)
    simulator.frame_id = ''
    client, _clients = make_client(simulator)

    snapshot = client.get_scene_snapshot(
        [ROBOT, 'bench_run_t0_target_0', 'bench_run_t0_target_1'])

    assert snapshot.frame_id == 'world'
    assert snapshot.stamp_ns == 72_462_000_000
    assert set(snapshot.poses) == {ROBOT, 'bench_run_t0_target_0', 'bench_run_t0_target_1'}
    assert len(simulator.calls_to('get_entities_states')) == 1
    targets = [(0, 'bench_run_t0_target_0', None), (1, 'bench_run_t0_target_1', None)]
    truth = compute_ground_truth_instances(snapshot.poses, ROBOT, targets)
    assert truth[0].world_x == pytest.approx(3.75)
    assert truth[0].lateral_m == pytest.approx(0.0)
    assert truth[1].lateral_m == pytest.approx(1.25)


def test_missing_robot_or_target_state_is_reported_by_name(simulator) -> None:
    client, _clients = make_client(simulator)
    del simulator.entities[ROBOT]

    with pytest.raises(SceneControlError) as error:
        client.get_scene_snapshot([ROBOT, 'bench_run_t0_target_0'])

    assert error.value.failure is SceneControlFailure.MISSING_STATE
    assert ROBOT in str(error.value) and 'bench_run_t0_target_0' in str(error.value)


def test_states_from_different_simulation_stamps_are_rejected(simulator) -> None:
    simulator.entities['bench_run_t0_target_0'] = (2.0, 0.0, 0.0, 0.0)

    def split_stamps(request):
        response = FakeSimulator.get_entities_states(simulator, request)
        response.states[-1].header.stamp.nanosec += 1_000_000
        return response

    simulator.overrides['get_entities_states'] = split_stamps
    client, _clients = make_client(simulator)

    with pytest.raises(SceneControlError) as error:
        client.get_scene_snapshot([ROBOT, 'bench_run_t0_target_0'])

    assert error.value.failure is SceneControlFailure.INCOHERENT_STATE


def test_states_outside_the_world_frame_are_rejected(simulator) -> None:
    simulator.frame_id = 'odom'
    client, _clients = make_client(simulator)

    with pytest.raises(SceneControlError, match='frame "world"') as error:
        client.get_scene_snapshot([ROBOT])

    assert error.value.failure is SceneControlFailure.INCOHERENT_STATE


def test_mismatched_entity_and_state_lists_are_malformed(simulator) -> None:
    def drop_a_state(request):
        response = FakeSimulator.get_entities_states(simulator, request)
        response.states.pop()
        return response

    simulator.overrides['get_entities_states'] = drop_a_state
    client, _clients = make_client(simulator)

    with pytest.raises(SceneControlError) as error:
        client.get_scene_snapshot([ROBOT])

    assert error.value.failure is SceneControlFailure.MALFORMED_RESPONSE


def test_delete_returns_only_after_absence_is_observed(simulator) -> None:
    simulator.entities['bench_run_t0_obj_0'] = (1.0, 0.0, 0.0, 0.0)
    simulator.lingering['bench_run_t0_obj_0'] = 2
    client, _clients = make_client(simulator)

    client.delete_entity('bench_run_t0_obj_0')

    assert len(simulator.calls_to('delete_entity')) == 1
    assert len(simulator.calls_to('get_entities')) == 3
    assert simulator.calls_to('get_entities')[0].filters.filter == '^bench_run_t0_obj_0$'


def test_delete_that_never_takes_effect_is_incomplete_cleanup(simulator) -> None:
    simulator.entities['bench_run_t0_obj_0'] = (1.0, 0.0, 0.0, 0.0)
    simulator.overrides['delete_entity'] = lambda request: _ok(DeleteEntity.Response())
    client, _clients = make_client(simulator, delete_timeout_sec=3.0)

    with pytest.raises(SceneControlError) as error:
        client.delete_entity('bench_run_t0_obj_0')

    assert error.value.failure is SceneControlFailure.CLEANUP_INCOMPLETE
    assert len(simulator.calls_to('delete_entity')) == 1
    assert 3.0 <= simulator.clock.now <= 3.0 + 0.6


def test_a_rejected_delete_is_retried_while_the_entity_remains(simulator) -> None:
    simulator.entities['bench_run_t0_obj_0'] = (1.0, 0.0, 0.0, 0.0)
    attempts = []

    def busy_once(request):
        attempts.append(request.entity)
        if len(attempts) == 1:
            return _failed(DeleteEntity.Response(), Result.RESULT_INCORRECT_STATE, 'busy')
        return FakeSimulator.delete_entity(simulator, request)

    simulator.overrides['delete_entity'] = busy_once
    client, _clients = make_client(simulator)

    client.delete_entity('bench_run_t0_obj_0')

    assert attempts == ['bench_run_t0_obj_0', 'bench_run_t0_obj_0']
    assert 'bench_run_t0_obj_0' not in simulator.entities


@pytest.mark.parametrize('code, message', [
    (Result.RESULT_NOT_FOUND, 'no such entity'),
    # The qualified Gazebo server answers a repeated delete this way.
    (Result.RESULT_OPERATION_FAILED, 'Error while trying to remove entity'),
])
def test_cleanup_of_an_absent_entity_is_idempotent(simulator, code, message) -> None:
    simulator.overrides['delete_entity'] = lambda request: _failed(
        DeleteEntity.Response(), code, message)
    client, _clients = make_client(simulator)

    client.delete_entity('bench_run_t0_obj_0')
    client.delete_entity('bench_run_t0_obj_0')

    assert len(simulator.calls_to('delete_entity')) == 2


@pytest.mark.parametrize('filter_match', [re.Pattern.fullmatch, re.Pattern.search])
def test_prefix_discovery_finds_owned_names_whether_filters_match_whole_names_or_parts(
        simulator, filter_match) -> None:
    simulator.filter_match = filter_match
    for name in ('bench_run1_t0_target_0', 'bench_run1_t0_obj_0', 'bench_run2_t0_target_0',
                 'xbench_run1_t0', 'r100_0001/bench_run1_t0'):
        simulator.entities[name] = (0.0, 0.0, 0.0, 0.0)
    client, _clients = make_client(simulator)

    assert client.find_benchmark_entities('bench_run1_') == (
        'bench_run1_t0_obj_0', 'bench_run1_t0_target_0')
    assert client.find_benchmark_entities() == (
        'bench_run1_t0_obj_0', 'bench_run1_t0_target_0', 'bench_run2_t0_target_0')
    assert client.entity_exists('bench_run1_t0_obj_0')
    assert not client.entity_exists('bench_run1_t0')


def test_prefix_discovery_cannot_return_unowned_names(simulator) -> None:
    for name in ('bench_run1_t0_target_0', 'bench_run1_t0_obj_0', 'bench_run2_t0_target_0',
                 'xbench_run1_t0', 'r100_0001/bench_run1_t0'):
        simulator.entities[name] = (0.0, 0.0, 0.0, 0.0)
    client, _clients = make_client(simulator)

    assert client.find_benchmark_entities('bench_run1_') == (
        'bench_run1_t0_obj_0', 'bench_run1_t0_target_0')
    assert simulator.calls_to('get_entities')[-1].filters.filter == '^bench_run1_.*$'

    # A provider that ignores the filter still cannot leak another name.
    simulator.overrides['get_entities'] = lambda request: _ok(
        GetEntities.Response(entities=list(simulator.entities)))
    assert client.find_benchmark_entities('bench_run1_') == (
        'bench_run1_t0_obj_0', 'bench_run1_t0_target_0')
    assert client.find_benchmark_entities() == (
        'bench_run1_t0_obj_0', 'bench_run1_t0_target_0', 'bench_run2_t0_target_0')


def test_entity_filters_escape_regular_expression_metacharacters() -> None:
    assert posix_ere_literal('bench_a.b+c(1)/[x]{2}|y^$?*\\') == (
        'bench_a\\.b\\+c\\(1\\)/\\[x\\]\\{2\\}\\|y\\^\\$\\?\\*\\\\')
    pattern = re.compile(f'^{posix_ere_literal("bench_a.b")}$')
    assert pattern.search('bench_a.b') and not pattern.search('bench_aXb')


@pytest.mark.parametrize('name', ['', 'bench_', ROBOT, 'calibration_floor', 'xbench_run'])
def test_mutations_refuse_names_outside_the_benchmark_namespace(simulator, name) -> None:
    client, _clients = make_client(simulator)

    for operation in (lambda: client.spawn_entity(spec(name)),
                      lambda: client.delete_entity(name)):
        with pytest.raises(SceneControlError) as error:
            operation()
        assert error.value.failure is SceneControlFailure.UNOWNED_ENTITY
    assert simulator.calls == []
    assert set(simulator.entities) == set(WORLD_ENTITIES)


@pytest.mark.parametrize('prefix', ['', 'r100_0001', 'calibration', 'xbench_'])
def test_discovery_refuses_prefixes_outside_the_benchmark_namespace(simulator, prefix) -> None:
    client, _clients = make_client(simulator)

    with pytest.raises(SceneControlError) as error:
        client.find_benchmark_entities(prefix)

    assert error.value.failure is SceneControlFailure.UNOWNED_ENTITY
    assert simulator.calls == []


def test_a_canonical_name_outside_the_benchmark_namespace_is_rejected(simulator) -> None:
    simulator.overrides['spawn_entity'] = lambda request: _ok(
        SpawnEntity.Response(entity_name='robot_copy'))
    client, _clients = make_client(simulator)

    with pytest.raises(SceneControlError) as error:
        client.spawn_entity(spec('bench_run_t0_obj_0'))

    assert error.value.failure is SceneControlFailure.UNOWNED_ENTITY


def test_spawn_spec_takes_its_height_from_the_catalog_resource() -> None:
    from ridgeback_autonomy.benchmarking.asset_catalog import CatalogResource

    resource = CatalogResource(
        logical_name='g1', declared='models/g1.usda', uri='/abs/models/g1.usda',
        resource_format='usd', spawn_z_m=0.012)

    assert SpawnSpec.for_resource(resource, 'bench_run_t0_target_0', 2, -1, 3.0) == SpawnSpec(
        name='bench_run_t0_target_0', uri='/abs/models/g1.usda', resource_format='usd',
        x=2.0, y=-1.0, z=0.012, yaw=3.0)


def test_common_modules_import_with_simulator_packages_unavailable() -> None:
    blocked = repr(SIMULATOR_PACKAGES)
    subprocess.run([sys.executable, '-c', f'''
import importlib.abc, sys
BLOCKED = set({blocked})
class BlockSimulators(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in BLOCKED:
            raise ImportError('simulator package requested: ' + fullname)
sys.meta_path.insert(0, BlockSimulators())
import ridgeback_autonomy.benchmarking.asset_catalog
import ridgeback_autonomy.benchmarking.background
import ridgeback_autonomy.benchmarking.background_session
import ridgeback_autonomy.benchmarking.scene_control
import ridgeback_autonomy.benchmarking.simulation
loaded = sorted(name for name in sys.modules if name.split('.')[0] in BLOCKED)
assert not loaded, loaded
'''], check=True)


def test_common_modules_never_reach_a_simulator_or_its_command_line() -> None:
    forbidden = ('subprocess', *SIMULATOR_PACKAGES)
    violations = []
    for module in COMMON_MODULES:
        tree = ast.parse((BENCHMARK_ROOT / module).read_text(encoding='utf-8'))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                names = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom):
                names = [node.module or '']
            else:
                continue
            violations.extend(
                f'{module}:{node.lineno} imports {name}'
                for name in names if name.split('.')[0] in forbidden)

    assert not violations, violations


class SteppingSimulation:
    """Drives a fake executor slice: wall time passes, and /clock may publish.

    ``stamps`` yields the simulation time published on each slice, or ``None``
    for a slice without a message, standing in for a renderer that has not
    started stepping yet.
    """

    def __init__(self, simulator: FakeSimulator, observer: SimulationClockObserver, stamps):
        self.simulator = simulator
        self.observer = observer
        self.stamps = iter(stamps)

    def __call__(self, seconds: float) -> None:
        self.simulator.clock.advance(seconds)
        stamp = next(self.stamps, None)
        if stamp is not None:
            self.observer.observe(stamp)


def make_clocked_client(simulator: FakeSimulator, stamps, **options):
    observer = SimulationClockObserver(wall_clock=simulator.clock)
    clients = {suffix: FakeServiceClient(simulator, suffix) for suffix in SERVICE_TYPES}
    client = SceneControlClient(
        clients,
        SteppingSimulation(simulator, observer, stamps),
        service_names=scene_control_service_names('/sim'),
        clock=simulator.clock,
        simulation_clock=observer,
        wall_clock=simulator.clock,
        **options,
    )
    return client, observer


def scene_operation_calls(simulator: FakeSimulator) -> list[str]:
    return [suffix for suffix, _request in simulator.calls if suffix in SCENE_OPERATION_SERVICES]


def test_feature_discovery_is_the_only_call_allowed_before_the_clock_advances(
    simulator,
) -> None:
    client, _observer = make_clocked_client(simulator, [])
    client.wait_for_services(1.0)
    client.require_capabilities({'sdf'})

    for attempt in (
        lambda: client.spawn_entity(spec('bench_target_0')),
        lambda: client.delete_entity('bench_target_0'),
        lambda: client.find_benchmark_entities(),
        lambda: client.get_scene_snapshot([ROBOT]),
        lambda: client.wait_until_present([ROBOT]),
    ):
        with pytest.raises(SceneControlError) as raised:
            attempt()
        assert raised.value.failure is SceneControlFailure.INCORRECT_STATE
        assert CLOCK_TOPIC in raised.value.detail

    assert [suffix for suffix, _request in simulator.calls] == ['get_simulator_features']


def test_services_with_a_stalled_clock_never_receive_the_first_spawn(simulator) -> None:
    # One stamp, then the same stamp again: the clock is published but stalled.
    stalled = 72_000_000_000
    client, observer = make_clocked_client(simulator, [stalled] * 1000)
    client.wait_for_services(1.0)

    with pytest.raises(SceneControlError) as raised:
        client.wait_for_advancing_clock(5.0)

    assert raised.value.failure is SceneControlFailure.TIMEOUT
    assert 'stayed at 72.000 s' in raised.value.detail
    assert 'no scene operation was sent' in raised.value.detail
    assert simulator.clock.now == pytest.approx(5.0)
    assert observer.messages > 1 and not observer.advanced
    with pytest.raises(SceneControlError, match='has not been seen advancing'):
        client.spawn_entity(spec('bench_target_0'))
    assert scene_operation_calls(simulator) == []
    assert 'bench_target_0' not in simulator.entities


def test_a_clock_that_never_publishes_times_out_diagnostically(simulator) -> None:
    client, _observer = make_clocked_client(simulator, [])

    with pytest.raises(SceneControlError, match=r'no /clock message within 2\.0 s'):
        client.wait_for_advancing_clock(2.0)
    assert scene_operation_calls(simulator) == []


def test_a_readiness_timeout_leaves_no_delayed_operation_behind(simulator) -> None:
    # The simulator starts stepping only after the gate gave up.
    stamps = [None] * 12 + [i * 10_000_000 for i in range(1, 100)]
    client, observer = make_clocked_client(simulator, stamps)

    with pytest.raises(SceneControlError):
        client.wait_for_advancing_clock(1.0)
    # Simulation time now runs, but nothing was queued while it was stalled,
    # so nothing can execute late: the provider has seen no scene operation.
    for _slice in range(20):
        client._spin_once(0.1)
    assert observer.advanced
    assert scene_operation_calls(simulator) == []
    assert set(simulator.entities) == set(WORLD_ENTITIES)


def test_an_advancing_clock_releases_scene_operations_in_order(simulator) -> None:
    # Two slices with no message (a cold renderer), then a stalled first stamp,
    # then simulation time advancing.
    stamps = [None, None, 5_000_000, 5_000_000, 15_000_000, 25_000_000]
    client, observer = make_clocked_client(simulator, stamps)
    client.wait_for_services(1.0)
    services_at = simulator.clock.now

    advanced = client.wait_for_advancing_clock(5.0)
    assert advanced is observer
    assert observer.first_stamp_ns == 5_000_000
    assert observer.advanced_stamp_ns == 15_000_000
    client.wait_until_present([ROBOT])
    with client.scene([spec('bench_target_0')]):
        pass

    timeline = client.readiness_timeline()
    assert timeline['clock_observed'] is True
    assert timeline['services_available_wall'] == services_at
    assert timeline['clock_first_message_sim_sec'] == pytest.approx(0.005)
    assert timeline['clock_advanced_sim_sec'] == pytest.approx(0.015)
    assert (timeline['services_available_wall']
            < timeline['clock_first_message_wall']
            < timeline['clock_advanced_wall']
            <= timeline['first_spawn_requested_wall'])
    assert timeline['clock_advance_after_services_sec'] > 0.0
    assert timeline['first_spawn_after_clock_advance_sec'] >= 0.0
    assert scene_operation_calls(simulator)[0] == 'get_entities_states'
    assert 'spawn_entity' in scene_operation_calls(simulator)


def test_an_in_memory_client_without_an_observed_clock_is_not_gated(simulator) -> None:
    client, _clients = make_client(simulator)

    assert client.spawn_entity(spec('bench_target_0')) == 'bench_target_0'
    assert client.readiness_timeline()['clock_observed'] is False
    with pytest.raises(ValueError, match='does not observe a simulation clock'):
        client.wait_for_advancing_clock(1.0)


def test_a_ros_built_client_subscribes_to_the_simulation_clock_and_is_gated() -> None:
    from rosgraph_msgs.msg import Clock

    class Node:
        def __init__(self):
            self.clients = {}
            self.subscriptions = []

        def create_client(self, service_type, name):
            client = SimpleClient()
            self.clients[name] = (service_type, client)
            return client

        def create_subscription(self, message_type, topic, callback, qos):
            self.subscriptions.append((message_type, topic, callback, qos))

    class SimpleClient:
        def wait_for_service(self, timeout_sec=None):
            return True

        def call_async(self, request):
            raise AssertionError('no call may be dispatched in this test')

        def remove_pending_request(self, future):
            pass

    node = Node()
    client = create_scene_control_client(node, '/isaac_sim', spin_once=lambda _seconds: None)

    assert sorted(node.clients) == sorted(scene_control_service_names('/isaac_sim').values())
    [(message_type, topic, callback, _qos)] = node.subscriptions
    assert (message_type, topic) == (Clock, CLOCK_TOPIC)
    with pytest.raises(SceneControlError, match='has not been seen advancing'):
        client.find_benchmark_entities()
    for seconds in (3, 3, 4):
        message = Clock()
        message.clock.sec = seconds
        callback(message)
    assert client.wait_for_advancing_clock(0.0).advanced_stamp_ns == 4_000_000_000


def test_a_provider_exercised_without_simulation_time_can_opt_out_of_the_gate() -> None:
    class Node:
        def __init__(self):
            self.subscriptions = []

        def create_client(self, _service_type, _name):
            return object()

        def create_subscription(self, *args):
            self.subscriptions.append(args)

    node = Node()
    client = create_scene_control_client(
        node, '/gzserver', spin_once=lambda _seconds: None, observe_clock=False)

    assert node.subscriptions == []
    assert client.readiness_timeline()['clock_observed'] is False


# --- moving the robot -----------------------------------------------------------

def test_only_the_configured_robot_may_be_moved(simulator) -> None:
    client, _ = make_client(simulator, robot_entity=ROBOT)
    unconfigured, _ = make_client(simulator)
    simulator.entities['bench_run_t_target_0'] = (2.0, 0.0, 0.0, 0.0)

    for name in ('wall_north', 'bench_run_t_target_0', 'r100_0002/robot'):
        with pytest.raises(SceneControlError) as error:
            client.set_robot_pose(name, 1.0, 0.0, 0.0, 0.0)
        assert error.value.failure is SceneControlFailure.UNOWNED_ENTITY
    with pytest.raises(SceneControlError, match='has none') as error:
        unconfigured.set_robot_pose(ROBOT, 1.0, 0.0, 0.0, 0.0)
    assert error.value.failure is SceneControlFailure.UNOWNED_ENTITY
    assert simulator.calls_to('set_entity_state') == []


def test_a_robot_move_commands_a_pose_at_rest_and_waits_for_it(simulator) -> None:
    simulator.entities[ROBOT] = (0.0, 0.0, 0.0759, 0.0)
    simulator.move_lag = 3
    client, _ = make_client(simulator, robot_entity=ROBOT)

    move = client.move_robot(2.35, 0.0, 0.0)

    [request] = simulator.calls_to('set_entity_state')
    assert request.entity == ROBOT
    assert request.state.header.frame_id == 'world'
    assert request.state.pose.position.z == pytest.approx(0.0759)
    for vector in (request.state.twist.linear, request.state.twist.angular,
                   request.state.acceleration.linear, request.state.acceleration.angular):
        assert (vector.x, vector.y, vector.z) == (0.0, 0.0, 0.0)
    assert move.measured[:2] == pytest.approx((2.35, 0.0))
    assert move.position_error_m <= POSE_TOLERANCE_M
    assert move.as_record()['commanded'] == {'x': 2.35, 'y': 0.0, 'yaw': 0.0}
    # The lagging steps were polled through before the pose counted.
    assert len(simulator.calls_to('get_entities_states')) == 1 + 4


def test_a_robot_that_does_not_arrive_fails_the_move(simulator) -> None:
    simulator.move_lag = 10 ** 6
    client, _ = make_client(simulator, robot_entity=ROBOT, ready_timeout_sec=2.0)

    with pytest.raises(SceneControlError, match='not at') as error:
        client.move_robot(1.0, 0.0, 0.0)

    assert error.value.failure is SceneControlFailure.INCORRECT_STATE


def test_a_snapshot_from_before_the_command_never_counts(simulator) -> None:
    client, _ = make_client(simulator, robot_entity=ROBOT, ready_timeout_sec=1.0)

    # The robot already stands at the commanded pose, but every snapshot is
    # stamped before the command, so none can show the command's effect.
    with pytest.raises(SceneControlError, match='no snapshot after the command'):
        client.wait_for_robot_pose(0.0, 0.0, 0.0, after_stamp_ns=10 ** 12)


def test_state_setting_is_needed_only_by_a_client_that_moves_the_robot(simulator) -> None:
    simulator.available = set(SERVICE_TYPES) - {'set_entity_state'}
    bare, _ = make_client(simulator)
    bare.wait_for_services(1.0)
    bare.require_capabilities()

    placing, _ = make_client(simulator, robot_entity=ROBOT)
    with pytest.raises(SceneControlError, match='/sim/set_entity_state'):
        placing.wait_for_services(1.0)
    with pytest.raises(SceneControlError, match='ENTITY_STATE_SETTING'):
        placing.require_capabilities()
    simulator.features = [*REQUIRED_FEATURES, SimulatorFeatures.ENTITY_STATE_SETTING]
    placing.require_capabilities()
