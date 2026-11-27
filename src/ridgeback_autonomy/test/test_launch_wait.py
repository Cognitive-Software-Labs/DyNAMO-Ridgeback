"""Readiness exit and resource ownership regressions without a ROS graph."""
import signal
from types import SimpleNamespace

import pytest
from rclpy.executors import ExternalShutdownException

from ridgeback_autonomy.common import launch_wait as gate
from ridgeback_common import ros_signals


@pytest.fixture
def runtime(monkeypatch):
    state = SimpleNamespace(active=False, destroyed=0, shutdowns=0, warnings=[], spins=0)
    log = SimpleNamespace(info=lambda _: None, warn=state.warnings.append)
    node = SimpleNamespace(get_logger=lambda: log, count_publishers=lambda _: 1,
                           get_service_names_and_types=lambda: [('/service', [])])
    def destroy():
        state.destroyed += 1
    node.destroy_node = destroy
    def init():
        state.active = True
    def shutdown():
        state.active = False
        state.shutdowns += 1
    def spin(*args, **kwargs):
        state.spins += 1
    monkeypatch.setattr(gate.sys, 'argv', ['launch_wait', '--topic', '/ready'])
    monkeypatch.setattr(gate, 'init_owned', init, raising=False)
    monkeypatch.setattr(gate.rclpy, 'init', init)
    monkeypatch.setattr(gate.rclpy, 'ok', lambda: state.active)
    monkeypatch.setattr(gate.rclpy, 'shutdown', shutdown)
    monkeypatch.setattr(gate, 'Node', lambda _: node)
    monkeypatch.setattr(gate, 'spin_step', spin, raising=False)
    monkeypatch.setattr(gate.rclpy, 'spin_once', spin)
    state.node = node
    previous = {s: signal.getsignal(s) for s in ros_signals.OWNED_SIGNALS}
    try:
        yield state
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)


def test_ready_returns_zero_and_cleans(runtime):
    assert gate.main() == 0
    assert (runtime.destroyed, runtime.shutdowns) == (1, 1)


def test_timeout_preserves_warn_and_proceed(runtime, monkeypatch):
    runtime.node.count_publishers = lambda _: 0
    monkeypatch.setattr(gate.sys, 'argv', ['launch_wait', '--topic', '/missing', '--timeout', '0'])
    assert gate.main() == 0
    assert 'proceeding anyway' in runtime.warnings[0]
    assert (runtime.destroyed, runtime.shutdowns) == (1, 1)


@pytest.mark.parametrize('exception', [KeyboardInterrupt, ExternalShutdownException])
def test_wait_interruption_returns_130_and_cleans(runtime, monkeypatch, exception):
    def interrupt(*args, **kwargs):
        raise exception()
    monkeypatch.setattr(gate, 'spin_step', interrupt, raising=False)
    monkeypatch.setattr(gate.rclpy, 'spin_once', interrupt)
    assert gate.main() == 130
    assert (runtime.destroyed, runtime.shutdowns) == (1, 1)


@pytest.mark.parametrize('active', [False, True])
def test_interrupted_init_only_cleans_created_context(runtime, monkeypatch, active):
    def interrupt():
        runtime.active = active
        raise KeyboardInterrupt
    monkeypatch.setattr(gate, 'init_owned', interrupt, raising=False)
    monkeypatch.setattr(gate.rclpy, 'init', interrupt)
    assert gate.main() == 130
    assert (runtime.destroyed, runtime.shutdowns) == (0, int(active))


def test_external_context_shutdown_is_cancellation(runtime, monkeypatch):
    def stop(*args, **kwargs):
        runtime.active = False
    monkeypatch.setattr(gate, 'spin_step', stop, raising=False)
    monkeypatch.setattr(gate.rclpy, 'spin_once', stop)
    assert gate.main() == 130
    assert runtime.destroyed == 1


def test_real_error_is_preserved_and_context_released(runtime, monkeypatch):
    def fail(_):
        raise RuntimeError('node creation failed')
    monkeypatch.setattr(gate, 'Node', fail)
    with pytest.raises(RuntimeError, match='node creation failed'):
        gate.main()
    assert (runtime.destroyed, runtime.shutdowns) == (0, 1)


def test_repeated_signal_during_cleanup_is_shielded(runtime, monkeypatch):
    # Exercise the real shield handlers without sending a signal to pytest.
    previous = {s: signal.getsignal(s) for s in ros_signals.OWNED_SIGNALS}
    def destroy():
        runtime.destroyed += 1
        for signum in ros_signals.OWNED_SIGNALS:
            signal.getsignal(signum)(signum, None)
    runtime.node.destroy_node = destroy
    try:
        assert gate.main() == 130
        assert (runtime.destroyed, runtime.shutdowns) == (1, 1)
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)


def test_all_conditions_remain_required(runtime, monkeypatch):
    runtime.node.count_publishers = lambda _: int(runtime.spins >= 2)
    runtime.node.get_service_names_and_types = lambda: (
        [('/service', [])] if runtime.spins >= 3 else [])
    monkeypatch.setattr(gate, 'Buffer', lambda: SimpleNamespace(
        can_transform=lambda *args: runtime.spins >= 4))
    monkeypatch.setattr(gate, 'TransformListener', lambda *args: None)
    monkeypatch.setattr(gate.sys, 'argv', [
        'launch_wait', '--topic', '/ready', '--service', '/service',
        '--tf', 'map', 'base_link'])
    assert gate.main() == 0
    assert runtime.spins == 4
    assert (runtime.destroyed, runtime.shutdowns) == (1, 1)


def test_destroy_error_still_shuts_context_down(runtime):
    def fail():
        raise RuntimeError('destroy failed')
    runtime.node.destroy_node = fail
    with pytest.raises(RuntimeError, match='destroy failed'):
        gate.main()
    assert runtime.shutdowns == 1
