"""Mission-phase deadlines on simulated time (phase_clock.py; Phase 2, P2).

Unit tests drive PhaseClock/Deadline with an explicit simulated clock and host clock.
Node tests install a simulated PhaseClock on the mission manager before any deadline
exists (the factory replaces get_clock the same way) and drive both clocks separately.
"""
import pytest

from ridgeback_autonomy.mission.mission_manager_node import MissionState
from ridgeback_autonomy.mission.phase_clock import (
    BACKSTOP, PHASE, STALLED, WALL, Deadline, PhaseClock)
from test_mission_manager import manager_factory  # noqa: F401 (fixture)
from test_parking_mission_navigation import answer, feasible, hold_still, reply_to_cancel


class Clocks:
    """A simulated clock (ns) and a host clock (s), advanced together at a real-time factor."""

    def __init__(self, sim_ns=1_000_000_000, wall=100.0):
        self.ns, self.wall = sim_ns, wall

    def run(self, wall_s, rtf, dt=0.1, poll=None):
        steps = int(round(wall_s / dt))
        for _ in range(steps):
            self.wall += dt
            self.ns += int(round(dt * rtf * 1e9))
            if poll is not None:
                result = poll()
                if result is not None:
                    return result
        return None

    def phase_clock(self, simulated=True):
        return PhaseClock(lambda: self.ns, lambda: self.wall, simulated=simulated)


# --- PhaseClock / Deadline ---------------------------------------------------------------

def test_hardware_phase_time_is_the_host_clock():
    c = Clocks()
    clock = c.phase_clock(simulated=False)
    d = Deadline(clock, 5.0)
    c.ns = 0                                  # no /clock on hardware: irrelevant
    assert c.run(4.9, rtf=0.0, poll=d.expired) is None
    assert c.run(0.2, rtf=0.0, poll=d.expired) == PHASE
    assert clock.stalled_for() == 0.0 and clock.summary()['simulated'] is False


def test_normal_simulated_progression_expires_at_the_simulated_budget():
    c = Clocks()
    d = Deadline(c.phase_clock(), 5.0)
    assert c.run(4.9, rtf=1.0, poll=d.expired) is None
    assert c.run(0.2, rtf=1.0, poll=d.expired) == PHASE


@pytest.mark.parametrize('rtf', [0.15, 0.25, 0.4, 0.7, 1.0, 2.0])
def test_equal_simulated_progress_gets_an_equal_budget_at_any_real_time_factor(rtf):
    c = Clocks()
    clock = c.phase_clock()
    d = Deadline(clock, 30.0)
    wall0, phase0 = c.wall, clock.now()
    assert c.run(30.0 / rtf + 1.0, rtf=rtf, poll=d.expired) == PHASE
    simulated, host = clock.now() - phase0, c.wall - wall0
    assert simulated == pytest.approx(30.0, abs=0.1 * rtf + 1e-6)   # one host step of sim time
    assert host == pytest.approx(30.0 / rtf, abs=0.11)


def test_slow_simulation_is_not_charged_host_time():
    c = Clocks()
    d = Deadline(c.phase_clock(), 10.0)
    assert c.run(20.0, rtf=0.3, poll=d.expired) is None     # 6 simulated seconds
    assert d.elapsed()[0] == pytest.approx(6.0, abs=0.05)


def test_paused_simulation_does_not_consume_the_budget():
    c = Clocks()
    d = Deadline(c.phase_clock(), 10.0, stall_s=30.0)
    c.run(4.0, rtf=1.0)
    assert c.run(20.0, rtf=0.0, poll=d.expired) is None      # paused 20 s: < stall_s
    assert d.elapsed()[0] == pytest.approx(4.0, abs=0.05)
    assert c.run(5.9, rtf=1.0, poll=d.expired) is None
    assert c.run(0.2, rtf=1.0, poll=d.expired) == PHASE


def test_a_long_pause_is_reported_as_stalled_not_as_a_phase_timeout():
    c = Clocks()
    d = Deadline(c.phase_clock(), 300.0, stall_s=30.0)
    c.run(2.0, rtf=1.0)
    assert c.run(29.8, rtf=0.0, poll=d.expired) is None
    assert c.run(0.5, rtf=0.0, poll=d.expired) == STALLED


def test_missing_clock_messages_are_reported_as_stalled():
    c = Clocks(sim_ns=0)
    clock = c.phase_clock()
    d = Deadline(clock, 300.0, stall_s=30.0)
    assert c.run(29.9, rtf=0.0, poll=d.expired) is None
    assert c.run(0.2, rtf=0.0, poll=d.expired) == STALLED
    assert clock.clock_seen is False and clock.now() == 0.0


def test_backward_clock_jump_never_reduces_phase_time():
    c = Clocks()
    clock = c.phase_clock()
    d = Deadline(clock, 10.0)
    c.run(3.0, rtf=1.0, poll=lambda: clock.now() and None)
    before = clock.now()
    c.ns -= 2_000_000_000                       # simulator reset
    assert clock.now() == pytest.approx(before) and clock.backward_jumps == 1
    assert c.run(6.9, rtf=1.0, poll=d.expired) is None       # 3 + 6.9 s simulated
    assert c.run(0.2, rtf=1.0, poll=d.expired) == PHASE


def test_implausible_forward_clock_jump_is_not_counted():
    c = Clocks()
    clock = c.phase_clock()
    d = Deadline(clock, 10.0)
    c.run(1.0, rtf=1.0, poll=lambda: clock.now() and None)
    c.ns += 1_000_000_000_000                   # +1000 s in one host step
    c.wall += 0.1
    assert d.expired() is None and clock.forward_jumps == 1
    assert d.elapsed()[0] == pytest.approx(1.0, abs=0.05)


def test_a_fast_simulation_is_counted_in_full():
    c = Clocks()
    d = Deadline(c.phase_clock(), 10.0)
    assert c.run(4.9, rtf=2.0, poll=d.expired) is None
    assert c.run(0.2, rtf=2.0, poll=d.expired) == PHASE


def test_backstop_ends_a_simulation_slower_than_the_minimum_factor():
    c = Clocks()
    d = Deadline(c.phase_clock(), 10.0, min_rtf=0.1, stall_s=30.0)
    assert c.run(99.8, rtf=0.05, poll=d.expired) is None     # 5 simulated s in 99.8 s
    assert c.run(0.4, rtf=0.05, poll=d.expired) == BACKSTOP


def test_host_deadlines_ignore_simulated_time():
    c = Clocks()
    clock = c.phase_clock()
    d = Deadline.wall(clock, 5.0)
    assert c.run(4.9, rtf=0.0, poll=d.expired) is None
    assert c.run(0.2, rtf=0.0, poll=d.expired) == WALL


def test_invalid_backstop_factor_is_refused():
    c = Clocks()
    with pytest.raises(ValueError):
        Deadline(c.phase_clock(), 1.0, min_rtf=0.0)
    with pytest.raises(ValueError):
        PhaseClock(lambda: 0, lambda: 0.0, simulated=True, max_rate=0.0)


# --- Mission manager --------------------------------------------------------------------

def simulated(manager_factory):
    """A factory whose managers measure mission phases on their (fake) node clock."""
    def create(**kwargs):
        m = manager_factory(**kwargs)
        m._phase_clock = PhaseClock(lambda: m.test_ros_ns, m._monotonic, simulated=True)
        return m
    return create


def advance(m, wall_s, rtf, dt=0.1):
    for _ in range(int(round(wall_s / dt))):
        m._monotonic.value += dt
        m.test_ros_ns += int(round(dt * rtf * 1e9))
        m._phase_clock.now()


def test_hardware_mission_keeps_host_clock_deadlines(manager_factory):
    m = manager_factory()
    assert m._phase_clock.simulated is False      # use_sim_time false
    assert m._phase_deadline(1.0).phase0 == pytest.approx(m._monotonic())


def test_slow_simulation_does_not_expire_a_parking_leg_on_host_time(manager_factory, monkeypatch):
    m, _ = feasible(simulated(manager_factory), monkeypatch)
    answer(m._goal_checker_set_client)
    _, accepted, handle = m.navigation_client.calls[-1]
    accepted.set_result(handle)
    m._parking_clearance = lambda: None
    advance(m, 120.0, rtf=0.4)                    # 48 simulated s of a 90 s budget
    m.tick()
    assert m.state == MissionState.NAVIGATING_TO_PREPARKING and handle.cancels == 0
    advance(m, 105.0, rtf=0.4)                    # 90 simulated s
    m.tick()
    assert handle.cancels == 1
    assert m.state == MissionState.RETURNING_TO_START
    assert m._parking_failure.endswith('deadline expired')   # a phase timeout, no backstop note


def test_a_stalled_simulation_takes_the_normal_timeout_path_and_says_so(manager_factory, monkeypatch):
    m, published = feasible(simulated(manager_factory), monkeypatch)
    answer(m._goal_checker_set_client)
    _, accepted, handle = m.navigation_client.calls[-1]
    accepted.set_result(handle)
    m._parking_clearance = lambda: None
    advance(m, 5.0, rtf=0.4)
    advance(m, 29.0, rtf=0.0)                     # /clock stops
    m.tick()
    assert m.state == MissionState.NAVIGATING_TO_PREPARKING
    advance(m, 1.5, rtf=0.0)
    m.tick()
    assert handle.cancels == 1                    # the leg is still cancelled and stopped
    assert m.state == MissionState.RETURNING_TO_START
    assert m._parking_failure.endswith('[simulation_clock_stalled]')
    assert m._clock_backstops[-1]['expiry'] == STALLED
    assert any('simulation_clock_stalled' in msg.data for msg in published['state'])


def test_cancellation_deadline_stays_on_host_time_when_the_simulation_is_frozen(
        manager_factory, monkeypatch):
    m, _ = feasible(simulated(manager_factory), monkeypatch)
    answer(m._goal_checker_set_client)
    _, accepted, handle = m.navigation_client.calls[-1]
    accepted.set_result(handle)
    m._parking_clearance = lambda: None
    advance(m, 91.0, rtf=1.0)
    m.tick()
    assert m.state == MissionState.RETURNING_TO_START and m._return_after_stop
    reply_to_cancel(handle)
    hold_still(m)
    m._monotonic.value += m.execution.limits.cancellation_timeout_s   # simulated time frozen
    m.tick()
    assert m.state == MissionState.MISSION_FAILED
    assert m.last_issue.code == 'navigation_cancel_unresolved'


def test_operator_cancel_is_immediate_whatever_the_simulated_clock(manager_factory, monkeypatch):
    m, _ = feasible(simulated(manager_factory), monkeypatch)
    answer(m._goal_checker_set_client)
    _, accepted, handle = m.navigation_client.calls[-1]
    accepted.set_result(handle)
    advance(m, 50.0, rtf=0.0)                     # paused simulation
    m.cancel_mission('operator stop')
    assert m.state == MissionState.MISSION_CANCELED and handle.cancels == 1


def test_localization_budget_is_simulated_time(manager_factory):
    from test_mission_manager import (FakePauseClient, WallClock, enter_localization,
                                      trigger_response)
    m = simulated(manager_factory)(pause_client=FakePauseClient(trigger_response(True, 'safe')),
                                   clock=WallClock())
    enter_localization(m)
    advance(m, 2.0 * m.localization_timeout_s, rtf=0.4)   # 0.8 of the simulated budget
    m.tick()
    assert m.state == MissionState.LOCALIZE_G1
    advance(m, 0.6 * m.localization_timeout_s, rtf=0.4)
    m.tick()
    assert m.state == MissionState.MISSION_FAILED
    assert m.last_issue.code == 'target_localization_timeout'
    assert 'simulation_clock' not in m.last_issue.reason


def test_motion_evidence_restart_allowance_is_simulated_time(manager_factory, monkeypatch):
    """Benchmark roomA_S4_s01 lost its plan to this allowance on host time (10 s, a few
    simulated seconds at its RTF); the stationary interval it waits for accumulates in
    simulated time. Odometry keeps arriving, each sample after a callback gap that restarts
    the interval, and TF stays fresh, as in that run."""
    from test_parking_mission_navigation import _delayed_sample
    m, _ = feasible(simulated(manager_factory), monkeypatch, enabled=False)
    # Map and target updates are not modelled here; their own node-time ages are not under test.
    m.parking_max_target_age_s = m.parking_max_map_age_s = 1e6
    sim0, wall0 = m.test_ros_ns, m._monotonic()
    while m.state == MissionState.PARKING_PATH_FEASIBLE and m._monotonic() - wall0 < 90.0:
        _delayed_sample(m)                     # +0.1 simulated s, +0.7 host s, restarted
        m.tf_buffer.stamp_ns = m.test_ros_ns
        m._phase_clock.now()
        m.tick()
        if m._monotonic() - wall0 <= 10.5:     # the old host allowance would have ended here
            assert m.state == MissionState.PARKING_PATH_FEASIBLE
    assert m.state == MissionState.PARKING_PLANNING_FAILED
    assert m.last_issue.reason.startswith(
        'motion_evidence_lost: restart allowance of 10.0 s expired without motion')
    assert 'simulation_clock' not in m.last_issue.reason
    assert (m.test_ros_ns - sim0) * 1e-9 == pytest.approx(10.0, abs=0.25)
