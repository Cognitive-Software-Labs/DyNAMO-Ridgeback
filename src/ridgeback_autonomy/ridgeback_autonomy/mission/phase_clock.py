"""Mission-phase time and deadlines.

A mission phase (driving to a pose, exploring around G1, localizing it, waiting for
the robot to settle) is measured in the time of the world the robot moves in. With
``use_sim_time`` that is the simulator's clock: at a real-time factor of 0.4 a 300 s
return budget is 300 simulated seconds, as on the robot, not 120. On hardware the
phase clock *is* the host monotonic clock, so every deadline behaves exactly as
before.

The simulated clock is sampled, never trusted blindly:

* before the first ``/clock`` message (node time 0) it does not advance;
* a backward jump (a simulator reset) is not counted; phase time never decreases;
* a forward jump larger than ``max_rate`` times the host time elapsed since the
  previous sample (plus one second) is not counted either.

Every simulated-time deadline keeps two host-clock backstops, which report
themselves instead of passing for an ordinary phase timeout:

* ``backstop``: host time reached ``budget / min_real_time_factor``. The
  simulation ran slower than that factor on average, an infrastructure problem.
* ``stalled``: simulated time has not advanced for ``stall_s`` host seconds
  (simulator paused or hung, ``/clock`` missing).

Communication, cancellation, freshness and watchdog timeouts are not phase time;
they stay on the host clock (``Deadline.wall``).
"""
from __future__ import annotations

from typing import Callable

PHASE = 'phase'
WALL = 'wall'
BACKSTOP = 'backstop'
STALLED = 'stalled'


class PhaseClock:
    """Monotonic mission-phase seconds from the node clock (simulated) or the host clock."""

    def __init__(self, ros_now_ns: Callable[[], int], wall: Callable[[], float], *,
                 simulated: bool, max_rate: float = 10.0) -> None:
        if max_rate <= 0.0:
            raise ValueError('max_rate must be positive')
        self._ros_now_ns = ros_now_ns
        self.wall = wall
        self.simulated = bool(simulated)
        self.max_rate = float(max_rate)
        self._phase = 0.0
        self._last_ns: int | None = None
        self._last_wall = wall()
        self._advanced_wall = self._last_wall
        self.clock_seen = not self.simulated
        self.backward_jumps = 0
        self.forward_jumps = 0

    def now(self) -> float:
        wall = self.wall()
        if not self.simulated:
            self._advanced_wall = wall
            return wall
        ns = int(self._ros_now_ns())
        wall_dt = max(0.0, wall - self._last_wall)
        self._last_wall = wall
        if ns <= 0:
            return self._phase                    # no /clock yet
        self.clock_seen = True
        if self._last_ns is None:
            self._last_ns = ns
            return self._phase
        dt = (ns - self._last_ns) * 1e-9
        self._last_ns = ns
        if dt < 0.0:
            self.backward_jumps += 1
        elif dt > self.max_rate * wall_dt + 1.0:
            self.forward_jumps += 1
        elif dt > 0.0:
            self._phase += dt
            self._advanced_wall = wall
        return self._phase

    def stalled_for(self) -> float:
        """Host seconds since phase time last advanced (always 0 on hardware)."""
        self.now()
        return 0.0 if not self.simulated else max(0.0, self.wall() - self._advanced_wall)

    def summary(self) -> dict:
        return {'simulated': self.simulated, 'clock_seen': self.clock_seen,
                'phase_s': round(self._phase, 3), 'backward_jumps': self.backward_jumps,
                'forward_jumps': self.forward_jumps}


class Deadline:
    """One budget: on phase time (with host backstops) or on the host clock alone."""

    __slots__ = ('clock', 'budget_s', 'kind', 'min_rtf', 'stall_s', 'phase0', 'wall0')

    def __init__(self, clock: PhaseClock, budget_s: float, *, kind: str = PHASE,
                 min_rtf: float = 0.1, stall_s: float = 30.0) -> None:
        if kind not in (PHASE, WALL):
            raise ValueError(kind)
        if not 0.0 < min_rtf <= 1.0:
            raise ValueError('min_rtf must be in (0, 1]')
        self.clock, self.budget_s, self.kind = clock, float(budget_s), kind
        self.min_rtf, self.stall_s = float(min_rtf), float(stall_s)
        self.wall0 = clock.wall()
        self.phase0 = clock.now() if kind == PHASE else self.wall0

    @classmethod
    def wall(cls, clock: PhaseClock, budget_s: float) -> 'Deadline':
        return cls(clock, budget_s, kind=WALL)

    def elapsed(self) -> tuple[float, float]:
        """(phase or wall elapsed in this deadline's own time, host elapsed)."""
        wall = self.clock.wall() - self.wall0
        if self.kind == WALL:
            return wall, wall
        return self.clock.now() - self.phase0, wall

    def expired(self) -> str | None:
        """None while running; else PHASE / WALL (the budget), BACKSTOP or STALLED."""
        own, wall = self.elapsed()
        if own >= self.budget_s:
            return self.kind
        if self.kind == WALL or not self.clock.simulated:
            return None
        if wall >= self.budget_s / self.min_rtf:
            return BACKSTOP
        if self.stall_s > 0.0 and wall >= self.stall_s and self.clock.stalled_for() >= self.stall_s:
            return STALLED
        return None

    def describe(self) -> dict:
        own, wall = self.elapsed()
        return {'kind': self.kind, 'budget_s': self.budget_s, 'elapsed_s': round(own, 3),
                'host_elapsed_s': round(wall, 3), 'simulated': self.clock.simulated}
