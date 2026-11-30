# Combined Gazebo startup-cancellation phase checks

Recorded dates: 2026-11-30
Tested revisions: `b844d51a5ab67bfbe2169bc7f1b2ef585b362bac`
Provenance: partial

## Result and population

All six controlled CPU-only startup-cancellation cases pass: three before the
adapter's blocking run and three after the outer server sets running on its
second run. Each has native status 0, one delivered SIGINT, no TERM/KILL,
no missed phase window, no owned-session/domain leftovers and unchanged
recorded source/header inputs. Actual maps establish the three private
diagnostic libraries. The existing five-second SIGINT allowance is unchanged.

This resolves the controlled server/initial-state teardown schedule that failed
with only the core startup-stop correction. It is phase-instrumented native
application evidence, separate from GUI startup, the uninstrumented public job,
full scene cleanup, RViz, rendering, inference and SDK helper qualification.

## Source and build identity

The tested root revision contains the core process-stop, ROS initializer and
SceneBroadcaster ownership patches. Five current-source translation units gain
phase-only records: `ServerPrivate.cc`, `gzserver.cpp`, `gazebo_proxy.cpp`,
`gz_simulation_interfaces.cpp` and `SceneBroadcaster.cc`. Removing the marked
instrumentation reproduces their original source bytes. All headers remain
unchanged; other objects come from the current genuine CMake build, including
the earlier dependency-driven rebuild of all 16 ROS header-dependent units.

The private build compiles those five units and relinks three libraries in
33.43 seconds, one compiler at a time. No SONAME substitution is needed.
Recorded inputs remain unchanged. Private library SHA-256 values are:

| Library | SHA-256 |
|---|---|
| Gazebo core | `9e51863c0957ee64c8138799c0b940d1fbc12d37b419e20ea5e9b8f02d3a9fe5` |
| ROS component | `b833e51a9abed58385d40df67541d3a6687a4d7243f1132ce6f0a3c4f7884b93` |
| SceneBroadcaster | `ca86226115b7911c328164c40d98aaecdeaf47caf13c5d757f698821f2a3e662` |

Sources, stripping/hash manifests, five diffs, compile/link recipes and logs,
libraries, SDF, controller, validators, pre/postflight and per-case records are
preserved under
`artifacts/benchmarks/startup_corrections_20261127/combined_cpu_evidence_20261130/`.
Original paths in those records remain under
`/tmp/dynamo-ros-gz-initializer-20261128-lqkt196a/artifacts/benchmarks/combined_cpu_20261130/`.
The complete vendor environment and all unchanged build objects are not
archived, so provenance is partial.

## Schedule and observed ownership

The empty world explicitly selects the private provider; Physics, UserCommands
and Contact stay unchanged. It has no rendering/sensor workload. A two-second
diagnostic barrier holds the selected startup phase. The controller waits for
the real provider's pending initial-state callback, sends one SIGINT to the
creation-verified native PID, then releases the barrier only after the native
stop callback completes. A missed hold window is failure, never a pass.
Request time is recorded before delivery, with delivery result separate.

| Boundary | Repetitions | Native statuses | Escalations | Whole-process elapsed |
|---|---:|---|---|---|
| Before adapter blocking run | 3 | 0, 0, 0 | None | 2.134–2.139 s |
| After outer running transition, second run | 3 | 0, 0, 0 | None | 2.120–2.130 s |

Elapsed includes startup and is not cleanup latency. In each trace, blocking
run returns, initialization stop returns, provider destruction cancels the state
wait, the callback returns, active callbacks drain, initializer join returns,
ROS context shuts down, then interfaces are destroyed. Initializer work returns
before join, and no handler creation begins after stop returns. The retained
first attempt's signal-to-join interval is about 8 ms; the six observed intervals
are about 8–11 ms. These instrumented observations are not performance bounds.

The controller and validator both return 0 for every case. Native maps contain
all three expected diagnostic libraries at their recorded hashes. Each serial
job uses the shared qualification lock, a fresh CPU/RAM/domain check, a unique
partition and writable ROS logs; domains 96–101 are unused afterward.

## Remaining boundary

The earlier core-only failed attempt remains a failure, as documented in
[the startup-stop record](2026-11-28-gazebo-startup-stop.md). Independent
[provider proof and the timestamp control](2026-11-30-gazebo-state-provider-shutdown.md)
remain separate from this combined phase population.

Other users' compute jobs occupy the GPU during these CPU checks. The subsequent
host snapshot records 76% utilization and two compute processes, so no GUI,
RViz, inference or Isaac job is launched. GUI startup against a ready owned
provider and the frozen full public startup/completion/active-cancellation/
recovery cases remain unexecuted. No broader lifecycle or repeatability
qualification is inferred from these six passes.
