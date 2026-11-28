# Gazebo startup and shutdown ownership

[`gz_sim_process_signal_startup.patch`](../../patches/gz_sim_process_signal_startup.patch)
is stacked after the Sensors shutdown patch on the unchanged Gazebo source pin
listed in the [patch inventory](dependency_patches.md#gazebo-sensors-shutdown-patch).
The [dependency runbook](dependencies.md) owns application, exact-stack checking,
import and rollback procedures. No additional dependency pin is introduced.

The companion
[`ros_gz_sim_initialization_shutdown.patch`](../../patches/ros_gz_sim_initialization_shutdown.patch)
owns ROS initializer teardown after the existing bridge, scene-state and
handler-lifetime patches. Its pin also remains unchanged.

## Termination and restart contract

A process signal can call `ServerPrivate::Stop()` before blocking startup, or
after the outer server sets `running` but before a simulation runner starts.
Later assignments to `running=true` can otherwise erase that completed stop.
Checking only the outer run entry leaves the inner runner boundary exposed.

The patch latches per-server process-termination intent in `OnSignal` and checks
it at server and runner startup and in runner loops. Ordinary API `Stop()` does
not set this token: intentional stop/restart remains supported. The existing
one-argument `SimulationRunner::Run` symbol remains available. No new timer,
watchdog, signal observer or rendering/physics configuration is added.

Nonblocking startup acknowledges both started and cancelled work under
`runMutex`. It also notifies the caller's condition variable before releasing
that mutex, so the caller cannot destroy its stack notification while the worker
still uses it. A quick finite run cannot erase this acknowledgement by clearing
`running` before the caller wakes.

```mermaid
flowchart TD
    SIG[Process signal] --> LATCH[Latch termination token]
    LATCH --> STOP[Clear running]
    API[API Stop leaves token unchanged] --> STOP
    STOP --> RUN[Later Run]
    RUN --> CHECK{Token set?}
    CHECK -->|yes| CANCEL[Cancel startup]
    CHECK -->|no| START[Set outer running]
    CANCEL --> ACK[Acknowledge and notify under mutex]
    START --> ACK
    ACK --> UNLOCK[Release mutex]
    UNLOCK --> CALLER[Caller may return and destroy notification]
    UNLOCK -->|startup allowed| INNER[Runner checks token before work and each iteration]
    LATCH -.-> INNER
```

The acknowledgement path shown is for a created nonblocking worker. A signal
between the outer check and inner startup remains visible to the runner;
an ordinary API stop leaves restart possible while no process signal is latched.

The focused test target compiles the maintained `ServerPrivate.cc` directly;
the implementation class stays hidden rather than gaining an exported test API.

## Build and loading proof

The patch changes the internal `ServerPrivate` layout. Recompile every dependent
translation unit through CMake; substituting only one edited object into old
objects is unsafe. Keep the existing pinned patch stack and inspect the actual
installed and loaded core rather than inferring deployment from edited source.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_LOG_DIR="$PWD/artifacts/gazebo-startup-build/ros"
tools/check_dependencies --profile all
cmake -S src/gz-sim -B build/gz-sim8
cmake --build build/gz-sim8 \
  --target gz-sim8 UNIT_Server_TEST UNIT_SimulationRunner_TEST -j2
```

After focused checks pass, the generated local installation script installs the
core and its CLI integration without recursively installing GUI/sensor plugins:

```bash
cmake -DCMAKE_INSTALL_COMPONENT=Unspecified -DCMAKE_INSTALL_LOCAL_ONLY=1 \
  -P build/gz-sim8/src/cmake_install.cmake
```

An installed library may be a real copy, and installation may rewrite its RPATH.
Preserve build/installed hashes, SONAME, exported legacy entry point and live
`/proc/<pid>/maps`; verify the loaded installed file's identity. Build and install
only between measured jobs under the shared workstation lock. The [shutdown plan](../plans/BENCHMARKING_shutdown_lifecycle.md#parallel-work-and-integration)
owns workstation and live-test isolation.

## ROS initializer ownership

Simulation-interface initialization uses an owned thread. Its stop token is
published before waiting for an in-progress handler constructor; discovery
checks that token. Each handler creation is guarded, so none starts after the
stop request returns. Initialization itself does not hold that guard across
the synchronous initial-state request.

The owner requests stop, releases the provider, joins initialization, shuts down
the ROS context, then destroys interfaces and handlers. Joining before releasing
a blocked provider request would introduce a wait cycle. Joining after context
or interface destruction would leave initialization using released state.
Action handlers retain their existing context-before-handler-destruction order.

```mermaid
sequenceDiagram
    participant O as Owner
    participant I as Initializer
    participant P as Provider
    O->>I: Request stop without joining
    O->>P: Release provider
    P-->>I: Pending state request returns
    O->>I: Join
    I-->>O: Initialization finished
    O->>O: Shut down ROS context
    O->>O: Destroy interfaces and handlers
```

The destructor also stops and joins while its members remain alive. Ordinary
initialization exceptions retain their existing immediate error logging; `Join`
returns an error receipt to the owner. This patch does not introduce a nonzero
process-status policy for historically logged-only initialization errors.
An unsuccessful initial `RunOnce` skips interface construction and further run.

The new proxy member changes its private layout. Use genuine CMake dependency
rebuilding for all affected translation units, including existing action and
service code and tests; do not substitute just the edited objects. Rebuild the
component, generated `gzserver` and four focused test targets, then install the
package through its normal generated installation procedure. Prepend the build
library directory when testing before installation, so an old installed library
cannot override the rebuilt component. Verify installed hashes/build IDs and
the actual loaded component.

The six production-primitive and owner-order tests pass. The complete focused
ROS check passes 11 cases, including existing proxy, canonical-link and native
handler-release regressions. This is component proof: cancellation of the
in-flight local state request still depends on safe provider callback teardown.

## Qualification boundary

Focused regressions cover process signals before first/between runs, blocking
and nonblocking startup, repeated signals, cancellation ahead of worker startup,
quick finite startup, ordinary API restart and runner loop cancellation. The
signal receipt explicitly precedes the subsequent run; real signals are sent
only within owned test processes. Retain the failing baseline and passing
corrected results separately.

The four baseline cancellation regressions fail while API restart passes; all
nine corrected focused cases pass. With only the core correction applied, the first native startup probe
returns from the simulation run immediately, but server destruction takes about
five seconds while initial state synchronization times out. The process still
requires SIGTERM: native application acceptance therefore remains failed.
The matrix stopped there; the remaining repetitions and uninstrumented controls
were not run. Do not infer that SIGTERM caused destruction to progress: its
recorded return precedes the escalation.

A subsequent phase probe locates this wait in condition-variable destruction
while the live initial-state callback waits. Node deletion and ROS shutdown are
short; the initializer is detached and completion before interface destruction
is not established in that baseline. The ROS ownership correction now joins it;
provider callback wake/drain before protected-field teardown remains pending. Existing
action handlers still require context shutdown before handler destruction.

Resolve this separate adapter/teardown boundary before repeating both native
stop schedules within the existing five-second SIGINT allowance. GUI and the
complete public startup/completion/cancellation route also require separate
proof. The [benchmark backlog](../target_distance_benchmarking/BACKLOG.md#benchmark-shutdown-qualification)
owns those remaining gates.

## Archived evidence

- [ROS initializer ownership and focused regression proof](../../archive/engineering/2026-11-28-ros-gz-initializer-ownership.md)
- [Initial-state wait and initializer lifetime diagnosis](../../archive/engineering/2026-11-28-gazebo-state-sync-lifetime.md)
- [Core startup-stop proof and remaining native teardown failure](../../archive/engineering/2026-11-28-gazebo-startup-stop.md)
