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

[`gz_sim_scene_state_shutdown.patch`](../../patches/gz_sim_scene_state_shutdown.patch)
follows the Sensors and process-signal patches at the same Gazebo pin. It owns
provider callback cancellation and drain during destruction.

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
handler-release regressions. This is component proof; complete native acceptance
requires the provider correction and combined validation below.

## Provider callback ownership

SceneBroadcaster advertises scene information, graph, synchronous state and
asynchronous state services. Gazebo transport can copy a local service handler
before it is unadvertised; destroying its node does not drain those copies.
A raw callback target can therefore remain reachable after node destruction.
The synchronous state callback also waits on provider-owned state for an update.

Each advertised callback captures a shared admission gate. Entry acquires a
lease only while the gate is open; a rejected callback returns without reading
the provider. Destruction closes admission, sets the destructor-only stop flag
under the state mutex, wakes the pending state wait, destroys the transport
node, then waits for all admitted callbacks to finish. The state, condition
variable, mutex and graph remain alive through that drain. Node destruction and
the drain hold neither the admission mutex nor the state mutex.

```mermaid
flowchart TD
    CLOSE[Close callback admission] --> FLAG[Set shutdown under state mutex]
    FLAG --> WAKE[Wake pending state requests]
    WAKE --> NODE[Destroy node and unadvertise services]
    NODE --> DRAIN[Wait for admitted callback leases]
    DRAIN --> FIELDS[Destroy protected provider fields]
    COPIED[Later copied handler] --> GATE{Admission open?}
    GATE -->|no| REJECT[Return without accessing provider]
    GATE -->|yes| LEASE[Keep lease until callback returns]
    LEASE -.-> DRAIN
```

Provider destruction cancels the pending request with failure. A live provider
retains its ordinary five-second state timeout and failure log. API stop/restart
does not close admission or set the destructor flag. The gate stays private;
the focused tests include the production implementation directly rather than
introducing an exported runtime test API.

Rebuild the SceneBroadcaster plugin and `INTEGRATION_scene_broadcaster_system`
through their CMake targets. Check the actual mapped plugin as well as the core:
an environment search path alone does not establish which plugin was selected.
Installation can rewrite RPATH, so preserve both SHA-256 hashes and matching GNU
build IDs instead of assuming build and installed bytes are identical.

After the focused checks pass, the plugin's generated install script updates
both normal library and plugin-directory copies without installing unrelated
systems. Run between measured jobs under the shared workstation lock:

```bash
cmake --build build/gz-sim8 \
  --target gz-sim8-scene-broadcaster-system INTEGRATION_scene_broadcaster_system -j2
cmake -DCMAKE_INSTALL_COMPONENT=Unspecified \
  -P build/gz-sim8/src/systems/scene_broadcaster/cmake_install.cmake
```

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
five seconds while initial state synchronization times out. That attempt
requires SIGTERM and remains a failed native result.
Its matrix stopped there; the remaining repetitions and uninstrumented controls
were not run in that population. Do not infer that SIGTERM caused destruction to progress: its
recorded return precedes the escalation.

A subsequent phase probe locates this wait in condition-variable destruction
while the live initial-state callback waits. Node deletion and ROS shutdown are
short; the initializer is detached and completion before interface destruction
is not established in that baseline. The ROS ownership correction now joins it;
the provider correction supplies wake/drain before protected-field teardown,
with passing focused verification. Existing
action handlers still require context shutdown before handler destruction.

With all three corrections integrated, controlled native phase probes pass
three repetitions before the adapter's blocking run and three after the outer
running transition. Each pending state callback returns before initializer join,
and join precedes context and interface destruction. No escalation, crash,
late handler creation or owned leftovers occur within the unchanged five-second
SIGINT allowance. The probes use phase-instrumented libraries and an empty
world. Separate GUI checks keep an already-ready provider alive through the
GUI verdict: three cancellations before application construction pass, but the
first event-loop-entry control requires SIGTERM. The provider remains responsive
and stops cleanly afterward. A separate call-through diagnostic establishes
that the real Qt quit call returns before the event loop starts, but the later
loop does not exit until SIGTERM. Qt 5's direct quit call does not retain that
pre-loop request; its [versioned implementation and API guidance](https://raw.githubusercontent.com/qt/qtbase/v5.15.13-lts-lgpl/src/corelib/kernel/qcoreapplication.cpp)
describe queuing the request for delivery after loop entry. A maintained GUI
correction remains pending before the complete public
startup/completion/cancellation/recovery route proceeds.
The [benchmark backlog](../target_distance_benchmarking/BACKLOG.md#benchmark-shutdown-qualification)
owns those remaining gates.

## Archived evidence

- [GUI construction controls and event-loop-entry failure](../../archive/engineering/2026-11-30-gazebo-gui-startup-cancellation.md)
- [Combined controlled native startup-cancellation checks](../../archive/engineering/2026-11-30-gazebo-combined-startup-cancellation.md)
- [Provider teardown proof and complete-timestamp control](../../archive/engineering/2026-11-30-gazebo-state-provider-shutdown.md)
- [ROS initializer ownership and focused regression proof](../../archive/engineering/2026-11-28-ros-gz-initializer-ownership.md)
- [Initial-state wait and initializer lifetime diagnosis](../../archive/engineering/2026-11-28-gazebo-state-sync-lifetime.md)
- [Core startup-stop proof and remaining native teardown failure](../../archive/engineering/2026-11-28-gazebo-startup-stop.md)
