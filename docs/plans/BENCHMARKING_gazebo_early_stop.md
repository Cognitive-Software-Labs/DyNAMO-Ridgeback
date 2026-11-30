# BENCHMARKING — Gazebo early-stop intent and initialization

Status: **in progress; core, provider and ROS ownership corrections implemented; controlled CPU startup checks pass**. The
[maintained startup patch](../project/gazebo_startup_shutdown.md) owns the
implemented contract and focused CPU proof. GUI early stop and combined live
qualification remain open. The core-only probe required SIGTERM after a
state-sync/destruction wait; the integrated phase probes now pass three
repetitions at each server boundary. Three GUI construction controls pass;
the first event-loop-entry control needs SIGTERM while its provider remains
responsive. Further GUI acceptance and full public checks remain held.
This is agent B's bounded investigation plan under the
[shutdown lifecycle plan](BENCHMARKING_shutdown_lifecycle.md).
Agent A separately owns [readiness-gate cancellation](BENCHMARKING_readiness_gate_cancellation.md).
The parent coordinates integration and the held live qualification matrix.

## Contract and evidence boundary

A deliberate startup cancellation must remain effective across server and GUI
initialization. Both processes must stop within existing budgets without
unexpected escalation, crash or owned leftovers. A clean recovery must remain
possible. Preserve normal completion and active-cancellation behavior.

The retained startup schedule fails before scene operations or capture:
configuration-before-environment ordering holds, but server and GUI require
launch-internal SIGTERM after their five-second SIGINT grace. The readiness
gate's independent status 254 is corrected by A. The existing handler-lifetime
correction remains applied; these are different failure boundaries.

Native phase probes demonstrate completed server stop intent being overwritten
both before blocking `Run()` and inside the runner startup boundary. The
maintained patch preserves process termination across both transitions while
keeping ordinary API stop/restart available; focused CPU regressions pass.
The core-only corrected native probe returns from `Run` immediately, but
destruction takes about five seconds while state synchronization times out and
requires SIGTERM. Provider and initializer ownership corrections now pass the
controlled combined server schedules within the unchanged grace. Full public
startup and normal/active/recovery controls still require separate validation.
The GUI event-loop-entry schedule now reproduces a non-exit with a responsive
provider. A separate diagnostic now establishes real Qt quit return before
loop entry while the later loop still needs SIGTERM; retaining this early quit
request is the next correction.
Preserve the distinction from the older traced
steady-state non-exits. Dated details remain in archived evidence below.

## Ownership and parallel work

| Owner | Responsibility |
|---|---|
| B | Gazebo SceneBroadcaster state-callback cancellation/drain patch and its focused proof in a private gz-sim clone |
| A | Completed readiness correction; ROS initializer ownership/stop/join patch and focused proof in a separate private ros_gz clone |
| Parent/integration owner | Shared checker mappings, dependency documentation, current references, archive/index, integrated build and combined validation |

B owns the pinned `src/gz-sim` correction; A owns the pinned `src/ros_gz`
initializer correction. Neither edits the other's product source. A backend
Gazebo launch change is in scope only
if evidence places the defect there. Preserve other workers' edits, nested
patches, retained captures and jobs. Coordinate any additional shared-file need
with the parent before editing; do not expand into estimator or model changes.

Follow the parent's [parallel-work and integration protocol](BENCHMARKING_shutdown_lifecycle.md#parallel-work-and-integration).
Offline reading, patch preparation and lightweight CPU unit work may proceed
alongside A only with isolated source/build/install and private outputs. Live
probes, workstation builds and heavy CPU tests require the parent's serialized
slot, workstation flock and fresh host/domain checks. Preserve other jobs and retained evidence;
do not mutate the source/install of a measured run. Keep ROS/Gazebo identities
isolated and retain namespace, simulated time and TF remaps.

## Phase 1: freeze the failing schedule

1. Reuse the retained startup trigger, terminal behavior and signal-observation
   control with the full workload unchanged. Preserve the excluded recursive
   observer attempt as probe failure; do not use its result as a product verdict.
2. Freeze full root/dependency revisions, patches, executable/library hashes,
   job arguments, scenario/model identities and selected search-path environment.
   Verify live executable and loaded-object paths rather than source alone.
3. Declare attempts, phase triggers, existing product deadlines, outer watchdog
   and escalation reserves before launch. Give each attempt a fresh directory
   under `artifacts/benchmarks/`; retain failures and incomplete probes.
4. Track owned PID creation identities, descendants and sessions, native child
   exits and internal/outer escalation separately. Confirm that a single intended
   signal reaches its target; record request, receipt and callback execution.
5. Confirm no scene operation or capture starts before the early-stop trigger.
   Do not interpret absent entities from a dead provider as verified rollback.

## Phase 2: distinguish the mechanisms

Use bounded lightweight phase records first. Avoid a timing-heavy debugger
until the records identify a missing transition or a blocking boundary.
Instrument monotonically timestamped process/thread identities and these phases:

- Server construction, signal callback registration/readiness, signal request
  and receipt, stop callback entry/return, `running` transitions, `RunOnce`,
  interface initialization, blocking `Run` entry/return and destruction.
- GUI construction, signal callback registration/readiness and receipt, quit
  request/dispatch, main-window/plugin initialization, event-loop entry/return
  and destruction. Record server availability throughout the GUI-only probe.

Run the smallest relevant populations in this order, in separate live slots:

1. Server-only startup with its real initialization path; trigger before and
   after the suspect stop/run transition using phase events, not guessed sleeps.
2. GUI startup against an already-ready owned provider kept alive until the
   GUI verdict. This separates GUI early-quit handling from provider startup.
3. The frozen full public job, retaining A's readiness failure as an independent
   status until integration. Match each process result to the isolated proof.

Distinguish missing signal delivery, unregistered callbacks, ignored or
subsequently overwritten stop intent, blocking initialization and a quit request
that never survives entry into the GUI event loop. A delayed log alone does not
prove any one mechanism. State evidence that falsifies competing explanations.

If a process blocks, capture its stack only through an owned PID plus verified
creation identity. Bound attachment/collection and cleanup; do not change global
ptrace or core settings. Avoid debugger forwarding that duplicates the owner's
shutdown signal. Record debugger/tracer perturbation and compare with the
untraced control. A failed attach or a non-reproducing retry is not a diagnosis.

## Phase 3: smallest supported correction

The state-sync diagnostic identifies two implemented ownership corrections.
The provider's [callback ownership correction](../project/gazebo_startup_shutdown.md#provider-callback-ownership),
`gz_sim_scene_state_shutdown.patch`, follows the Sensors and process-signal patches.
It wakes and drains the state callback before CV/message/mutex destruction, preserving
normal state requests and ordinary timeouts. The companion
`ros_gz_sim_initialization_shutdown.patch`, after the existing three ros_gz patches,
is implemented with [11 passing focused cases](../project/gazebo_startup_shutdown.md#ros-initializer-ownership):
request initialization stop, destroy the provider so pending requests can return,
join the initializer, shut down ROS context, then destroy interfaces/handlers.
Do not join before a blocked provider request can return. Preserve the existing
context-before-action-handler-destruction contract and logged-only initializer
error policy; no new process-status API belongs to these ownership fixes.

Prepare source and lightweight tests in parallel. Serialize all compilations,
builds and live checks. Component proof is independent; combined native
acceptance requires both corrections. A new helper's absence on the baseline
is not a behavioral red test; retain the demonstrated native failure and prove
the production primitive and owner wiring rather than a copied protocol.

Require a reproducible failing phase schedule and a credible ownership/state
mechanism before proposing a change. Prefer a deterministic CPU regression for
the lost-state transition when feasible; preserve an integration reproducer for
rendering/GUI boundaries that cannot be represented faithfully without them.
A supported correction must retain process-termination intent through the
identified phase without starting work after cancellation. B must distinguish
that intent from a deliberate API `Stop()` followed by `Run()`: inspect the
supported restart contract and preserve it with a focused regression. A globally
sticky `ServerPrivate` stop flag must not silently disable intentional restart.

Keep dependency changes as maintained root patches on the existing pinned
commits, following [dependency management](../project/dependencies.md) and the
[patch inventory](../project/dependency_patches.md). Preserve the Sensors,
bridge/image, scene-state and handler-lifetime patches in their existing order.
Propose a new stacked patch only after the proof; the integration owner owns
its `tools/check_dependencies` registration and dependency documentation.

Prove clean application, exact combined diff, idempotence, reverse of the newest
patch and reapplication in a disposable pinned checkout. Run the dependency
checker before builds. Rebuild affected executables/libraries, verify actual
installed/loaded identities and run graphify after product-code changes through
the integration owner. Do not change pins, drivers, global ptrace policy or
watchdog budgets; longer timeouts are not a blanket correction.

## Phase 4: B acceptance and combined validation

Declare three repetitions of each affected early-stop schedule after correction,
including boundaries before and after callback/event-loop readiness and repeated
stop requests. Preserve the standard normal-stop and active-cancellation
regressions plus a fresh normal recovery. Repeated stop requests during process
termination and an intentional API stop/restart are separate test populations.
Preserve supported API restart behavior; do not broaden to the held matrix
automatically.

For B, require native server/GUI exit and liveness results within unchanged
budgets, with no unexpected TERM/KILL, crash or leftovers. A wrapper status 1
caused by A's unchanged gate 254 does not by itself disprove B's native fix.
Equally, clean native exits do not qualify the combined public route.

After A and B candidates are reviewed, the parent freezes one integrated build
and serializes combined checks: gate 130 is accepted only during deliberate
cancellation; stopping cannot start measurement workers; server/GUI exit within
existing budgets; early cancellation creates no benchmark entities; public
status is 0 and owned processes are absent. Repeat normal completion, active
cancellation and recovery, confirming target/background absence while the
provider still answers whenever entities were created.

## Deliverables and stop condition

Deliver the phase timeline, frozen probe/input/build identities, failed and
corrected schedules, native exit/escalation/leftover receipts and any supported
patch candidate with tests and rollback proof. The parent updates the canonical
[shutdown reference](../target_distance_benchmarking/overview.md#shutdown-lifecycle)
and [backlog](../target_distance_benchmarking/BACKLOG.md#benchmark-shutdown-qualification)
with the durable result; dated measurements belong in a new evidence record.
Investigation can finish with a mechanism-backed candidate or a precise,
reproducible blocker. Full qualification requires the combined gates above;
never report an untested correction or held case as an all-clear.

## Archived evidence

- [GUI construction controls and event-loop-entry failure](../../archive/engineering/2026-11-30-gazebo-gui-startup-cancellation.md)
- [Combined controlled native startup-cancellation checks](../../archive/engineering/2026-11-30-gazebo-combined-startup-cancellation.md)
- [State callback and initializer lifetime diagnosis](../../archive/engineering/2026-11-28-gazebo-state-sync-lifetime.md)
- [Core startup-stop correction and separate native teardown failure](../../archive/engineering/2026-11-28-gazebo-startup-stop.md)
- [Untraced startup-cancellation failure and normal recovery](../../archive/engineering/2026-11-27-live-startup-cancellation.md)
- [Handler-lifetime correction and remaining traced non-exits](../../archive/engineering/2026-11-26-gazebo-handler-lifetime.md)
