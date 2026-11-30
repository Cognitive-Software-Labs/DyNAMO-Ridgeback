# BENCHMARKING — Shutdown lifecycle and crash qualification

Status: **in progress**. The user approved this investigation and implementation
on 2026-10-23. The [benchmarking backlog](../target_distance_benchmarking/BACKLOG.md#benchmark-shutdown-qualification)
owns the remaining gap; the [technical contract](../target_distance_benchmarking/overview.md#shutdown-lifecycle)
owns implemented behavior.

## Established boundary

The public one-worker fixed-cache offline replay route has separate
[lifecycle coverage and output limits](../target_distance_benchmarking/profiles.md#sequential-replay-lifecycle)
for retained Gazebo and Isaac inputs. The remaining live owner/provider work
below is not a prerequisite already exercised by that offline result.

The single-run compatibility wrapper originally placed configuration and
environment in one foreground process group. An interrupt asked the client to
roll back while stopping its provider. Physics-only real Gazebo probes reproduced
unconfirmed cleanup and a native `Broken promise` abort. Configuration-first
ordering and the new product supervisor both confirmed cleanup before provider
stop. The owned Gazebo core confirms `BlockingServiceHandler<RemoveCommand>`
rethrowing the broken promise from `future.get()` during ROS service execution.
Detailed populations and limits belong in the dated evidence record.

The maintained RViz Image subscription patch addresses a separately reproduced
abort. Full active Isaac cancellation reproduced the late DDS unload crash with
that patch loaded: a DDS thread executed an address whose library mapping had
already disappeared. The core also retained an unparented RViz view manager and
its current controller. Their reset-time service provides a concrete path for
retaining the ROS node. A focused ownership regression fails before correction
and passes after it, including release of the observed `NodeBase`. The first
traced full-workload cancellation exits RViz and its application owner cleanly,
but the strict whole-process matrix stopped on two SDK startup outcomes: a
driver-feature updater exited 1, and the SDK killed a forked child before the
operator interrupt. Neither is established as an expected status. This is not
full SDK qualification. Standalone synthetic traffic, simulated-time controls,
and environment-only tests cover different populations.

The separate real sweep cancellation confirms clean configuration-before-
environment teardown and no leftovers. Its stricter full-workload audit remains
unqualified: the same SDK startup outcomes recur, and capture-truth freshness at
the interrupt misses the declared threshold. Preserve that distinction when
extending the matrix; ordered cleanup evidence does not establish every workload
gate.

The lab-workload single-run checks have a passing ordinary Isaac completion.
The earlier normal Gazebo SIGSEGV has a demonstrated action-handler ownership
defect and maintained correction; its node/context release is verified in the
full workload. Separate traced GUI/server non-exits remain open. Earlier active
Isaac cancellation retained forced RViz teardown and incomplete rollback; the
coordinated cleanup allowance and failure reporting are implemented and have
scoped live validation. The [technical reference](../target_distance_benchmarking/overview.md#shutdown-lifecycle)
owns the current coverage and links the retained attempts, including excluded
harness failures. The remaining live matrices are held at these failures.

## Parallel work and integration

Two agents address the remaining ownership failures with separate source
boundaries. Their component verdicts are independent; clean native startup
cancellation requires both corrections as well as the implemented core/gate fixes.

| Owner | Assignment | Source boundary |
|---|---|---|
| Agent A | Completed [readiness correction](BENCHMARKING_readiness_gate_cancellation.md); implemented [ROS initializer lifetime](BENCHMARKING_gazebo_early_stop.md#phase-3-smallest-supported-correction), combined validation pending | Separate pinned ros_gz clone: owned initializer, stop/join/owner order and focused tests |
| Agent B | Implemented [Gazebo state-callback teardown](BENCHMARKING_gazebo_early_stop.md#phase-3-smallest-supported-correction) with focused proof | Separate pinned gz-sim clone: SceneBroadcaster cancellation/drain and focused tests |
| Integration owner | Combine reviewed changes and qualify the complete route | Shared dependency registration, build/install outputs, current references, backlog and archived evidence |

Use separate worktrees or disposable dependency clones for implementation and
private build/install directories. Imported Git-ignored dependency checkouts
do not appear automatically in a worktree: reproduce their exact pinned patch
stack in B's own clone. Treat another agent's source and install as read-only.
Never revert their edits or modify a checkout/install frozen for a measured run.

Source reading, patch preparation and lightweight isolated CPU-only unit tests
can proceed in parallel. Builds and heavy CPU tests on the measured workstation
also consume its resources even with private output paths; run them elsewhere
or in the same exclusive queue as live ROS integration and simulator/GPU tests.
All such workstation jobs use
`artifacts/benchmarks/.qualification-workstation.lock`. Recheck host load,
GPU/render access and domain availability for each live slot. Use dedicated
ROS domains, Gazebo partitions and evidence directories. Preserve other users'
jobs; sweep validation uses `--skip-preflight-cleanup` rather than broad cleanup.

The readiness gate already has independent exit/cleanup and guarded-startup
proof. A now proves initializer ownership, stop/join and owner teardown order;
B proves cancellation and lifetime-safe drain of provider state callbacks.
Neither new component proof alone qualifies the complete native application.
The integrated controlled server phase checks now pass at both startup
boundaries. Retain the failed core-only state-sync schedule; GUI and frozen
full public-route validation remain prerequisites to the remaining matrices.

The integration owner then applies both reviewed changes between runs, verifies
the exact dependency stack, builds affected packages and freezes source,
installed executable/library and probe hashes. Repeat the original untraced
startup trigger at least twice, plus a later startup-phase stop, a normal job,
an active cancellation and a fresh recovery. Require the gate's explicit
cancellation outcome, no new measurement workers after shutdown begins, no
unexpected child failure or SIGTERM/SIGKILL escalation, public clean-cancellation
status, and no owned leftovers. Confirm actual entity absence when entities
were created; record no spawn requests when cancellation precedes scene setup.

Preserve every attempt and stop the integration matrix at the first unexpected
result. Resume the held lifecycle cases only after this startup boundary passes.
These shutdown corrections do not themselves require a full repeatability
rerun; review affected qualification if investigation changes normal acquisition,
rendering, physics or measurement behavior.

## Remaining execution

- Validate the integrated [readiness-gate correction](BENCHMARKING_readiness_gate_cancellation.md)
  with the [Gazebo early-stop investigation](BENCHMARKING_gazebo_early_stop.md)
  under the parallel-work protocol above. Gate cancellation now returns 130
  without downstream startup; the controlled combined server schedules pass.
  The remaining edge-case matrix stays held until combined startup validation
  passes; the preceding implementation has a passing fresh normal recovery.
  The server's stop-overwrite mechanism now has a
  [maintained correction and focused CPU proof](../project/gazebo_startup_shutdown.md).
  The core-only native probe required SIGTERM after initial-state destruction;
  provider drain and initializer ownership now pass the controlled CPU rerun.
  GUI early-stop
  diagnosis and full-route validation remain open.
- Capture the blocked GUI/server stacks for the separate Gazebo non-exits
  observed under intrusive native tracing. The action-handler ownership leak
  is corrected; preserve that result separately from stop schedules needing
  TERM/KILL. Compare the same workload with and without tracing, retain every
  failed attempt, and validate supported corrections on normal completion and
  active cancellation before broadening.
- Diagnose active RViz non-exit before resuming the held matrices. Extend the
  remaining live cases to the validated
  [coordinated cleanup allowances and cancellation-failure reporting](../target_distance_benchmarking/overview.md#shutdown-lifecycle)
  on the expanded lab workload. Target and background share a deadline; preserve
  failure records and distinguish an unconfirmed removal from a measured
  surviving entity. A longer allowance does not resolve the separate RViz hang.
- Preserve exact source patches, probe inputs, dependency pins, loaded objects,
  versions, commands, child statuses, escalation, and owned-session checks for
  final qualification runs. Keep failed startup and debugging attempts separate.
- Exercise the single-run owner and sweep on both backends: normal completion,
  inspection, active cancellation, pending spawn/delete, repeated signals,
  startup failure, and unexpected child death. Confirm scene absence while the
  provider is still alive, not from a failed query during teardown.
- Extend the demonstrated view-manager correction across the remaining full
  workload and entrypoint populations. Repeat active Isaac cancellation
  with the actual node-scoped simulated-time parameter, namespace, and TF remaps.
  Preserve loaded-library paths and complete process outcomes. A clean ownership
  test alone cannot qualify the full workload.
- Establish callback quiescence before direct Gazebo provider destruction.
  The native stack identifies the pending remove promise, while source shows raw
  callback targets can outlive deregistration. Catching `future_error` alone does
  not establish safe lifetime. Retaining server/interfaces until the standalone
  ROS executor returns is a source-backed candidate, not a validated correction;
  component unload needs its own proof. Ordered application shutdown does not
  establish safe direct interruption.
- Give the recorded rare image-bridge residual its own reproducer and failure
  classification. A clean mini sweep cannot close that signature.
- Verify SDK helpers in separate process groups remain in their launch's owned
  session and are accounted for. Escalation or an unexplained helper exit must
  remain visible rather than being equated with clean launch-child status.
- Identify the pre-interrupt SDK child termination and
  `nvidia-ngx-updater -api update ... -feature dlssg` exit 1. Preserve startup and
  shutdown verdicts separately; do not waive these outcomes to make the matrix
  pass. No driver change is part of the implemented fixes.

## Completion condition

Each remaining signature has a preserved failing schedule and a mechanism-backed
correction, or a precise independently actionable blocker. Repeat counts and
conditions are declared before comparisons; retain every attempt. Both public
entrypoints report failed lifecycle outcomes even when valid measurements exist.
No forced escalation, unexplained child crash, or living owned session member
counts as a clean ordinary stop. Full matched benchmark accuracy acceptance stays
separate from this lifecycle investigation.
