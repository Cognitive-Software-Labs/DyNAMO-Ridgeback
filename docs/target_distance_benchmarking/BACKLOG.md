# Target-distance benchmarking backlog

This is the canonical list of open target-distance benchmarking work: replay
qualification, benchmark tooling, scenario certification, and controlled
estimator comparisons. Exploration evaluation and shared robot/deployment gaps
remain in the [project backlog](../BACKLOG.md).

Each item states the remaining gap and its completion criteria. Implemented
contracts belong in the [benchmark references](overview.md); detailed execution
procedures may live in linked plans. Completed evidence goes in the engineering
archive, and the closed item is removed. A deferred item or a linked proposal
is not approval to implement it.

## Layered replay validation

**Gap.** Baseline box/real-SlimSAM replay has
[qualified sampled parity and exact numeric repeats](unattended_qualification.md#replay-qualification-scope).
Candidate-cache, representative storage and scaling evidence remain incomplete.
The [profile reference](profiles.md)
owns the implemented contract.

The [sampled monocular capture plan](../plans/BENCHMARKING_sampled_monocular_capture.md)
defines the current handoff for collecting bounded stereo/monocular samples
during the 16 live qualification runs, with matching live references for later replay.
The [accepted isolated-condition pairs](semantics.md#accepted-isaac-repeatability-scope)
also supply the retained datasets tested offline. All three estimators pass
sampled event/trial parity across all four conditions after the
[scan-availability correction](profiles.md#sampled-window-capture).

**Remaining work.**

- Materialize a candidate checkpoint or changed segmentation parameter from
  that same capture, then reuse both baseline and candidate caches in a paired
  measurement sweep.
- Measure representative full-frame capture and cache sizes, encoding/decoding
  cost, materialization time, and peak RAM/VRAM.
- Verify sequential and parallel replay results agree; measure scaling and
  identify where additional workers stop helping.

**Constraints.** Preserve legacy measurement-replay compatibility, exact stamps,
and artifact lineage. Keep ground truth outside mask generation. Offline
measurements establish offline costs; whole-system performance claims require
live runs. Production default changes and additional replay profiles are outside
this assignment.

**Completion criteria.** Record revisions, commands, artifact hashes, parity
results, candidate comparison, storage/resource measurements, scaling, and
remaining limitations in a dated evidence record. Update maintained references
with demonstrated facts and remove this item only when the listed gates pass.

## Isaac qualification beyond isolated repeatability

**Status.** The [isolated-condition workflow](semantics.md#accepted-isaac-repeatability-scope)
is accepted for its preserved experimental build. It closes that repeatability
question; small RGB differences and the earlier proposed numerical alert limits
are not new blockers for it.

**Remaining scope.** Before extending acceptance to persistent multi-condition
sweeps, verify the transitions the chosen route actually uses. The
[P0 handoff's A5](../plans/handoffs/BENCHMARKING_isaac_fabric_leftover_p0_claude.md#7-acceptance-tests)
proposes a full four-condition pair; that exact matrix is not a universal tuning
prerequisite. Check cross-condition history, scene state,
persistent residue, repairs and per-instance outputs. The isolated pairs do not
exercise those transitions. Earlier P0 stress/control/persistent-injection tests
already have evidence; they are not wholly untested requirements.

A same-build, same-input Gazebo pair is required only before making controlled
backend-causal or equivalence claims; the existing historical comparison cannot
support those claims.

**Completion criteria.** For each proposed scope extension, preserve the exact
integrated build and matched inputs, execute its missing comparison, report
coverage/outcomes beside numeric differences, and record the owner's conclusion.
Replay,
[shutdown](#benchmark-shutdown-qualification), and
[geometry-dependent comparisons](#camera-geometry-benchmark-recertification)
retain their own completion criteria in this backlog.

## Hardware-bag experiment qualification

**Gap.** The [bridge tooling](hardware_bag_validation.md) completed the
48-arrangement, ten-path diagnostic. Final comparisons still need independently
reviewed target annotations/association, an agreed error and evaluation protocol,
and justified treatment of the existing reference uncertainty. Numerical return
rates include false objects and duplicate fragments and are not accuracy scores.

**Completion criteria.** Freeze annotation/matching and metric rules; retain
missed detections and explicit missing inputs; diagnose selection/depth behavior
from caches before agreed tuning/ablation; report per-configuration coverage and
reference-qualified accuracy with reproducible lineage. Group shared-reference
placements appropriately. Do not infer a re-recording need from model failures
or treat a review of existing measurement records as new physical evidence.
The diagnostic identified no new onsite requirement. Future live hardware
throughput/autonomy qualification remains separate.

## Camera-geometry benchmark recertification

**Status.** Certification is complete: `scene_audit` certifies every scene at
640x480 from the current description, Gazebo and Isaac agree statically on
camera pose, intrinsics, LiDAR pose and object geometry, and rendered depth
captures in both backends match the audit's masks.
[Scene certification](semantics.md#scene-certification) owns the method.

**Gap.** Benchmark results recorded before the 2026-10-29 scene recertification
predate the floor-standing assets and replaced `edge640_*` scenes. The accepted
isolated-condition captures provide repeatability evidence on the newer geometry,
but do not replace older accuracy results or complete the controlled isolation,
occlusion-attribution and model-throughput comparisons.
[BENCHMARKING — Geometry reruns](../plans/BENCHMARKING_geometry_reruns.md)
owns the order and preconditions.

**Completion criteria.** Rerun every benchmark whose inputs or measured
behavior depend on camera or LiDAR geometry or asset seating, in a
[qualified execution environment](running_benchmarks.md#qualified-execution-environments),
before quoting its numbers as current. Pointcloud was excluded from the
repeatability campaign; its rerun is conditional on reopening that scope.

**Context.** [Camera stack](../target_localization/camera_stack.md) and
[shared robot geometry](../robot/geometry.md).

## Isolation validation

**Gap.** 2D/3D recipes and current defaults are implemented, but the
2026-08-28 default/depth-gate transition and cross-recipe accuracy have not been
established by a controlled current comparison, especially with deep backgrounds.

**Completion criteria.** Fix one scenario YAML and revision; include clutter,
near occluders, long backgrounds, ranges, and viewpoints; compare registered
recipes and box/silhouette controls without regenerating scenes; record accuracy,
misses/coverage, runtime, memory, and parameters; include exploration only as a
qualitative follow-up. Treat a default change as a separate decision.

**Context.** [Projective-ranging isolation](../target_localization/projective_ranging.md#implemented-2d-recipes),
[euclidean-reconstruction isolation](../target_localization/euclidean_reconstruction.md#implemented-3d-recipes),
and the [candidate protocol](../do_not_try_again/foreground_isolation.md#evaluation-protocol).

## Occlusion characterization

**Gap.** Dedicated `interocc_*`, `objocc_*`, and `objpartial_*` scenes exist,
but current defaults have not first been characterized well enough to select a
recovery design. Recovery candidates remain deferred until this evidence
identifies the responsible failure boundaries.

**Completion criteria.** Run current defaults on the fixed occlusion families;
separate detector, segmentation, depth/scan availability, isolation, association,
and wrong-near estimates; identify which estimator/precision/scenes require
change; decide whether the failure merits a new recipe, a wrong-object guard, an
explicit occlusion reason, or no change. Only then approve a scoped implementation
and require non-occluded regression evidence.

**Context.** [Deferred recovery candidates](../do_not_try_again/occlusion_recovery.md),
[segmentation candidates](../do_not_try_again/segmentation.md), and the
[scenario gallery](benchmark_scenarios_v2_gallery.html).

## Combined segmentation and monocular-depth throughput

**Gap.** The combined SlimSAM/Depth-Anything path runs its models sequentially.
Timing diagnostics and the fourteen-configuration sweep exist, but a controlled
current comparison has not established whether this path keeps up or whether
concurrency is needed. This is an evidence gap, not a confirmed performance bug.

**Remaining work.** Execute the [BENCHMARKING — Combined-model throughput](../plans/BENCHMARKING_model_throughput.md):
compare neither model, each model alone, and both together over three process
replications, with a diagnostics-off/on control. Separate cold startup from
steady-state completion, latency, scored outcomes, and resource use.

**Completion criteria.** Preserve a reproducible evidence record and classify
whether the current path keeps up, has a cold-start issue, suffers warm overload,
or shows resource interaction. If results are inconclusive, retain the precise
unresolved measurement. If it keeps up, close this item without redesign. Only
a demonstrated bottleneck justifies proposing a separate concurrency experiment;
no production architecture change is included here.

## Live sweeps from the configurator

**Status and priority.** Cleanup ownership is fixed; live start, conflict
detection and supervision remain.

**Gap.** The configurator authors live sweeps but cannot start them. Live
conflict handling, progress and cancellation are not implemented or qualified.

**Remaining work.** Follow the [BENCHMARKING — Live configurator sweeps](../plans/BENCHMARKING_live_configurator_sweeps.md):
reuse the CLI dry-run estimate; show the actual child
renderer and qualification status; detect genuine conflicting runs; support live
start, progress, cancellation, and restart/reattachment through existing records.

**Completion criteria.** Demonstrate that a live sweep starts without killing
the configurator or unrelated processes, reports actual progress, reconnects
after browser/server restart, and cancels its owned processes cleanly. Verify
dry run has no launch/cleanup side effects and existing offline workflows remain
intact. Record the lifecycle evidence in the qualified environment and update
operator guidance. UI availability does not itself qualify benchmark results.

## Benchmark shutdown qualification

**Status.** Configuration-first ownership is implemented for single runs and
sweeps. The [shutdown plan](../plans/BENCHMARKING_shutdown_lifecycle.md) owns the
remaining qualification and dependency investigations.
The separate [sequential fixed-cache replay route](profiles.md#sequential-replay-lifecycle)
has offline lifecycle evidence for both simulator input origins; that result
does not close the live-owner or dependency checks below.

**Gap.** The RViz DDS unload crash has a reproduced view-controller ownership
defect and passing ownership regression. Its first traced active Isaac stop is
clean at the application boundary; the strict whole-process matrix stopped on
unexplained SDK startup exit/termination outcomes; environment-only Isaac
scan captures on 2026-10-25 also escalated to SIGTERM/SIGKILL after
`RUNNER EXIT` (`artifacts/benchmarks/ust10lx_review_20261025_base_39fb8c1/`).
The rare image-bridge teardown failure and safe provider destruction with
outstanding blocking scene requests also remain open. Application shutdown and complete SDK qualification are
separate outcomes.

The demonstrated Gazebo action-handler leak is corrected by the
[maintained dependency patch](../project/dependency_patches.md#ros_gz-simulation-handler-lifetime-patch),
with a failing-before/passing-after real-handler regression and a full-lab trace
showing native node/context release before middleware unload. Separate
GUI/server non-exits under intrusive process tracing remain open; capture the
blocked stacks without duplicating shutdown signals or extending deadlines.
The ordinary single-run route passes three normal and three active stops with
complete cleanup; this does not close the traced schedules or other entrypoints.
The interrupted readiness gate now returns 130 through `ros2 run`, cleans its
resources, and prevents downstream benchmark startup during shutdown; independent
CPU-only ROS and callback checks pass. The server's demonstrated stop-overwrite
defect has a [maintained correction and CPU regressions](../project/gazebo_startup_shutdown.md);
its core-only native probe needed SIGTERM after an initial-state sync/destruction
wait. Provider and initializer ownership corrections now pass the controlled
combined CPU schedules, three repetitions at each of two boundaries. GUI early stop and combined
public-route qualification remain open. Validate
the corrected startup route before advancing the
held pending-request, repeated-signal, child-death, Isaac and sweep edge cases. The
[readiness-gate plan](../plans/BENCHMARKING_readiness_gate_cancellation.md) and
[early-stop plan](../plans/BENCHMARKING_gazebo_early_stop.md) have separate agent
ownership; their shared build/live-test queue and combined acceptance live in
the [shutdown plan](../plans/BENCHMARKING_shutdown_lifecycle.md#parallel-work-and-integration).
Earlier active Isaac cancellation also retained
incomplete background rollback plus forced RViz teardown. Coordinated
[cleanup allowances and explicit cancellation-failure reporting](overview.md#shutdown-lifecycle)
are implemented. One full-lab active stop now completes cleanup and process teardown normally;
a controlled deletion failure independently propagates failure with clean
environment exit. Broader live validation and the earlier RViz hang remain open.
One valid normal Isaac
single run passes. The [lifecycle reference](overview.md#shutdown-lifecycle)
owns the scoped result; subsequent live cases were held at these failures.

**Completion criteria.** Preserve reproducible failing schedules and corrected
behavior for each remaining signature, then exercise startup, normal completion,
mid-trial cancellation, pending scene requests, repeated interrupts, and child
failure on both backends. Record child exits, escalation, cleanup outcomes, and
owned leftovers separately from saved measurements.

## Archived evidence

- [Gazebo startup-stop correction and retained native escalation](../../archive/engineering/2026-11-28-gazebo-startup-stop.md)
- [Readiness cancellation and guarded startup proof](../../archive/engineering/2026-11-27-readiness-cancellation.md)
- [Startup-cancellation failures without tracing, clean recovery and held matrix](../../archive/engineering/2026-11-27-live-startup-cancellation.md)

- [Gazebo action-handler patch, scoped six-run validation and remaining traced non-exits](../../archive/engineering/2026-11-26-gazebo-handler-lifetime.md)

- [Isaac cleanup allowance and cancellation-failure regression checks](../../archive/engineering/2026-11-26-isaac-cleanup-timeout-and-failure-reporting.md)
- [Gazebo normal-shutdown stack, verified loaded patches, and shared-host observations](../../archive/engineering/2026-11-26-gazebo-shutdown-debugger.md)

- [Live lifecycle checks: normal Gazebo teardown failure and partial Isaac coverage](../../archive/engineering/2026-11-22-live-lifecycle-checks.md)
- [Baseline offline requalification: full sampled parity and exact cached repeats](../../archive/engineering/2026-11-22-isaac-offline-replay-requalification.md)
- [Initial offline replay and polar scan-availability regression](../../archive/engineering/2026-11-21-isaac-offline-replay-qualification.md)
- [Isolated-condition repeatability, acceptance and coverage audit](../../archive/engineering/2026-11-21-isaac-condition-repeatability.md)
- [Gazebo and Isaac backend qualification](../../archive/engineering/2026-10-26-benchmark-gazebo-isaac-qualification.md)
- [Scene recertification for the current camera](../../archive/engineering/2026-10-29-scene-recertification.md)
- [Layered replay implementation and preliminary storage evidence](../../archive/engineering/layered_replay_implementation_validation.md)
