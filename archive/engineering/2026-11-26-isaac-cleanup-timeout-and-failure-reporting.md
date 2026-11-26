# Isaac cancellation cleanup allowance and failure propagation

Recorded dates: 2026-11-26
Tested revisions: `39ca38cd0b61aaf9eac683ffd85b9d3f6947551d`
Provenance: partial

## Result

The fixed-timeout correction completed one full-background active cancellation
and correctly rejected one separately injected cleanup failure through the
public benchmark launch. No progress-monitoring watchdog was added.

| Declared real-job case | Target rollback | Background rollback | Runner exit | Public exit | RViz / Isaac SDK | Escalation / owned leftovers |
|---|---|---|---:|---:|---|---|
| Active cancellation, one attempt | 1 removal, zero failures | 46 removals, zero failures | 130, expected cancellation | 0 | Both exited normally | None / none |
| Active cancellation with one injected owned-background deletion failure, one attempt | 1 removal, zero failures | 45 successful removals, 1 explicit failure | 1 | 1 | Both exited normally | None / none |

These are tests of cancellation and failure handling, not ordinary completed
measurement jobs. Neither produced a completed `run.json`. The intentionally
failed job remains an injected failure; its correct handling passed.

The target plus background rollback took 26.874 seconds in the clean attempt,
well beyond the previous four-second background allowance. Both rollback
phases received the exact same deadline. Controller-measured time from the
stop request to public exit was 36.815 seconds. The injected-failure attempt
took 24.311 seconds for target/background rollback and 32.683 seconds to stop.
These durations are observed single attempts, not performance limits or
population estimates.

The earlier
[incomplete cleanup and forced RViz termination](2026-11-22-live-lifecycle-checks.md)
remain preserved. RViz did not reproduce its hang in these two attempts;
this does not identify or prove correction of that separate native defect.

## Correction and rationale

The old interrupted-background path had a four-second allowance even though
normal removal of the expanded lab layout took roughly 20 seconds. It also
logged failed/skipped removals but returned ordinary cancellation status 130,
which the owners deliberately accept while stopping. In the earlier active
case, forced RViz teardown caused public failure; cleanup incompleteness alone
did not have a distinct propagated failure outcome.

The tested correction gives Isaac a shared 60-second target/background and
remaining return-home allowance, a 10-second service-reply cap, 70 seconds
before the runner launch escalates, and an 80-second configuration-owner grace.
The outer public supervisor allowance also accounts for that configuration
grace, the separately stopped environment, and finalization reserves. Gazebo
retains its 4/2/5/20-second timing values. The environment's existing stop
allowances, including RViz's escalation settings, were not extended.

This is one fixed cancellation deadline per scene client/run. Nested cleanup
does not restart it, and a responsive job ends as soon as verified deletion and
remaining cleanup finish. An unanswered service call is still bounded by its
reply cap. No heartbeat, progress-based deadline extension, worker pool or
new experiment axis was introduced.

Failed cleanup under either an operator interrupt or external ROS shutdown
retains individual error notes and raises a distinct interrupted-cleanup
outcome. The runner converts it to exit 1. Clean cancellation retains 130.
The configuration launch and single-run/sweep owners therefore distinguish
failed cleanup from expected cancellation even when the environment exits
normally. The typed outcome also survives a failed target rollback followed
by successful background removal.

The [fixed policy](https://github.com/Cognitive-Software-Labs/DyNAMO-Ridgeback/blob/39ca38cd0b61aaf9eac683ffd85b9d3f6947551d/src/ridgeback_autonomy/ridgeback_autonomy/benchmarking/shutdown_policy.py),
[scene client](https://github.com/Cognitive-Software-Labs/DyNAMO-Ridgeback/blob/39ca38cd0b61aaf9eac683ffd85b9d3f6947551d/src/ridgeback_autonomy/ridgeback_autonomy/benchmarking/scene_control.py)
and [runner](https://github.com/Cognitive-Software-Labs/DyNAMO-Ridgeback/blob/39ca38cd0b61aaf9eac683ffd85b9d3f6947551d/src/ridgeback_autonomy/ridgeback_autonomy/benchmarking/target_distance_benchmark_runner_node.py)
are preserved at the tested revision. The durable evidence includes the exact
source/documentation patch from base
`a55c68abb27dc2ddf3257fd34f9a5975b5356af3`.

## Workload and triggers

Both attempts used the public
`ros2 launch ridgeback_autonomy target_distance_benchmark.launch.py` route,
one heavy job at a time under the workstation lock, ROS domain 93,
`r100_0001`, simulated time and namespaced TF remaps. The workload was the
retained full scenario restricted to `single_facing_03`, `lab` with its initial
47 props, 640x480, one repetition, box/stereo and all three mask estimators.
That scene removes `c_chair_a` before capture, leaving 46 background props plus
the target at cancellation. GUI/RViz, overlays, video and detector/depth
diagnostics remained enabled. Settle/capture were 2/10 seconds.

OWL remained `google/owlv2-base-patch16-ensemble`, label `humanoid robot`,
threshold 0.30 and configured 10 Hz. Isaac used windowed deterministic
PathTracing, AA 0 and ideal stereo depth. GPU rendering was verified on xrdp
display `:10.0`; no competing heavy simulator/GPU job was observed in preflight.
No estimator, model, driver, background or dependency patch was changed.

Each cancellation followed a returned active measurement callback with nonzero
count, and signaled only the newly created public foreground group. Native
traces retain signal delivery and all process/thread creation/exit evidence.
Scene-client observation recorded each rollback's names, deadline and failures.
The clean case has successful absence queries for every tracked target and
remaining prop while the provider was still running.

For the reporting regression, the receiving agent separately declared one
injection at the real scene client's deletion boundary: deleting owned
`_bg_e_door` during rollback raised an explicit `SceneControlError` before that
request was sent. Provider service readiness was true and all other removal
calls used the actual simulator. The test does not claim a native provider
failure or a measured count of surviving entities. The failed removal was
reported before environment stop, and public exit 1 was attributable to the
failed configuration while RViz and the SDK exited normally.

The test controller's overall job bound was 900 seconds, with a 360-second
post-interrupt allowance and final termination reserves. This pre-existing
external test guard was sized above the product's coordinated shutdown limits;
it was not a new product watchdog. No controller or launch-internal escalation
occurred. Native helper SIGINT exits followed owner shutdown and are retained
separately from ordinary interpreter exits.

## Verification and preserved evidence

A regression first reproduced the inconsistency: incomplete background cleanup
returned 130 when failure 1 was required, while ordinary completion and clean
cancellation retained their expected outcomes. Focused tests then covered:

- full lab removal taking more than four seconds;
- one shared deadline across nested target/background cleanup;
- bounded waiting for an unresponsive provider;
- operator and external-shutdown failure reporting;
- preservation of target failure through later successful background removal;
- runner/outer launch grace and both single-run/sweep owner outcomes;
- ordinary fixed-cache replay import and atomic output behavior.

The 260-test focused gate passed, followed by narrower checks including the
additional regressions. The follow-up counts overlap and are not added as
independent tests. Dependency checks passed; the autonomy package was rebuilt
and the copied installed runner matched source SHA-256
`a8b2ac5ce18ef82cc320cc3afbc8a1699fc598d9005ce24d0f85e3268ecebe71`.
Graphify was rebuilt. Current-page documentation checks passed; the complete
checker retained the six pre-existing ignored private thesis-plan issues.

Runtime root: `artifacts/benchmarks/isaac_cleanup_fix_20261126/`.
The [compact evidence](assets/isaac_cleanup_fix_20261126/evidence.json) inventories
both attempts and hashes the [full snapshot](assets/isaac_cleanup_fix_20261126/evidence_full.json.gz)
and their compressed native traces. The full snapshot preserves exact public
commands/environment, source/install identities, controller and observer
versions, console/native outcomes, loaded maps, rollback timing, injected fault,
source patch, red/green regressions, build and dependency checks.

Original driver invocations, in the sourced ROS/workspace environment:

```bash
PYTHONDONTWRITEBYTECODE=1 python3 artifacts/benchmarks/isaac_cleanup_fix_20261126/run_live.py isaac active_cancel
PYTHONDONTWRITEBYTECODE=1 python3 artifacts/benchmarks/isaac_cleanup_fix_20261126/run_live.py isaac cleanup_failure
```

The first used the preserved `run_live_positive.py`/`observer_positive.py`
contents; the second used the separately frozen failure-injection versions.
Restore the receipt-matching pair into a fresh evidence root for reproduction;
existing attempt directories refuse overwrite. Do not rerun into old output.

All frozen product source and installed identities verified unchanged within
each attempt. All 440 original offline capture/cache files still match their
earlier hashes. A final full-host process/GPU check found no owned simulator or
regression process and no GPU compute application. The original failed attempts
and retained worktree were preserved.

Provenance remains partial: large model/SDK/binary environments, runtime videos
and all temporary launch parameter files are not vendored. Original outputs
remain local. Controller signal timestamps are monitor-loop snapshots; native
delivery timestamps are authoritative for ordering.

## Scope

The requested fixed-timeout and failure-reporting corrections are implemented
and supported by these two real-job cases and focused regressions. This is not
full live qualification: the earlier RViz hang, Gazebo/DDS teardown failure,
other mask/depth conditions, pending spawn/delete, repeated live interrupts,
startup/SDK signatures, child-death and sweep/restart populations retain their
own unexecuted or unresolved scope. No parameter tuning or hardware operation
was part of this work.
