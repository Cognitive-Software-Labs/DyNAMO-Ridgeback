# Target-distance benchmarking

What the benchmark is, what it compares, and what it may not be used to claim.
To start a run, see [running benchmarks](running_benchmarks.md).

## Purpose and scope

The benchmark compares independent target-localization estimators on fixed
spawned target instances in `target_distance_calibration`. It runs on Gazebo or
Isaac Sim, selected with `backend:=gz|isaac`, from the same scenario file.
Unitree G1 is the current scenario asset; reusable perception and benchmark
APIs use target names. It measures simulator ground-truth accuracy,
misses/coverage, and run provenance. It is not hardware validation, it never
substitutes one estimator for another, and one simulator's results do not stand
in for the other's (see [semantics](semantics.md#simulator-assets-and-cross-simulator-comparison)).

## Supported estimators and axes

Public estimator keys, in canonical order:

- `pointcloud` — organized `PointCloud2` input;
- `projective_ranging` — mask plus aligned depth, image-domain reduction;
- `euclidean_reconstruction` — mask plus aligned depth, point-domain reduction;
- `polar_profiling` — mask plus projected planar scan.

`estimators:=all` is the default. A subset launches only required measurement
nodes and disables unselected branches. Mask estimators expose `mask_gate`
(`box` default, or `silhouette`). Depth paths additionally expose `depth_source`
and registered `isolation_2d`/`isolation_3d` recipes; silhouette depth paths
bypass rect isolation. Polar is independent of depth source; pointcloud has its
own source. Output names include only axes that actually executed.

Which of these axes a given run may vary depends on the profile, and which
estimators it may select depends on the profile and on the evidence named — see
[profiles](profiles.md).

The root README owns complete build/run instructions. Main launch:
[`target_distance_benchmark.launch.py`](../../src/ridgeback_autonomy/launch/target_distance_benchmark.launch.py);
its layers and arguments are in [launch arguments](launch_arguments.md).

## Shutdown lifecycle

The single-run wrapper and sweep own configuration and environment launches in
separate sessions. The configuration must settle scene requests and attempt
rollback before its environment is stopped; keeping only the client's ROS
context alive is insufficient if the provider has already stopped stepping.

```mermaid
flowchart LR
    A[Cancel received by owner] --> B[Stop configuration]
    B --> C[Settle requests and clean scene while provider runs]
    C --> D[Record outcome and finish workers or recording]
    D --> E[Stop environment and its SDK helpers]
    E --> F[Verify owned session has no living processes]
```

Normal completion retains the configuration and environment for inspection when
`shutdown_on_complete=false`. With `true`, configuration completion closes the
environment. Existing layer readiness gates still control startup. Repeated
interrupts during cleanup are coalesced; cleanup failure remains a failure, and
the owner still attempts bounded environment cleanup.

The benchmark readiness gate releases its node/context and returns 130 on
interruption or external ROS shutdown. Readiness and the existing warn-and-proceed
timeout return 0; genuine errors remain failures. Downstream benchmark workers
start only after status 0 while the launch is running, with shutdown checked
again when the deferred startup action executes. Status 254 remains an error.

Cancellation uses one fixed wall-time allowance shared by target, background
and remaining return-home cleanup. Each deletion still requires a successful
absence query; cleanup ends as soon as the work finishes. The configuration
launch and its owner allow additional time for finalization and escalation:

| Backend | Cleanup allowance | Service-reply cap during cleanup | Runner launch SIGTERM grace | Configuration owner SIGINT grace |
|---|---:|---:|---:|---:|
| Gazebo | 4 s | 2 s | 5 s | 20 s |
| Isaac | 60 s | 10 s | 70 s | 80 s |

The public single-run wrapper also derives its supervisor allowance from both
ordered groups and their recording/termination reserves. The persistent
environment keeps its existing stop allowance. These are fixed deadlines,
not a progress-monitoring watchdog. If a service stops answering, its reply
cap bounds the wait even when the overall cleanup allowance is longer.

Successful cancellation returns the runner's expected status 130. Failed or
skipped scene/background cleanup during cancellation preserves the individual
error notes but returns failure status 1, which the configuration launch and
single-run/sweep owners propagate independently of RViz or SDK outcomes.

Ownership covers all process groups within each newly created session, including
SDK helpers that change process group. It does not use user-wide process-name
matches. Recorder finalization precedes forced termination. Crashed children and
launch-internal SIGTERM/SIGKILL escalation propagate a nonzero status through the
inner launch, supervisor, and public wrapper. Saved measurements remain separate
from these lifecycle outcomes; see [output provenance](outputs.md#sweep-outputs).

Ordered benchmark shutdown prevents the application from intentionally tearing
down a provider during rollback. Providers must independently tolerate direct
shutdown with outstanding requests; that dependency investigation and remaining
RViz/bridge qualification live in the
[shutdown plan](../plans/BENCHMARKING_shutdown_lifecycle.md).

Real-job evidence includes a passing one-trial normal Isaac single run. Full
live lifecycle qualification remains open. Gazebo's demonstrated action-handler
leak is corrected by the maintained
[simulation-handler lifetime patch](../project/dependency_patches.md#ros_gz-simulation-handler-lifetime-patch):
the real-handler regression requires native ROS node release, and a full-lab
trace confirms node/context finalization before middleware unload. Separate
GUI/server non-exits under intrusive process tracing remain unexplained and
must retain their failed shutdown outcomes. Three ordinary normal completions
and three active cancellations pass without ptrace, including complete scene
cleanup and clean server/GUI/RViz exits. A fresh one-scene box/stereo pair
repeats the projective/Euclidean estimates exactly, with a small polar delta;
this does not establish full-matrix repeatability. Active Isaac
cancellation evidence with the earlier lab cleanup allowance retained incomplete
rollback plus forced RViz teardown. The extended allowance and explicit cleanup
failure reporting have one clean full-lab active-cancellation check and one
controlled deletion-failure check that propagates failure with ordinary
RViz/SDK exit. The earlier RViz hang remains unexplained; these checks do not
qualify the remaining live cases.
Ordered ownership and a
bounded process stop do not establish complete scene cleanup or a clean SDK stop.

The readiness correction has independent CPU-only ROS and launch-callback proof,
including status 130 through `ros2 run` and no downstream startup on cancellation.
Gazebo's server stop-overwrite defect has a maintained
[process-signal startup patch](../project/gazebo_startup_shutdown.md), with
four failing-before cancellation cases and nine passing corrected CPU regressions.
The core-only corrected native probe stopped its run immediately but needed
SIGTERM after an approximately five-second state-sync/destruction wait.
Provider callback drain and owned ROS initialization now address that separate
boundary: controlled combined CPU phase checks pass three repetitions at each
of two startup boundaries without escalation. Their scope and ownership contract
are in the [startup/shutdown reference](../project/gazebo_startup_shutdown.md#qualification-boundary).
GUI early-stop handling and the complete corrected single-run startup route
still need separate validation.
Configuration-before-environment ordering and fresh normal recovery passed on
the preceding implementation. The remaining live edge cases stay held until
the public startup route passes without escalation.
The remaining cases stay in the [shutdown backlog](BACKLOG.md#benchmark-shutdown-qualification);
the dated attempts and exclusions are under [Archived evidence](#archived-evidence).

## Saved hardware diagnostic

The [hardware-bag bridge](hardware_bag_validation.md) reads saved MCAP on the
workstation and shares inference across ten fixed estimator/mask/input paths.
It preserves missing inputs, qualified references and resumable evidence;
results remain unscored and establish no final accuracy or live throughput.

## Exploration evaluation

`tools/benchmark/` is the instrumented **exploration** harness — a probe and a
camera-less robot profile for measuring frontier exploration. It is a separate workflow with its own probe, scenarios, and outputs. Its runbook is
[the exploration evaluation runbook](../exploration/evaluation.md).

## Where to go next

- [Isaac repeatability fixes and evidence](isaac_repeatability.md) — what changed,
  why it was needed, demonstrated benefits and limits, and links to the test reports
- [open benchmarking work](BACKLOG.md) — remaining validation, tooling, and scenario work
- [running benchmarks](running_benchmarks.md) — which question, which profile,
  and which of the four ways to start it
- [launch arguments](launch_arguments.md) — launch layers, backends, and every
  single-run argument
- [sweeps](sweeps.md) — the persistent-environment supervisor, sweep file
  format, resume, and shipped sweeps
- [semantics](semantics.md) — scenarios, events, observations, instances, miss
  reasons, and what may be compared with what
- [outputs](outputs.md) — `run.json`, `sweep.json`, `summary.md`, CSVs,
  collages, provenance, rename rules, and module ownership
- [profiles](profiles.md) — the legacy measurement dataset and the four-profile
  layered replay contract
- [configurator](configurator.md) — the local browser UI, including its run
  substrate
- [scenario gallery](benchmark_scenarios_v2_gallery.html) — generated visual reference for
  the packaged scene set
- [Gazebo](benchmark_background_gallery_gazebo.html) and
  [Isaac](benchmark_background_gallery_isaac.html) placed-scene galleries — every
  scene at its placement with the `lab` background, as each simulator renders it

## Archived evidence

- [Combined controlled Gazebo startup-cancellation checks](../../archive/engineering/2026-11-30-gazebo-combined-startup-cancellation.md)
- [Gazebo core startup-stop correction and remaining native failure](../../archive/engineering/2026-11-28-gazebo-startup-stop.md)
- [Readiness cancellation, wrapper status and guarded startup](../../archive/engineering/2026-11-27-readiness-cancellation.md)
- [Untraced startup-cancellation failure, independent control and fresh recovery](../../archive/engineering/2026-11-27-live-startup-cancellation.md)

- [Gazebo handler ownership correction, ordinary-route validation and traced non-exit limits](../../archive/engineering/2026-11-26-gazebo-handler-lifetime.md)

- [Isaac cleanup allowance and independent cancellation-failure propagation](../../archive/engineering/2026-11-26-isaac-cleanup-timeout-and-failure-reporting.md)
- [Gazebo normal-shutdown debugger capture and loaded-library verification](../../archive/engineering/2026-11-26-gazebo-shutdown-debugger.md)

- [Live lifecycle checks after offline qualification](../../archive/engineering/2026-11-22-live-lifecycle-checks.md)
- [Benchmark shutdown ordering and RViz node ownership](../../archive/engineering/2026-10-23-benchmark-shutdown-ownership.md)
