# Live lifecycle checks after offline qualification

Recorded dates: 2026-11-22
Tested revisions: `344bbe965a557d5a84decbeec0153f68f91e2bd2`
Provenance: partial

## Four scoped verdicts

| Route | Verdict | Established boundary |
|---|---|---|
| Offline / Gazebo inputs | Passed | Public sequential `mask-output` CLI, existing box/stereo cache, three estimators, one worker; 14 real-job attempts |
| Offline / Isaac inputs | Passed | Same public route, separately executed on retained Isaac inputs; 14 attempts |
| Live / Gazebo | Failed normal teardown | Measured trial and configuration cleanup completed; native `gzserver` SIGSEGV made the public launch fail |
| Live / Isaac | Partial | One valid normal run passed; active cancellation failed complete-background cleanup and required forced RViz teardown |

The [offline report](2026-11-22-offline-replay-lifecycle.md) owns the 28 offline
attempts, byte-identical completed outputs and original-input integrity. Its
tested revision differs only in documentation from this live revision; product
sources under `src/` and `tools/` were unchanged. Offline parameter sweeps through
that tested route remain supported within its scope. These live failures do not
invalidate the retained fixed inputs or extend qualification to live tuning.

## Coverage matrix

“Not exercised” is not a pass. Live matrices were held at their first unresolved
ordinary-workload failure; the subsequent rows remain unexecuted. The two Isaac
harness failures below are retained without normal-workload qualification credit.

| Executed case or remaining gate | Offline / Gazebo | Offline / Isaac | Live / Gazebo | Live / Isaac |
|---|---|---|---|---|
| Start and readiness | Passed within normal jobs | Passed within normal jobs | Passed, 1 | Passed, 1 valid normal |
| Normal finish | Passed, 2 | Passed, 2 | Failed, 1: provider SIGSEGV | Passed, 1 valid normal |
| Startup interruption | Passed, 2 | Passed, 2 | Not exercised | Not exercised |
| Active cancellation | Passed, 2 | Passed, 2 | Not exercised | Failed, 1 |
| Repeated interrupts | Passed, 2 | Passed, 2 | Not exercised | Not exercised |
| Invalid-input/startup failure | Passed, 1 | Passed, 1 | Not exercised | Setup-error observation only; not a declared controlled-injection pass |
| Runtime task failure | Passed, 1 | Passed, 1 | Not exercised | Not exercised |
| Unexpected owned child death | Passed, 1 | Passed, 1 | Not exercised | Not exercised |
| Fresh job after stop/failure | Passed, 1 | Passed, 1 | Not exercised | Not exercised after the failed active stop |
| Single/repeated result-writing interruption | Passed, 1 each | Passed, 1 each | Out of scope for this offline boundary | Out of scope for this offline boundary |
| Pending spawn/delete cancellation | Out of scope | Out of scope | Not exercised | Not exercised |
| Two-entry live sweep and subsequent restart | Out of scope | Out of scope | Not exercised | Not exercised |
| Inspection retention | Out of scope | Out of scope | Not exercised | Not exercised |

There were five live attempts: three interpretable workload attempts and two
excluded harness attempts. No simulator, SDK, driver, estimator or model code
was changed. Prepared pending-request and sweep probes, plus their smoke checks,
are not substitutes for executed live jobs.

## Workload, ownership and declared bounds

The live entrypoint was the public
`ros2 launch ridgeback_autonomy target_distance_benchmark.launch.py`, using its
installed `single_run` owner and separate configuration/environment sessions.
One heavy job ran at a time under the qualification workstation lock, without
global cleanup. ROS domains were 91/Gazebo and 92/Isaac, with a dedicated Gazebo
partition. Read-only host checks found no competing simulator/GPU compute job;
`tools/gpu-run glxinfo -B` reported NVIDIA OpenGL on xrdp display `:10.0`.

Both workloads used `r100_0001`, simulated time and namespaced TF remaps,
the full scenario file restricted to `single_facing_03`, one repetition,
`lab` with its 47 props, 640x480, box/stereo, and projective ranging, Euclidean
reconstruction and polar profiling. Settle/capture were 2/10 seconds.
OWL remained `google/owlv2-base-patch16-ensemble`, label `humanoid robot`,
threshold 0.30 and configured 10 Hz. GUI/RViz, overlays, video, detector debug
and depth-match diagnostics were enabled. Gazebo used its GUI and GPU rendering;
Isaac used windowed deterministic PathTracing, AA 0 and ideal stereo depth.
The SDK/model payloads and binary environment are not vendored.

The declared first stage was one normal run per backend, holding a backend's
matrix on unexplained startup/teardown failure. After the corrected Isaac
baseline, one active stop, one repeated stop, pending spawn/delete stops,
one child-failure injection, one two-entry sweep, a fresh sweep and one startup
fault were declared. Only the active stop ran before its failure held the rest.
Each job had a 900-second overall watchdog; requested stopping had 180 seconds,
then 10-second SIGTERM and 5-second SIGKILL reserves. The controller watchdog
never escalated. Launch-internal escalation is reported independently below.

Native process/signal tracing used `strace -f -qq -I 4 -ttt -e trace=process,signal`.
The tracer ignored terminal interrupts and remained attached through teardown.
The observer wrapped real scene-client methods and, after correction, runner
callbacks without replacing their calls/results. Parent/observed-child creation
identities, changing process groups/sessions, native fork/thread/exec/wait/exit
records and signal delivery are preserved. Very short children may lack a
sampled `psutil` identity; the native trace retains their creation/exit evidence.

Controller receipt signal times are monitor-loop snapshots rather than the
exact syscall instant. Native signal-delivery timestamps are authoritative for
ordering; reported controller stop durations include sampling latency.

## Gazebo normal completion: failed provider teardown

Attempt `gz/normal` completed one trial with 88 usable events. The target and
background rollbacks returned no failures. The last background entity absence
query succeeded at native wall time `1795348359.948419048`, before environment
shutdown; provider death was not used to infer scene cleanup.

The environment then received its ordered stop. Thread 2254068 in `gzserver`
process 2254039 received SIGSEGV at `1795348369.779948`, address
`0x7cd2a511b660`. The server exited -11; GUI, RViz and detector exited cleanly.
The environment and public launch returned 1. No controller escalation or
living owned process remained. Saved `run.json`, CSVs and video do not turn
this into a clean lifecycle completion.

The kernel used Apport, but no usable new core was retained; `coredumpctl` was
unavailable. The native stack and loaded Gazebo-library maps are missing.
Attribution to the renderer, DDS unloading, outstanding callbacks or the older
`Broken promise` defect is therefore unproven. The exact public command,
workload and native failure schedule are retained for targeted reproduction.
The remaining Gazebo matrix was not run.

## Isaac attempts and exclusions

| Attempt | Public exit | Interpretation |
|---|---:|---|
| `isaac/normal` | 1 | Excluded setup error: harness supplied `setup_path` without a trailing slash; the adapter requested `clearpathrobot.urdf.xacro`. SDK did not start. RViz aborted with invalid ROS context during teardown, and detector startup needed launch-internal SIGTERM. No owned leftovers. |
| `isaac/normal_retry` | 0 | Excluded observer error: reading nonexistent `TargetMeasurements.detections` raised during capture. The runner saved no comparable trial; zero exit and process cleanup do not qualify normal workload. |
| `isaac/normal_verified` | 0 | Corrected setup and smoke-checked observer using `TargetMeasurements.count`; one valid trial, 60 usable events, successful target/background rollback and ordinary owned teardown. |
| `isaac/active_cancel` | 1 | Real measurement preceded operator SIGINT; target rollback succeeded, background cleanup was incomplete, and RViz required SIGTERM/SIGKILL. No completed run document or owned leftovers. |

Each observer/controller version is preserved and matched to the source hash
in its receipt. The setup and observer errors were corrected only in the
disposable harness between attempts. An isolated smoke used the real ROS
measurement message to verify callback arguments, effects and return values.

The valid normal baseline's last background absence query succeeded at
`1795348955.460111477`. Configuration completion preceded environment stop.
Two native helper/thread SIGINT exits occurred when the owner deliberately
stopped SDK work; the trace includes the sender and delivery. No unexplained
pre-stop native failure was observed in this one valid baseline. This does not
resolve the older SDK updater/fork-child signatures across other populations.

### Active cancellation: incomplete cleanup and forced RViz stop

The first observed nonempty measurement callback returned at
`1795349146.196944281`. Public-launch SIGINT delivery followed at
`1795349146.228031`; this was cancellation during demonstrated active work.
The owner stopped the configuration while the provider continued answering.
The target rollback returned zero failures. Background rollback had 46
remaining prop names and returned **39 failures/skipped removals**; some calls
timed out and later names were skipped after the 4-second interrupt budget.

The last successful absence query covered one removed prop, not the entire
scene. There was no final successful query establishing complete scene absence.
Thirty-nine failure records are not a measured count of surviving entities.
The bounded rollback behavior is implemented in the tested
[scene client](https://github.com/Cognitive-Software-Labs/DyNAMO-Ridgeback/blob/344bbe965a557d5a84decbeec0153f68f91e2bd2/src/ridgeback_autonomy/ridgeback_autonomy/benchmarking/scene_control.py)
and [background session](https://github.com/Cognitive-Software-Labs/DyNAMO-Ridgeback/blob/344bbe965a557d5a84decbeec0153f68f91e2bd2/src/ridgeback_autonomy/ridgeback_autonomy/benchmarking/background_session.py).
This intentional deadline did not meet this check's complete-cleanup criterion
for the expanded lab workload. No deadline or workload was silently changed.

The runner returned its interrupted status 130, and configuration stop completed
before environment stop. RViz process 2274479 did not exit on SIGINT or SIGTERM;
launch killed it with SIGKILL. Public exit 1 correctly retained this lifecycle
failure. The owner report's `escalated=false` described its own SIGINT-only
requests; it did not negate the recorded launch-internal escalation.
Controller-measured stop duration was 19.2691 seconds, with no living owned
process after exit. That bounded stop is not a clean-cancellation pass.

Loaded maps show workspace `librviz_common.so` and
`librviz_default_plugins.so`, plus the installed CycloneDDS libraries, in both
the valid baseline and active attempt. This was not an accidental system-RViz
fallback. The hang's native cause remains unidentified; it must not be called
the same defect as the earlier RViz DDS-unload crash without a stack.

## Preserved evidence and reproduction

Runtime root: `artifacts/benchmarks/lifecycle_live_20261122/`.
The [compact evidence inventory](assets/live_lifecycle_20261122/evidence.json)
links hashes for the [complete receipt snapshot](assets/live_lifecycle_20261122/evidence_full.json.gz)
and all five compressed native traces. The snapshot includes exact commands,
arguments/environment, source/install hashes, every harness version, consoles,
observed identities/statuses, signals, rollback results, loaded maps, result
documents/CSVs, post-run dependency patches and checks. Large runtime images,
videos and other original outputs remain in their attempt folders.

Original public commands were generated by these invocations in the sourced
ROS/workspace environment, with `PYTHONDONTWRITEBYTECODE=1`:

```bash
python3 artifacts/benchmarks/lifecycle_live_20261122/run_live.py gz normal
python3 artifacts/benchmarks/lifecycle_live_20261122/run_live.py isaac normal
python3 artifacts/benchmarks/lifecycle_live_20261122/run_live.py isaac normal_retry
python3 artifacts/benchmarks/lifecycle_live_20261122/run_live.py isaac normal_verified
python3 artifacts/benchmarks/lifecycle_live_20261122/run_live.py isaac active_cancel
```

For exact reproduction, use a fresh evidence root and restore the
controller/observer pair identified by the receipt hash before each attempt.
Existing attempt directories refuse overwrite. The plain public `ros2 launch`
argv is also retained separately from the tracing command in every receipt.
The final prepared pending/sweep scripts were not executed.

All frozen own source/installed entrypoint hashes remained unchanged within
each live attempt. The installed runner matched its source at SHA-256
`2c6723ec3674b41a32259ca4e7332af45c5711fe2e121e3063011b548a2a6873`.
Dependency patch/binary hashes were inspected after execution, rather than
frozen before it; the RViz loaded-path maps supply the direct running-object
evidence. The full binary/model environment and temporary launch parameter
files are not all preserved, so provenance remains partial.

The shared single-run, sweep and cleanup-ownership regressions passed
**102 tests**. No production patch/build or graph rebuild was needed for this
validation work. A final full-host process/GPU check found no owned simulator
or lifecycle process and no GPU compute application. Original captures/caches
were not rewritten.

## Remaining boundary

Before continuing the held live matrix, preserve a native diagnosis of the
Gazebo teardown SIGSEGV and active RViz non-exit, and reconcile complete-scene
cleanup with the bounded lab-background rollback policy. Then run the remaining
startup, repeated-interrupt, actual pending-request, child-failure, live-sweep
handover and restart cases. Inspection was not exercised. The older SDK updater,
provider-unload and rare bridge signatures remain independently open; these
attempts neither reproduced nor waived all of them.
