# Sequential fixed-cache replay lifecycle

Recorded dates: 2026-11-22
Tested revisions: `8b4df857ab2cec62c463998e6c5a91bdbd1c3050`
Provenance: partial

## Verdict and boundary

The public `ros2 run ridgeback_autonomy target_replay_benchmark <job.yaml>`
route passed 28 real-job lifecycle attempts using retained Gazebo and Isaac
box/stereo sensor captures, their existing box caches, three estimators and
one measurement worker. Each origin has 14 attempts. No simulator was started.
The qualified owner is `ros2 run` and its installed replay executable, with
terminal-style SIGINT to their newly created process group. This does not
qualify the campaign helper, configurator, parent-only signaling, other replay
profiles, parallel workers or any live route.

The executor's one-worker task boundary is in-process. A disposable payload
failure exercised that boundary; separate SIGKILL injections exercised death
of the replay executable owned by `ros2 run`. Injected failures remain failures
of their jobs: their **handling** passed, rather than the jobs completing cleanly.

## Executed matrix

Counts are actual attempts per input origin. “Not exercised” is not a pass.

| Case | Offline / Gazebo inputs | Offline / Isaac inputs | Live / Gazebo | Live / Isaac |
|---|---|---|---|---|
| Normal complete job | Passed, 1 observed + 1 uninstrumented | Passed, 1 observed + 1 uninstrumented | Not exercised | Not exercised |
| Interrupt during startup | Passed, 2 | Passed, 2 | Not exercised | Not exercised |
| Interrupt during numeric work | Passed, 2 | Passed, 2 | Not exercised | Not exercised |
| Repeated numeric-work interrupts | Passed, 2 | Passed, 2 | Not exercised | Not exercised |
| Invalid sensor input | Passed, 1 | Passed, 1 | Not exercised | Not exercised |
| Runtime task I/O failure | Passed, 1 | Passed, 1 | Not exercised | Not exercised |
| Unexpected owned executable death | Passed, 1 | Passed, 1 | Not exercised | Not exercised |
| Fresh job after stop/failure | Passed, 1 | Passed, 1 | Not exercised | Not exercised |
| Interrupt during result writing | Passed, 1 | Passed, 1 | Not exercised | Not exercised |
| Repeated result-writing interrupts | Passed, 1 | Passed, 1 | Not exercised | Not exercised |

There were six ordinary successful jobs and 22 deliberately interrupted or
failed jobs. All successful jobs included 109 trials and 135 instance rows per
estimator. For each origin, all three CSV files were byte-identical across
observed normal completion, restart and the uninstrumented control, and matched
the retained earlier numeric replay. These 18 file comparisons do not add a
new live-parity or scientific accuracy claim. The older Gazebo qualification's
startup/unmeasured or inconclusive parity cases remain outside this lifecycle
result; none was recategorized by rerunning the fixed inputs.

## Schedule and outcomes

The declared first schedule used one normal, two startup-interrupt, two active-
interrupt, two repeated-interrupt, one invalid-input, one runtime-failure,
one child-death and one restart attempt per origin. A separately declared
supplement added an uninstrumented normal job and single/repeated interruption
during artifact writing per origin. The complete job watchdog was 300 seconds;
interrupt handling had 10 seconds before a three-second SIGTERM and two-second
SIGKILL reserve. The plan also recorded a 120-second startup allowance; the
harness used the overall watchdog and did not independently enforce that
startup limit. Every observed startup reached its trigger in under one second.

An observational `sitecustomize.py` profile hook recorded entry to `load_job`,
task calls/returns, result writing, exception propagation and subprocess reap
statuses. Active interrupts followed at least one completed real numeric task;
they were not interrupts sent after a short job had already finished. Writing
interrupts followed all 109 task returns and entry to `write_layered_results`;
the interrupted directories contained a partially written CSV. Repeated cases
sent three SIGINT requests at approximately 1 ms intervals while the owner was
alive, spanning exception unwinding/interpreter finalization and parent reaping.
This CLI has no separate application cleanup handler or scene requests.

The runtime-failure probe copied the sensor capture with `cp -a --reflink=auto`,
retained the original cache, and replaced the second task's **disposable** NPZ
after initial artifact validation and the first completed task. The real
payload loader then rejected the invalid NPZ; the executable and owner returned
2. Original captures and caches were untouched. The child-death cases sent
SIGKILL only to the observed replay child, after a completed task. `ros2 run`
reaped the child with status -9 and returned 247. Those SIGKILLs were deliberate
fault injections, not shutdown escalation.

| Outcome | Observation |
|---|---|
| Successful jobs | Child and public CLI exit 0; published sweep status `complete` |
| SIGINT jobs | Child status -2; public CLI exit 254; no published result |
| Invalid input / task failure | Child and public CLI exit 2; explicit error; no published result |
| Injected child SIGKILL | Child status -9; public CLI exit 247; no published result |
| Stop duration | Largest observed interval from injection request to owner exit: 0.048913 s |
| Shutdown escalation / owned leftovers | None in any attempt |
| Interrupted output | Hidden `.output.partial-<pid>-<uuid>` staging may remain; public output path absent |

The interrupted CLI does not finalize a new partial-results manifest, preserve
computed numeric tasks as resumable work, or remove its staging directory.
No new partial-output feature was required. Hidden staging was retained as
evidence, and fresh jobs used fresh output paths. This result does not authorize
consuming unfinished CSV files or interpreting a missing output as completion.

## Reproduction and provenance

Local evidence root:
`artifacts/benchmarks/lifecycle_offline_20261122/`.
The [durable snapshot](assets/offline_lifecycle_20261122/evidence.json) preserves
all 28 receipts, exact job YAML, commands and selected environment, signal
timestamps, owner/observed-descendant identities, child statuses, console logs,
original input hashes, source/install hashes, scripts and output comparisons.

```bash
cd /home/stefi/DyNAMO/DyNAMO-Ridgeback
source /opt/ros/jazzy/setup.bash
source install/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 artifacts/benchmarks/lifecycle_offline_20261122/run_offline.py prepare
PYTHONDONTWRITEBYTECODE=1 python3 artifacts/benchmarks/lifecycle_offline_20261122/run_offline.py run --origin gazebo
PYTHONDONTWRITEBYTECODE=1 python3 artifacts/benchmarks/lifecycle_offline_20261122/run_offline.py run --origin isaac
PYTHONDONTWRITEBYTECODE=1 python3 artifacts/benchmarks/lifecycle_offline_20261122/run_supplement.py run
PYTHONDONTWRITEBYTECODE=1 python3 artifacts/benchmarks/lifecycle_offline_20261122/run_offline.py verify
PYTHONDONTWRITEBYTECODE=1 python3 artifacts/benchmarks/lifecycle_offline_20261122/summarize.py
```

These are the exact original invocations. Reproduction must put the preserved
scripts in a new evidence root because attempt directories refuse overwrite;
retain the original absolute capture/cache paths. Each receipt also contains
the exact public `ros2 run ... <absolute job.yaml>` command. SIGINT was sent to
an isolated process group after verifying its owner's creation identity.

The source checkout was clean at the tested revision. The installed copied
entrypoint and source entrypoint both had SHA-256
`a03448f326802c4fdd041b330428e80f4e924f26f04e26e696f0a7ebd533420b`.
All 440 original capture/cache files and 314 frozen implementation/harness files
verified unchanged after execution. The supplement script's hash was recorded
before its attempts. Three focused lineage, job-validation and atomic-output
regressions passed, with 59 unrelated tests deselected. Product code was not
changed or rebuilt for this experiment.

The installed
[entrypoint](https://github.com/Cognitive-Software-Labs/DyNAMO-Ridgeback/blob/8b4df857ab2cec62c463998e6c5a91bdbd1c3050/src/ridgeback_autonomy/ridgeback_autonomy/benchmarking/target_replay_benchmark.py)
stages output and publishes it by rename only after writing succeeds. The
[sequential executor](https://github.com/Cognitive-Software-Labs/DyNAMO-Ridgeback/blob/8b4df857ab2cec62c463998e6c5a91bdbd1c3050/src/ridgeback_autonomy/ridgeback_autonomy/benchmarking/layered_replay.py)
evaluates tasks without a pool child when `workers == 1`.

Provenance is partial: full binary environments and large payloads are not
vendored, profile hooks affect timing, and PIDs belong to private tool PID
namespaces. Creation times were sampled for the owner and observed descendants;
very short Git provenance helpers have recorded reap statuses but may lack
creation-time samples. The successful uninstrumented controls establish the
same numeric result without the profile hook. No performance or host-load
equivalence claim follows from these short attempts.

## Implication

The tested sequential `mask-output` public CLI with fixed compatible inputs,
existing caches and fresh output directories is lifecycle-qualified for the
next offline measurement-parameter sweep within this scope. Baseline parity
retains the separate
[corrected sampled-replay qualification](2026-11-22-isaac-offline-replay-requalification.md).
Other scientific qualification, candidate-cache work and live lifecycle remain
separate; neither simulator's live lifecycle is qualified by this record.
