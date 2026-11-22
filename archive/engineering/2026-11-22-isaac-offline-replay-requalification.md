# Isaac offline replay requalification after scan-availability correction

Recorded dates: 2026-11-22
Tested revisions: `3b86c431f2d7cfcc1fc43715226b7b17aa9e541c`
Provenance: partial

## Result

The four retained first-repetition datasets from the
[accepted isolated-condition live pairs](2026-11-21-isaac-condition-repeatability.md)
pass baseline sampled event/trial replay parity for all three estimators.
The complete offline attempt finished as `offline-complete`, with zero errors
and **12/12 estimator/condition comparisons passing**. No simulator or live
measurement session was started.

| Retained Isaac condition | Projective parity | Euclidean parity | Polar parity | Exact repeated numeric checks |
|---|---|---|---|---|
| Box / stereo | Pass | Pass | Pass | 3/3 pass |
| Silhouette / stereo | Pass | Pass | Pass | 3/3 pass |
| Box / monocular | Pass | Pass | Pass | 3/3 pass |
| Silhouette / monocular | Pass | Pass | Pass | 3/3 pass |

Each dataset contains 109 trials, 135 target-instance rows per estimator,
545 stored events and 670 detections. Total: **436 trials, 2,180 events and
2,680 detections**, with no excluded/inconclusive trials and no sampled event
missing its live reference. Misses and empty detection batches remain included.
All 12 child commands exited zero without outer escalation, deadline stops or
owned leftovers. The complete attempt took 103.64 seconds.

## Why offline-only requalification was sufficient

The [initial offline qualification](2026-11-21-isaac-offline-replay-qualification.md)
passed 11/12 comparisons. Its box/stereo polar failure came from giving replay
a provisional scan that the live worker had not selected. The recorder's
positive scan-selection path already preserved the selected stamp; explicit
absence had been treated as unknown. A recorder scan arriving before or after
the live result could therefore survive into the saved replay input.

The [fix at the tested revision](https://github.com/Cognitive-Software-Labs/DyNAMO-Ridgeback/commit/3b86c431f2d7cfcc1fc43715226b7b17aa9e541c)
records optional `live_scan_available` input metadata and excludes provisional
scan context after explicit `NO_SCAN`. The legacy reader derives the same
input decision in memory from recorded input status. Unknown or unused input
status does not imply absence; conflicting metadata is rejected. Expected
absence passes completeness checks, while a missing required selected scan
still fails. No live distance, association or scored outcome is copied into
estimator results. Live scan lookup, tolerances, estimator calculations,
interfaces and measurement windows were unchanged.

The original failing event is retained in `interfere_control_04`, instance 0,
stamp `736133333333` ns. Its original NPZ still contains provisional scan
`736125000000` ns, while the selected live scan stamp is null. The corrected
decoder reports `live_scan_available: false` and supplies no scan. Re-evaluating
the event against the newly materialized box cache computes status 21
(`NO_SCAN`) and absent distance/forward/lateral values, matching live.
Payload SHA-256 remains
`3a6262f87a6ca1b772b2f8c664d8a862338a18946d413057ee206beb6e7eefa8`.

This changes reconstruction of captured inputs. It does not change the
independent live pairs, so the accepted live-repeatability experiment did not
need repeating. Focused regressions cover both recorder callback orders,
legacy payload immutability, availability metadata and required-context guards.

## Method and numerical evidence

The adapter reused the same `campaign.process_dataset` and five parity
functions as the Gazebo qualification at `b66f6d1`; their bodies were checked
by structural AST comparison. The transitive sensor decoder intentionally
includes the fix above. This establishes the comparison-method scope, not
identical entire runtimes or data populations.

For each first-repetition capture, the strict helper materialized a new box or
real SlimSAM mask cache, ran all three estimators through `mask-output` replay,
verified sampled identities, compared per-event and sampled trial/instance
results against live, then repeated numeric replay from the same immutable
cache. There were four materializations, four first numeric runs and four
numeric repeat invocations: **12 commands and 12 estimator/condition exact
checks**, not 12 repeat invocations. One measurement worker was used.

Event/trial parity retained **0.0001 m absolute tolerance, zero relative
tolerance**. Status and finite/missing distinctions had to match. Exact cached
numeric repeats used zero tolerance for the compared CSV columns. Trial
references cover the first five stored batches per trial, rather than the
full-window CSV population.

| Estimator | Largest absolute compared event-coordinate delta (m) |
|---|---:|
| Projective | 4.630139330×10⁻⁷ |
| Euclidean | 8.283153399×10⁻⁷ |
| Polar | 4.706349621×10⁻⁷ |

All event/status and trial comparison mismatch counts are zero. Four cached
numeric repeats match exactly, covering all three estimators in each condition.
No threshold was relaxed and no trial was removed to obtain the pass.

## Inputs, implementation and preserved receipts

The source checkout was clean `dev` at the tested revision. Installed
entrypoint checks passed before execution. The six-file source/helper delta
from the tested combined P0/render/readiness worktree was explicitly checked
against the capture/replay fix; provenance does not claim byte equality with
the earlier live source. The exact patch is in the durable evidence snapshot.

All 601 frozen implementation/input files, the adapter hash, original live
reference hashes, capture manifests and every payload hash verified after
completion. The original captures, failed attempt and live references were not
rewritten. The four input bundles remain:

- `artifacts/benchmarks/isaac_box_monocular_repeatability_20261120T200425Z/`
- `artifacts/benchmarks/isaac_silhouette_monocular_repeatability_20261120T221404Z/`
- `artifacts/benchmarks/isaac_box_stereo_repeatability_20261120T220558Z/`
- `artifacts/benchmarks/isaac_silhouette_stereo_repeatability_20261120T220558Z/`

Silhouette caches used real `Zigeng/SlimSAM-uniform-50` inference on CUDA,
resolved revision `d67c795ed0caaec7423d799da25cdeded48aac40`, prompt padding
0.05 and predicted-IoU floor 0.5. Receipts record NumPy 1.26.4, Torch 2.12.0
and Transformers 5.10.2. Models came from the local offline cache. Monocular
depth and its source ceiling were frozen captured inputs; Depth Anything was
not rerun.

Local root: `artifacts/benchmarks/isaac_offline_requalification_20261122/`.
It retains `run_offline.py`, `campaign.json`, `provenance.json`, `frozen.json`,
input/preflight/live-reference inventories, exact YAML jobs, mask caches,
numeric/repeated results and command logs. `qualification_summary.json`,
`FINAL_REPORT.md` and `scan_availability_regression.json` consolidate the result.
The driver was run with `run`, then `verify`, in the installed ROS environment
with `PYTHONDONTWRITEBYTECODE=1`, `HF_HUB_OFFLINE=1` and
`TRANSFORMERS_OFFLINE=1`.

The [durable evidence snapshot](assets/isaac_offline_replay_20261122/evidence.json)
preserves the aggregate result, complete campaign state, frozen hashes,
original live-reference hashes, cache/model provenance, exact jobs, adapter
source, source fix patch and the corrected failing-event diagnostic.
Provenance remains partial because the complete binary environment and large
capture/model payloads are not vendored into the archive.

## Scope

This qualifies sampled baseline box/real-SlimSAM measurement replay over the
retained stereo and frozen-monocular inputs. Candidate mask checkpoints or
settings, independent monocular inference, resource/scaling qualification,
full-window parity, persistent-session transitions, accuracy, hardware scoring
and deliberate live cancellation are outside this result. Baseline replay
parity and exact cached numeric determinism are established independently of
the accepted isolated-condition live-repeatability conclusion.
