# Isaac retained-capture offline replay qualification

Recorded dates: 2026-11-20, 2026-11-21, 2026-11-22
Tested revisions: `f8b153ad6af23d5078bbf93eb766d57c7224715c`
Provenance: partial

## Result

Offline execution completed for the four first-repetition datasets from the
[accepted P0 live pairs](2026-11-21-isaac-condition-repeatability.md). The method
matches the Gazebo qualification's mask materialization, event/trial comparison
and repeated numeric evaluation. **Qualification is partial: 11 of 12
estimator/condition combinations pass.** Box/stereo polar profiling fails one
event because live and replay had different scan availability.

| Retained Isaac condition | Projective parity | Euclidean parity | Polar parity | Exact repeated numeric checks |
|---|---|---|---|---|
| Box / stereo | Pass | Pass | **Fail: one event** | 3/3 pass |
| Silhouette / stereo | Pass | Pass | Pass | 3/3 pass |
| Box / monocular | Pass | Pass | Pass | 3/3 pass |
| Silhouette / monocular | Pass | Pass | Pass | 3/3 pass |

Each dataset has 109 trials, 135 target-instance rows per estimator, 545 stored
events and 670 detections. Total: **436 trials, 2,180 events and 2,680
detections**, with no excluded trials and no sampled event missing its live
record. Misses and empty detection batches remain represented. All 12 child
commands exited zero without outer escalation or living owned descendants.
Successful command execution does not make the failed parity comparison pass.

## Inputs and provenance

The source checkout was clean `dev` at the tested revision above. Its owned
source/helper files matched the combined P0/render/readiness implementation
used for live collection; installed entrypoint checks passed. Both offline
bundles froze 601 implementation/input files, checked before and after
processing. Original capture manifests/payloads and live-reference hashes also
verified after execution. Neither source nor captured inputs were changed.

Only the first repetition of each condition was replayed, as in the Gazebo
method. The second repetitions remain independent live-repeatability evidence.
The live inputs came from these local bundles:

- `artifacts/benchmarks/isaac_box_monocular_repeatability_20261120T200425Z/`
- `artifacts/benchmarks/isaac_silhouette_monocular_repeatability_20261120T221404Z/`
- `artifacts/benchmarks/isaac_box_stereo_repeatability_20261120T220558Z/`
- `artifacts/benchmarks/isaac_silhouette_stereo_repeatability_20261120T220558Z/`

The retained live implementation was P0
`563ed717831fe028afa81ac99749a5cccf7e5cd0` plus render/readiness changes from
`7f40fa0a3ca81ec437afb8cf2fee0b9759d4c362`; their patches are preserved in the
live record. Replay used its already integrated implementation, not a newly
changed algorithm.

Box caches used the real box rasterizer. Silhouette caches ran real
`Zigeng/SlimSAM-uniform-50` inference on CUDA, resolved revision
`d67c795ed0caaec7423d799da25cdeded48aac40`, prompt padding 0.05 and predicted-IoU
floor 0.5. Producer receipts record NumPy 1.26.4, Torch 2.12.0 and Transformers
5.10.2 where applicable. Models were read from the offline local cache. Depth
Anything was not rerun: measurement replay consumed the captured monocular
depth and source ceiling. Numeric evaluation used one worker.

The [durable evidence snapshot](assets/isaac_offline_replay_20261121/evidence.json)
contains dataset/cache identities, parity results, operations, frozen hashes,
exact jobs and adapter sources, model/dependency provenance and the diagnostic.
Provenance remains partial: the complete binary environment and large local
capture/model payloads are not vendored into this archive.

## Same comparison method as Gazebo

The reference is the completed offline phase in
`artifacts/benchmarks/qualification_20261104_b66f6d1_restart11/`. Structural AST
comparison against `b66f6d1` verified unchanged bodies for
`campaign.process_dataset` and the five evidence functions `sampled_identity`,
`event_parity`, `compare_rows`, `csv_rows` and `without_trials`. This establishes
the comparison-function scope, not identical entire runtimes or data populations.

For each new dataset the method:

1. Materializes box or real SlimSAM masks into a new immutable child cache.
2. Runs all three estimators through `mask-output` replay with matching defaults.
3. Verifies stored timestamps, payload identities and live-record membership.
4. Compares per-event status, distance, forward and lateral values against that
   batch's live record. Numeric tolerance stays **0.0001 m absolute, zero
   relative tolerance**; statuses and finite/missing distinctions must match.
5. Compares all sampled-live trial/instance rows: identities, outcomes, reasons,
   counts, truth and estimates. The reference is the **five stored batches**,
   not the separate full-window CSV population.
6. Repeats numeric evaluation from the same sensor/mask cache and requires exact
   equality of the compared CSV columns, with zero tolerance.

There were four materializations, four first numeric runs and four repeated
numeric runs: 12 commands. The repeats establish 12 estimator/condition
comparisons, not 12 separate repeat invocations. They do not establish a second
neural inference would be identical.

## Failed attempt and diagnostic continuation

The first unmodified `process_dataset` call stopped on box/stereo's per-event
polar mismatch, as the Gazebo helper requires. It had already written the
identity, event and trial results, but had not reached its numeric-repeat step.
The failed campaign receipt and report remain unchanged.

After tracing the mismatch, a separate offline-only continuation reused that
immutable cache for the skipped numeric-repeat check and evaluated the other
three independent datasets. Their per-dataset helper and pass criteria stayed
unchanged. This deliberately extends coverage after a recorded failure; it is
not an ordinary fully passing top-level campaign. Its terminal status is
`offline-complete-with-mismatches`.

No simulator or new live condition was started. There was no estimator patch,
threshold relaxation, repaired capture or automatic retry of a failed comparison.

## Box/stereo polar scan-availability mismatch

The failing sample is `interfere_control_04`, instance 0, detection stamp
`736133333333` ns:

| Field | Saved live result | Offline input/result |
|---|---|---|
| Selected live scan stamp | `null` | Capture retains provisional scan `736125000000` ns |
| Polar status | `NO_SCAN` (21) | `OK` (0) |
| Distance | Missing | 2.490929898 m |
| Forward / lateral | Missing / missing | 2.489053767 m / 0.096659733 m |

That is **one event with four mismatched fields**, not four failing events.
It changes the sampled trial's usable-event count from four to five and its
polar estimate from 2.497561455 to 2.494819486 m, with corresponding absolute
and relative error changes: four trial-field differences. Projective and
Euclidean event/trial results pass on the same input.

The recorded state supports a scan-availability preservation gap. The capture
path permits a provisional nearest scan when no live scan choice was reported;
replay projects a stored scan if present. Live `NO_SCAN` and its absent selected
stamp are therefore inconsistent with the extra input made available offline.
The relevant implementation is the
[capture scan-selection path](https://github.com/Cognitive-Software-Labs/DyNAMO-Ridgeback/blob/f8b153ad6af23d5078bbf93eb766d57c7224715c/src/ridgeback_autonomy/ridgeback_autonomy/benchmarking/target_distance_benchmark_runner_node.py#L1066)
and
[offline event evaluation](https://github.com/Cognitive-Software-Labs/DyNAMO-Ridgeback/blob/f8b153ad6af23d5078bbf93eb766d57c7224715c/src/ridgeback_autonomy/ridgeback_autonomy/benchmarking/layered_replay.py).

Removing only the provisional scan from an **in-memory diagnostic copy** makes
replay return status 21 with no distance, matching live. This local diagnostic
does not change the original capture or the strict failed qualification result.
It does not independently establish the exact callback-arrival sequence or a
validated product correction.

## Numerical agreement and supported conclusion

All comparable finite event coordinates differ by at most these amounts:

| Estimator | Maximum absolute difference across the four datasets (m) |
|---|---:|
| Projective | 4.630139330×10⁻⁷ |
| Euclidean | 8.283153399×10⁻⁷ |
| Polar | 4.706349621×10⁻⁷ |

Those maxima exclude missing-versus-finite comparisons; they do not excuse the
polar availability/status failure. All four fixed-cache numeric repeats match
exactly, including the repeatable polar replay result that disagrees with live.
Determinism and live parity are separate properties.

Baseline sampled measurement parity is supported for projective/Euclidean
across all four conditions and polar in three. **Box/stereo polar remains
unqualified for strict live replay parity** until the input-availability gap is
corrected and the affected comparisons pass. No full-matrix pass is declared.

Candidate mask settings, parallel scaling/resource qualification, fresh
monocular inference, full-window parity, accuracy, hardware scoring and
deliberate live cancellation are outside this result. The accepted live
repeatability conclusion is unchanged; this experiment tests reconstruction
of the same measured batches, not independent-session repeatability.

## Subsequent correction and requalification

On 2026-11-22, the
[subsequent offline requalification](2026-11-22-isaac-offline-replay-requalification.md)
at revision `3b86c431f2d7cfcc1fc43715226b7b17aa9e541c` preserved explicit live
scan absence in capture and legacy decoding. All 12 baseline comparisons then
passed using the unchanged original live captures. The failed result and
diagnostic above remain the evidence for the regression that prompted that fix.

## Local receipts

Root: `artifacts/benchmarks/isaac_offline_qualification_20261121T154345Z/`.

- Initial strict attempt: `campaign.json`, `REPORT.md`, `frozen.json`,
  `provenance.json`, `offline_inputs.json`, `preflight_identities.json`,
  `scan_availability_diagnosis.json`, mask cache and numeric output.
- Continuation: `continuation/campaign.json`, `continuation/REPORT.md`,
  `continuation/frozen.json`, provenance, original-receipt hashes and all
  remaining materialization/replay/repeat logs and outputs.
- Consolidated result: `qualification_summary.json` and `FINAL_REPORT.md`.
- Both adapters and exact generated YAML jobs are retained locally and in the
  durable evidence snapshot. The original live bundles were not rewritten.
