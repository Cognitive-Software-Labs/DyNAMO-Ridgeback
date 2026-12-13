# Final-evaluation tooling (draft; Phase 3 corrections 2026-12-06)

Evaluation and recording infrastructure for the thesis evaluation. Nothing here changes how
the robot decides or moves; ground truth is only written to files read by the offline
evaluator. The infrastructure correctness reports are kept with the thesis evaluation records.

Identifiers: a **planned trial** (`gz_S1_open_space_s00_r1`) is run by one or more
**executions** (`…__x01`, `…__x02` after an infrastructure failure or interruption); parking
**attempts** are numbered inside a mission. Rates use one selected execution per trial.

| File | Purpose |
|---|---|
| `run_eval_mission.sh` | One execution: recorders first, stack, teardown on SIGINT/SIGTERM, crash detection, sim-time and wall limits, extraction, integrity, `result.json` (via `evaluator/finalize_result.py`); `DRY_RUN=1` prints only; `SMOKE_TEST=1` starts manifest and recorders without any simulator or stack (never an execution) |
| `batch_runner.py` | `plan`, `dry-run`, `status`, `freeze`, `execute`, `review`; graceful stop before the next execution with `touch <root>/STOP` (never signal the runner: its process group contains the running execution); per-trial replacement limits (`infrastructure_retries_by_trial`); trial state rebuilt from disk; replacement limit across sessions; ledger once per execution; revalidation of the frozen configuration before every execution |
| `reproducibility.py` | Resolved commit (tags accepted), relevant working-tree hashes, installed config/launch/program hashes, protocol, start-pose, scenario and tooling identity |
| `protocol/final_eval_protocol_draft.yaml` | Draft protocol (`approved: false`) |
| `protocol/final_eval_pilot_01.yaml` | First instrumentation pilot (approved: one Gazebo `standard` execution, start pose 1, no retries; failed before launch, exhausted) |
| `protocol/final_eval_pilot_02.yaml` | Second instrumentation pilot (same settings, own tag and output directory) |
| `protocol/final_eval_isaac.yaml`, `protocol/final_eval_isaac_pilots*.yaml` | Isaac evaluation (2026-12-06): 40 trials, rooms A (`parking_demo`) and B (`parking_demo_s2`) interleaved, S1-S4, 5 start poses per room (`start_poses_isaac_room_{a,b}.csv`, seeds 20261206/20261207); 8 scenario pilots with their own output root (revisions r2/r3 run only the pilots without a genuine outcome yet) |
| `protocol/start_poses_draft.csv` | 10 start poses, seed 20261205, footprint-validated (`start_poses.py`) |
| `protocol/topics.yaml`, `protocol/qos_overrides.yaml` | Recorded topics (verified names, types, QoS) |
| `scenarios/parking_scenarios_final_eval_draft.yaml` | Draft scenarios (not merged, not loaded by anything) |
| `validate_scenarios.py`, `scene_geometry.py` | Static geometry checks; signed (approximate) clearance, vectorized |
| `gz_truth_logger.py`, `isaac_truth_logger.py`, `sim_watch.py`, `localization_frame_saver.py`, `write_manifest.py` | Recorders and provenance; the manifest keeps the complete protocol entry and refuses disagreeing identifiers |
| `ros_env.sh` | Sourced by every ROS subprocess (recorders, parameter dumps, manifest, extraction): workspace setup with nounset suspended only while sourcing, then the communication settings of `start_parking_demo.sh` |
| `record_env.py` | Effective RMW / domain / CycloneDDS / Gazebo-partition settings of each recorder and stack process (`/proc/PID/environ`) into `effective_environment.json`, never overwritten |
| `process_check.py` | This user's ROS 2 daemons before an execution; after teardown, processes left in the execution directory or stack session (integrity problem) and new daemons (warning); records only, never signals |
| `evaluator/extract_run.py` | Bag → plain files, including the exact planning-grid snapshots (ROS needed) |
| `evaluator/evaluate.py` | Executions, stages, parking attempts, localization, planning (FR-04..06), stops, FR assessment, trials, availability (pure Python) |
| `evaluator/frames.py`, `evaluator/loaders.py` | Frames; fixed pre-motion alignment from the longest stable `map->odom` window ending 0.2 s before first motion (criteria `frames.ALIGN`, unchanged 10 mm / 10 mrad limits applied to the median pair deviation by owner decision 2026-12-06 because Isaac SLAM dithers `map->odom` by one 1 cm cell; maximum and p95 reported, cross-checks against the commanded spawn and the backend's expected transform); model-origin offset; rest onset (1 mm for 1 s); readers, including the Isaac G1 stage pose |
| `analyze_isaac_eval.py` | Isaac evaluation statistics, tables and figures from an `evaluate.py` output: selected execution per planned trial, Wilson 95 % intervals, median/IQR, within-room paired descriptions by start pose, fig01-fig22 (PDF, PNG, CSV) plus a supplementary final-error decomposition (fig23, descriptive only); `--pilots` describes pilot executions and never reports benchmark rates |
| `report_tables.py` | Markdown and CSV report tables T1-T7 (headline rates, requirement checks, descriptive measures, per-trial table, outcome categories, within-room paired differences, supplementary decomposition) from an `evaluate.py` output and an `analyze_isaac_eval.py` output: `report_tables.py EVAL_DIR ANALYSIS_DIR OUT_DIR [--planned 40]` |
| `evaluator/integrity.py`, `evaluator/finalize_result.py` | Stage-relative recording integrity (empty or failed parameter dumps are warnings); result classification: `mission_outcome` (the execution produced a usable mission result) is separate from `benchmark_eligible` (a mission outcome of a non-pilot protocol); pilots are never benchmark-eligible, and the ledger records both columns |
| `protocol/final_eval_room.yaml` | Final room benchmark (approved 2026-12-10, tag `final-eval-room-benchmark`, method `0313c0e`): 64 pre-generated trials in the Isaac `parking_room`, 4 scenario categories x 8 boundary regions x 2 mirrors; `pilot_trials_file` is the separate development set. `revision` names the evaluation tag, so a re-run needs that tag (or an edited protocol) in the executing checkout |
| `protocol/final_eval_room_dev.yaml` | Development copy of the room protocol for runner tests (pilot mode only, never a benchmark) |
| `room/room_trials.py`, `room/trials_final.json`, `room/trials_dev.json` | Reproducible trial generator (`room_trials.py SET N SEED OUT_DIR`; final set seed 20261231, development set seed 20261211) and its output; scenes are the `room_<set>_<nnn>` entries of `config/parking_scenarios.yaml` |
| `room/summarize_room.py`, `evaluator/final_method.py` | Room benchmark summary tables and plots (`summarize_room.py OUT_DIR TRIALS_JSON EVAL_DIR ...`); task-level checks of the final method in true G1-relative geometry (placement region, contacts, mission diagnostics) |
| `tests/` | 129 tests (synthetic executions, stub run script, fake batch executions, mission diagnostics through the existing mission tests) |

```bash
source install/setup.bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=$PWD/src/ridgeback_autonomy:$PYTHONPATH \
  python3 -m pytest -q -p no:cacheprovider tools/final_evaluation/tests
```
