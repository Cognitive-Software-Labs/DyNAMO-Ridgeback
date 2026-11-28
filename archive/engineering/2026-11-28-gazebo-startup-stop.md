# Gazebo startup stop intent and remaining native teardown failure

Recorded dates: 2026-11-27, 2026-11-28
Tested revisions: `9ed94897b177b81f78f5557c18cf902b388908b5`
Provenance: partial

## Result and boundary

The Gazebo core stop-overwrite defect is demonstrated and corrected: process
termination now survives both server and simulation-runner startup, while an
ordinary API stop remains restartable. Four baseline cancellation regressions
fail, their API restart control passes, and all nine corrected focused cases
pass. This is a lower-layer result, not clean native application shutdown.

The first corrected native startup probe returns from the simulation run
immediately after SIGINT, then spends approximately five seconds in server
destruction while initial state synchronization times out. The process still
requires SIGTERM. The six-attempt matrix stopped at that first failure; five
remaining attempts and the planned uninstrumented normal/active/recovery
controls were not run. GUI and full benchmark qualification remain open.

## Tested state and workstation

The root revision above was tested with dirty source/patch changes. The final
maintained patch has SHA-256
`03166ff293577c8fcbb699b4f343fdfce7391f0391fea9a0050b63fc92b50fc6`.
It is stacked after the existing Sensors patch on unchanged gz-sim pin
`446a44335a45b704b4d36dabcc5508ee34eeb3d8`. Existing ros_gz bridge, scene-state
and handler-lifetime patches remain unchanged on pin
`5912bfe7976a79d2cc9f373b2d40a8a3a3e33da2`.

Inputs and receipts are retained under
`artifacts/benchmarks/startup_corrections_20261127/`. The
`server_integration/source_snapshot/` directory holds all eight modified
dependency files, their hashes and the final patch. CMake configuration, builds,
failed attempts, baseline libraries and installed identity checks are retained.
Private dependency/probe paths in receipts remain available in their separate
worktree. The entire installed vendor environment was not archived; provenance
is partial, and the later code commit is not presented as a tested revision.

All attempts used the shared workstation lock and isolated ROS domain 97 and
Gazebo partition, with fresh CPU/memory/domain checks. No GUI, sensors, detector
or GPU workload was launched. Another user's job retained about 97% of VRAM,
so GPU/full-workload checks were held. The product SIGINT grace remained five
seconds; no product timeout, watchdog or dependency pin was changed.

## Failing native boundaries

Bounded diagnostic phase hooks recorded monotonic PID/TID events and held the
selected startup phase until the controller delivered one SIGINT and observed
the completed stop callback. These are deliberately forced schedules, without
ptrace or signal forwarding. Native process identity, loaded libraries and
cleanup were recorded; phase instrumentation is not part of the product patch.

| Baseline schedule | Observed transition | Native outcome |
|---|---|---|
| Before blocking run | Stop callback returns at 70427.380781; outer run sets `running=true` at 70427.381803 | SIGTERM required after five seconds; eventual exit 0 |
| After outer running transition | SIGINT/Stop finishes after outer `running=true`, before runner startup; runner later starts despite stop | SIGTERM required after five seconds; eventual exit 0 |

The second schedule rules out a correction restricted to checking the outer
server run entry. A server-owned atomic token set only by process signals is
checked through runner startup and execution. Nonblocking startup uses an
explicit mutex-protected acknowledgement, including cancellation; notification
finishes before the caller can destroy its stack condition variable. The old
one-argument runner symbol and API stop/restart behavior are preserved.

## Focused proof and installation

The public-API red baseline uses the unchanged core and explicitly acknowledges
the server signal callback before invoking the next run. The installed
gz-common 5.9.0 dispatches callbacks synchronously; the receipt makes that tested
order explicit. The four blocking/nonblocking cancellation cases exit 1 from
their intended assertions; API stop/restart exits 0. No case escalates.

All seven corrected server cases and two runner cases then exit 0, each with
exactly one test and zero failures. They cover both public startup modes,
repeated signals, cancellation ahead of worker startup, quick finite completion,
API restart and runner-loop cancellation. Every owned process exits without
escalation or input drift. The finite completion case takes 2.247 seconds,
consistent with initial discovery; its test-only completion predicate has a
10-second bound. Product timeouts remain unchanged.

The genuine CMake rebuild recompiles dependencies of the changed internal
layout. An initial new test could not link hidden `ServerPrivate` methods;
the corrected test target compiles the maintained implementation directly,
without exporting a new test API. A separate private red-proof link failure
from unresolved relative static-library paths is retained as a probe error;
no native test ran in that excluded attempt.

The installed core is a real copy. Its final SHA-256 is
`5f342d1dfc4c88fbcbf8e436af4fac70ddd92216f0faf8f269222711866746f5`;
build and installed files share GNU build ID
`97e8762670e6dbe087b8c6b227c1cfa6c10bc706`. Installation rewrites RPATH,
so their full-file hashes differ. SONAME 8 and the legacy runner entry point
remain. Both original core files were preserved before replacement, including
the exact red-baseline build core SHA-256
`79f2294b1c633e7927c954d72de6a67b8c972577634b98a9c09c23a9d4317fb7`.

## Corrected core, failed application stop

The postpatch probe uses two diagnostic translation units linked with the newly
rebuilt main objects. All 479 private/main ABI headers match; loaded maps verify
the private core/adapter, and frozen inputs remain unchanged.

In `candidate_phases_001/before_run_1`, the stop callback returns at
130685.257275. After barrier release, adapter `Run` enters at 130685.258155 and
returns at 130685.258158: the overwritten-stop defect is absent at this boundary.
Server destruction returns only at 130690.256532. SIGTERM is sent at
130690.264195, about 7.7 ms later; it cannot be credited with causing the recorded
destructor return. The process eventually exits 0, but escalation makes this a
failed native cancellation. No owned process remains; no further attempt runs.

The console records SceneBroadcaster state-service timeout, a simulation-interface
state-sync error and late service creation. Source shows a detached ros_gz worker
synchronously requesting initial world state, while SceneBroadcaster waits up
to five seconds for another update. Correct termination prevents that next run.
This supports a separate pending-state synchronization/teardown investigation;
the exact owning wait and whole-process termination path still need explicit
phase or stack proof. Worker completion before interface destruction also needs
verification. No speculative shutdown reorder or longer deadline is accepted.

Preserved populations under the artifact root's `gazebo/` directory include
the two original native phase failures, excluded red-link attempt, valid
`baseline_red_002/`, final candidate contract and `final_product_cases_001/`.
The failed corrected native attempt and diagnostic build are retained separately.
This result does not qualify GUI early stop, ordinary full-workload completion,
active cancellation, recovery, the held edge cases or repeatability.
