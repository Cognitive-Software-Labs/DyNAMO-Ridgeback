# Gazebo simulation-handler lifetime and shutdown validation

Recorded dates: 2026-11-26
Tested revisions: `684962c399a3032aa6aa42adf54dc481ea227131`
Provenance: partial

## Finding and preserved state

The Gazebo middleware-unload SIGSEGV has a demonstrated handler-ownership
defect. A real-action regression fails on the original sources and passes with
the retained patch. A full-lab trace then shows the previously retained native
ROS node and context finalized before the middleware library unloads. Six
public single-run checks without ptrace pass after correction. Separate
non-exits under heavy native tracing remain unresolved failures.

The baseline checkout was clean at the revision above. Patched attempts used
that revision plus the preserved root checker diff and
[tested third ros_gz patch](assets/gz_handler_lifetime_20261126/tested.patch),
SHA-256 `d25d2dc5318589a90c06010deffdacb68d69385c16612ae23d6a1b387e74951c`.
The ros_gz pin stayed `5912bfe7976a79d2cc9f373b2d40a8a3a3e33da2`, after the
unchanged bridge/image and scene-state patches. No upstream pins or installed
system packages were upgraded. The rebuilt component SHA-256 was
`81ed1d81ce382316633ca1257e66fa7bd2184698e3c6ed7309bc51d9627c6496`.
This documentation snapshot is not a tested source revision.

The [summary](assets/gz_handler_lifetime_20261126/summary.json),
[ownership comparison](assets/gz_handler_lifetime_20261126/ownership_comparison.json),
[repeatability pair](assets/gz_handler_lifetime_20261126/repeatability_pair.json),
and [asset hashes](assets/gz_handler_lifetime_20261126/manifest.json) are retained.
The [full evidence bundle](assets/gz_handler_lifetime_20261126/evidence_full.json.gz)
contains receipts, frozen source/install hashes, scripts and their preserved
versions, probe binaries and sources, consoles, process/signal traces, maps,
host samples, input/build identities, regression XML and clean-import checks.
Raw runtime output remains under `artifacts/benchmarks/` in the named run roots.

Provenance is partial because no blocked stack was captured for the later
non-exits, and the non-ptrace population uses native launch-child statuses and
process ownership rather than a trace of every short-lived descendant. The
targeted pair retains output rows and image hashes, not per-frame raw sensor
contexts; it cannot support input-byte parity or full-matrix repeatability.

## Ownership proof and patch boundary

`GzSimulationInterfaces` stores handlers in
`std::vector<std::unique_ptr<HandlerBase>>`. At the pinned revision,
`HandlerBase` has no virtual destructor. Deleting its derived `SimulateSteps`
through that pointer is undefined behavior; the observed implementation skips
the derived destructor and its action-server member. The server keeps a native
RCL node handle alive even after the outer C++ node is released.

An evidence-only RCL interposer recorded node initialization/finalization,
context shutdown/finalization and library closes. On the valid baseline,
`gz_ros_control`, `controller_manager` and both controllers finalized. The
`gzserver` native node did not, nor did its context finalize. Context shutdown
returned successfully, then middleware unload preceded SIGSEGV. The earlier
[debugger capture](2026-11-26-gazebo-shutdown-debugger.md) separately recorded
live DDS threads during that unload boundary.

The patch adds a virtual base destructor and marks the existing action-handler
destructor as an override. It changes neither simulation updates nor sensor,
state-reporting or estimator code. On the patched full-lab trace, all five
native nodes finalized, then context finalization returned, then
`librmw_cyclonedds_cpp.so` unloaded. Public exit was 0 with no escalation or
leftovers. The rebuilt component was included in the run's frozen hashes and
loaded maps.

The regression constructs the real `SimulateSteps` handler with local transport
replies, deletes it through `unique_ptr<HandlerBase>`, and requires its weak
native node handle to expire. A subprocess bounds the old leaked node's effect
on the test runner. The corrected baseline returns 1 because the handle stays
alive; the patched test returns 0. The separate virtual-destructor contract
also fails before correction and passes afterward.

The final patch passes clean import, exact-diff verification, idempotent
application, removal of the latest patch, detection of that missing patch,
and reapplication on a disposable checkout at the unchanged pin. Nearby
canonical-state, proxy, simulation-interface and scene-state tests pass.

## Runtime populations and unfavorable results

Every live attempt used the public single-run workload: `single_facing_03`,
lab background, box/stereoscopic inputs, all three estimators, OWLv2 base
ensemble, target threshold 0.30, configured 10 Hz, 640×480, one repeat, 2 s
settle and 10 s capture, with GUI/RViz/overlay/video. The layout starts with
47 props; placement removes `c_chair_a`, leaving 46 background names plus the
target for final rollback. Cleanup and owner allowances were unchanged.

Runs used the workstation flock, isolated ROS domain 96, dedicated Gazebo
partitions, offline model loading, PID creation-time/session tracking and
five-second GPU/render-access samples. Harness bounds were 900 s overall and
360 s after an injected stop, with 10 s TERM and 5 s KILL emergency reserves.
No harness emergency reserve was used. Launch-internal escalation is still a
failed outcome even when the outer owner's `escalated` field is false.

| Population | Result | Interpretation |
|---|---|---|
| RCL trace baseline, `gz_shutdown_owner_20261126/gz/normal_retry` | Public 1; server SIGSEGV | Target and 46 props removed; retained native server node/context; valid failing ownership baseline. |
| RCL trace patched, same root `normal_verified` | Public 0; 95.43 s | Node/context release before middleware unload; all launch children clean. |
| Native-trace matrix, `gz_handler_lifetime_validation_20261126/gz/normal_1` | Public 1; 103.74 s | Server and RViz clean; GUI missed stop deadlines and was killed. Matrix stopped on this failure. |
| GUI attach probe without ptrace, `gz_gui_shutdown_20261126/gz/normal_1` | Public 0; 24.97 s | GUI/server/RViz clean; no debugger attach needed. |
| Daemonized-trace attach probe, `gz_gui_attach_traced_20261126/gz/normal_1` | Public 1; 103.66 s | GUI/RViz clean; server required KILL. Collector initially watched only GUI, so no blocked stack. |
| Expanded attach probe, same root `normal_2` | Public 0; 92.28 s | Both owned targets were eligible for capture; neither missed its deadline. No debugger attach occurred. |
| No-ptrace matrix, `gz_handler_lifetime_plain_20261126` | 3 normal and 3 active cancellations pass | Public 0 in all six; complete rollback; server, GUI and RViz clean; no escalation, drift or leftovers. |

The ordinary normal runs took 24.90–25.43 s. Active cancellations took
14.73–14.77 s overall and 3.71–3.73 s from the real measurement-triggered
SIGINT. Their runner status 130 is the expected clean-cancellation outcome.
The normal checks each captured 100 events. The final host check found no
owned processes and no compute GPU application, with GPU utilization 0%.

The non-exits remain failed schedules, not waived tracing artifacts. Tracing
substantially lengthened the workload; this observation does not establish its
cause. An owned-process-only attach collector was smoke-tested using a
process-local named-pid ptrace permission. It changes no workstation ptrace
setting, duplicates no shutdown signal, and bounds debugger collection to 5 s.
No blocked GUI/server stack was captured in these retries. Broader sweep,
startup and pending-request qualification remains open.

## Exclusions and build details

The first interposer attempt, `gz_shutdown_owner_20261126/gz/normal`, failed
before measurement: `RTLD_NEXT` could not resolve a DDS symbol in locally
loaded middleware and called a null address. Its source and binary are retained;
DDS hooks were removed before the valid baseline. This is a probe failure,
not evidence about product startup or the handler correction.

An initial test fixture used the root namespace and produced an invalid
`//simulate_steps` name. The corrected before-patch test uses a non-root
namespace and fails on native-node retention. A later CMake test configuration
appended the death-test style with a colon; setting the GTest flag directly
fixed that test-launch error. Neither failed fixture is counted as a valid
lifetime verdict.

The standalone baseline link cache referenced removed Gazebo vendor patch
versions. Two paths were resolved to the current SONAME links, physics 7.9.0
and rendering 8.3.0, already selected by the live loader. The normal Colcon
build reconfigured CMake with `--base-paths src`, `BUILD_TESTING=ON`,
`RelWithDebInfo`, two build workers and only `ros_gz_sim` selected. Preserved
package versions, commands and loaded hashes distinguish this from an
upstream dependency refresh.

## Repeatability scope

Two fresh, no-ptrace normal sessions on the patched build each scored the
single scene with 100 observations per estimator. Projective and Euclidean
trial estimates were identical across the pair; polar differed by
0.0003519058 m (about 0.35 mm) with scan noise still enabled. This is a
descriptive one-scene box/stereo result, not a universal tolerance or a full
scene/condition repeatability qualification.

The patch only affects Gazebo handler destruction. It provides no reason to
rerun the accepted Isaac repeatability matrix: Isaac rendering, physics,
scene operations during measurement and estimator code were unchanged.
A new controlled cross-simulator comparison would still need matched fresh
build/input provenance for both backends; the older historical comparison
does not become matched evidence through this shutdown fix.
