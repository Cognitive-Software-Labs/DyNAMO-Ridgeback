# Live startup cancellation: first edge-case result

Recorded dates: 2026-11-27
Tested revisions: `4314dcaf2008ae76eeb7ae2137e3af225f465964`
Provenance: partial

## Verdict and held scope

The first valid new Gazebo single-run edge case fails: Ctrl-C during startup,
before scene operations or capture, returns public status 1. The readiness
gate's interrupted child becomes status 254 through `ros2 run`, which its
launch treats as a failure. Independently, the server and GUI miss the existing
five-second SIGINT deadline and require SIGTERM. Both eventually exit cleanly
after that escalation. This is a failed cancellation, not a successful stop.

A control with signal observation disabled reproduces both outcomes. A fresh
normal recovery job then passes with complete scene rollback and clean
server/GUI/RViz exits. No valid attempt leaves owned processes behind, changes
frozen product/install identities, or reaches the external harness timeout.
No product source, dependency patch or installed executable was changed.

The declared stop-at-first-unexpected-result rule holds the remaining pending
spawn/delete, repeated-interrupt and child-death cases, Isaac edge cases, and
both backends' sweep cases. They were not run and are not passes. The prior
[ordinary completion/cancellation checks](2026-11-26-gazebo-handler-lifetime.md)
remain a different, passing population; this startup failure does not undo the
demonstrated handler-leak correction.

## Workstation and method

Real-host preflight found 0.8% mean CPU use, load averages 0.24/0.22/0.19 on
32 logical CPUs, 77.95 GiB available RAM, and GPU utilization 0% with 351 MiB
allocated. No GPU compute application or competing simulator was observed.
The qualification flock was available and render-device access worked.
Each attempt rechecked load, memory, GPU applications and ROS-domain conflicts.

Runs acquired that flock and used isolated ROS domain 94 and a dedicated
Gazebo partition. The workload retained the lab layout, `single_facing_03`,
640x480, OWLv2 base ensemble at threshold 0.30/configured 10 Hz, box/stereo,
three estimators, GUI/RViz/video/overlays, 2 s settle and 10 s capture.
Product cleanup/termination allowances were unchanged.

A same-PID exec wrapper supplied terminal stdin and recorded the public owner
group. The controller sent one SIGINT to that foreground group after the
backend process-start event. Both valid startup attempts confirm no scene
operation or capture had begun. An evidence hook enabled the single-run
owner's existing optional JSON report; lightweight method/process records and
launch-native child statuses supplemented it. No ptrace or debugger was used.

The first valid attempt recorded the supervisor accepting SIGINT. The control
left `signal.signal` untouched; its owner report independently records
`operator_interrupted: true`. Both reports show configuration stop finishing
before environment stop begins. Correct ordering therefore does not imply
clean startup cancellation. Their outer process-group reports say
`escalated: false`, but launch-internal logs record SIGTERM for server and GUI
and the inner launch returns 1. Both evidence levels must be retained.

Harness bounds were 900 s overall and 360 s after the trigger, with 10 s TERM
and 5 s KILL emergency reserves. Those emergency reserves were not used.

| Attempt | Result | Interpretation |
|---|---|---|
| `startup_cancel_1` | Excluded | Signal-observer closure recursively called itself, disrupting cancellation. Preserved as a probe error, not a product verdict. |
| `startup_cancel_2` | Public 1; stop 6.87 s | Valid startup trigger; gate 254; server/GUI need SIGTERM; no owned leftovers. |
| `startup_control_no_signal_observer` | Public 1; stop 6.79 s | Same failure with product signal handlers untouched; no owned leftovers. |
| `recovery_after_startup_failure` | Public 0; 23.98 s overall | One scored trial for each estimator; target and 46 remaining background props removed with successful absence checks; no escalation or leftovers. |

No benchmark entities were requested in the startup cases, so rollback is not
applicable there. The recovery job verifies actual entity cleanup while its
provider remains alive. Final host inspection found no owned process or GPU
compute application, GPU utilization 0%, and 78.14 GiB available memory.

## Diagnosis boundary and next correction

The readiness executable spins without catching cancellation. Its traceback
ends in `KeyboardInterrupt`; the `ros2 run` owner prints an interrupt and
returns 254, which `interactive_launch` rejects as an unexpected child exit.
Handle deliberate cancellation explicitly at that gate while preserving real
readiness errors. Do not globally waive 254 as harmless.

Gazebo logs show that the server received SIGINT, then continued creating
simulation interfaces before requiring SIGTERM. Source has `Stop()` clear
`running`, while the later `Run()` sets it true again; the ros_gz startup worker
initializes the server and then enters its blocking run. This supports a lost
early-stop-state investigation. GUI initialization also precedes its main
event loop. The exact server/GUI cancellation correction is not yet validated;
no blocked native stack was captured. Preserve this untraced startup schedule
separately from the older traced steady-state non-exits.

## Preserved evidence and limits

Runtime root: `artifacts/benchmarks/lifecycle_edges_20261127/`.
The [summary](assets/lifecycle_edges_20261127/summary.json),
[declared plan](assets/lifecycle_edges_20261127/declared_plan.json),
[initial load check](assets/lifecycle_edges_20261127/preflight.json),
[postflight](assets/lifecycle_edges_20261127/postflight.json), and
[asset hashes](assets/lifecycle_edges_20261127/manifest.json) are retained.
The [full text bundle](assets/lifecycle_edges_20261127/evidence_full.json.gz)
contains every receipt, probe version/snapshot, console, owner report, marker,
host sample, source/install hash and recovery output row. The invalid signal
wrapper was corrected and CPU-smoke-tested before the valid attempts.

Provenance is partial: launch-child statuses and process ownership are retained,
but every short-lived native descendant is not traced. Model/SDK binaries,
raw runtime video and temporary launch files are not vendored. Proposed pending
response-delay instrumentation is present in the probe but was not exercised
and has no qualification verdict.
