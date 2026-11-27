# Readiness cancellation and guarded benchmark startup

Recorded dates: 2026-11-27
Tested revisions: `93377b372d42f6cf39690483c6d3647714c4ab81`
Provenance: partial

## Result and boundary

A narrow correction converts deliberate readiness cancellation to explicit
status 130, including through `ros2 run`, and prevents benchmark startup after
a cancelled/failed gate or launch shutdown. The pre-existing warning/status-0
timeout policy remains. This independently corrects the gate contribution to
the [earlier startup failure](2026-11-27-live-startup-cancellation.md); it does
not establish clean Gazebo startup cancellation or close the broader lifecycle
matrix.

The tested state was the listed base plus a dirty correction in a private
worktree. The four source/test files, tracked diff and hashes are preserved at
`artifacts/benchmarks/startup_corrections_20261127/readiness/source/`,
`source.patch` and `source_hashes.json`. The new test file is included in that
source snapshot rather than the tracked diff. Receipts retain the original
private paths and commands. The entire dependency/install environment was not
archived, hence partial provenance; this is not a test of the later commit hash.

## Failure mechanism and correction

The former executable used default rclpy signal handling and let an interrupt
escape `spin_once`, bypassing its explicit cleanup. The wrapper exposed status
254. The benchmark gate exit handler also unconditionally scheduled downstream
startup, including when shutdown had begun.

The correction uses the existing owned ROS signal helpers, holds interruption
until initialization resource assignment and executor steps finish, catches
expected interruption, and protects final node/context cleanup. Genuine errors
still propagate. The benchmark exit callback requires status 0 and a running
launch; its deferred startup action checks shutdown again. A status-0 exit racing
shutdown therefore starts no workers. No global acceptance of status 254,
timeout extension, watchdog or simulator/measurement change was introduced.

## Evidence

The focused before-state regressions retained ten failures and one pass. The
corrected readiness/launch-layout suite passes 70 tests, covering initialization,
waiting, external context stop, repeated signals during cleanup, preserved real
errors, topic/service/TF conjunction, and both deferred startup outcomes.
A stale test expectation was updated to include the already-maintained Gazebo
handler-lifetime patch. The private layout fixture used a read-only link to the
existing Clearpath world assets; neither dependency was changed.

The private one-package build passed after the all-profile dependency check.
The installed executable and source both have SHA-256
`219cd2699a501889865f71deafed4caef9bb5cbecae25c4f038a5e53e696c12b`.
The real-host CPU-only probe used isolated ROS domain 96, localhost DDS, unique
topics, the shared workstation lock and bounded owned process groups. It used
the actual gate directly, the real ROS wrapper and the product benchmark gate
callback in a controlled launch with a downstream marker.

| Probe | Gate result | Downstream behavior |
|---|---|---|
| Direct SIGINT while waiting | 130 | Standalone gate |
| `ros2 run` SIGINT while waiting | 130 | Standalone gate |
| Direct/wrapped publisher readiness | 0 in both | Readiness message confirmed |
| Direct/wrapped existing timeout | 0 in both | Warning/proceed policy retained |
| Product callback cancellation | 130; launch stopping | No marker; parent 0 |
| Product callback timeout | 0; launch running | One marker; parent 0 |

All eight subprocess checks passed with empty owned groups and no escalation
or forced cleanup. The first sandbox attempt could not initialize CycloneDDS
UDP interfaces and never reached the cancellation trigger. It is retained as an
excluded environment failure, not counted as a product pass or failure.

Preserved receipts are under
`artifacts/benchmarks/startup_corrections_20261127/readiness/evidence/`:
`unit/` holds failing-before and passing-after results; `build/` holds dependency,
build and executable identity checks; `live_A002/` holds the excluded attempt;
`live_A002_host/` holds the eight successful results and logs. The bounded probe
itself is retained as `live_probe.py`.

## Remaining qualification

The Gazebo early-stop investigation still needs a demonstrated mechanism and
supported correction for server/GUI SIGTERM escalation. Combined validation must
freeze the integrated executable/libraries and repeat the original untraced
startup trigger, later startup, ordinary completion, active cancellation and
fresh recovery. The pending-request, repeated-signal, child-death, Isaac and
sweep edge cases remain held. This shutdown-only correction does not require a
full measurement-repeatability rerun.
