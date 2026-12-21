# BENCHMARKING — Readiness-gate cancellation correction

Status: **component correction complete; combined validation pending**. The
[lifecycle reference](../target_distance_benchmarking/overview.md#shutdown-lifecycle)
owns the implemented status/cleanup and guarded-startup contract. The
[shutdown plan](BENCHMARKING_shutdown_lifecycle.md) coordinates integration with
Agent B's [Gazebo early-stop investigation](BENCHMARKING_gazebo_early_stop.md).
The [benchmark backlog](../target_distance_benchmarking/BACKLOG.md#benchmark-shutdown-qualification)
owns the remaining qualification gap.

## Outcome and evidence boundary

An interrupted readiness gate must release its ROS resources and report explicit
cancellation. The benchmark configuration must start downstream nodes only when
the gate completes normally and the launch is not stopping. Real child errors
must remain failures.

The retained startup-cancellation record contains two valid failures, including
a control without signal observation,
and a passing fresh recovery. It separates the gate's status 254 from Gazebo's
independent SIGTERM escalation. The excluded recursive observer attempt is not
a product baseline.

The preceding gate let `KeyboardInterrupt` escape `rclpy.spin_once()`, bypassing
its explicit final cleanup. `ros2 run` exposed the interrupted child's negative
signal status as shell status 254. The corrected gate returns explicit 130,
performs shielded cleanup, and guards the benchmark exit callback and deferred
startup action against shutdown. The existing warn-and-proceed timeout remains.
Focused regressions and standalone real ROS direct/wrapper/callback checks pass;
Gazebo's separate early-stop failure still holds the combined route open.

## Ownership and constraints

Agent A may change:

- [The shared readiness executable](../../src/ridgeback_autonomy/ridgeback_autonomy/common/launch_wait.py).
- [The benchmark gate callback](../../src/ridgeback_autonomy/launch/target_benchmark_config.launch.py).
- Focused readiness tests under `src/ridgeback_autonomy/test/` and the relevant
  cases in [launch-layout tests](../../src/ridgeback_autonomy/test/test_launch_layout.py).

Read [ROS signal helpers](../../src/ridgeback_common/ridgeback_common/ros_signals.py),
[the launch owner](../../src/ridgeback_autonomy/ridgeback_autonomy/benchmarking/interactive_launch.py)
and [single-run supervision](../../src/ridgeback_autonomy/ridgeback_autonomy/benchmarking/single_run.py)
as contracts. Changes to those modules require coordination and a demonstrated
need; they are not default edit targets. Agent B owns Gazebo/dependency changes.
The coordinator owns shared references, backlog/index links and final evidence.

Preserve publisher/TF/service readiness checks, namespace behavior, existing
timeout values, ordinary startup and measurement behavior. In particular,
`launch_wait` currently warns and exits 0 on timeout; this correction must not
silently change that fallback policy. Do not globally accept 254 or treat every
nonzero gate exit as cancellation. No fixed startup sleep, new watchdog or full
repeatability rerun is part of this correction.

## Implementation sequence

1. Record the starting revision and dirty state. Read the shared guidance and
   inventory the gate's benchmark, exploration, manual-mapping and SLAM callers.
   Identify which callers depend on its normal exit and timeout contract;
   preserve those contracts without broad caller rewrites.
2. Add failing focused regressions for interrupted waiting, cleanup after an
   interrupt, and parent startup after a cancelled/failed gate. Use existing
   test seams and fake launch events before adding integration machinery.
3. Make `main()` return a status and propagate it with `sys.exit(main())`.
   Reuse `init_owned()`, bounded `spin_step()` and appropriate shielding so an
   interruption is handled outside an executor step. Cover interruption before
   node creation as well as while waiting.
4. Catch the expected interruption paths, including `KeyboardInterrupt` and
   `ExternalShutdownException`, and return explicit status 130. Use `finally`
   for safe destruction of resources actually created and context shutdown;
   a repeated interrupt must not split that cleanup. Preserve genuine startup
   errors and their nonzero outcome.
5. Replace unconditional benchmark gate chaining with a checked exit callback.
   When the launch is stopping, return no startup actions, including when the
   gate happens to exit 0 at the same time. Otherwise allow normal status 0
   to start the existing configuration once; nonzero exits must not start it.
   Preserve the launch owner's failure propagation and its context-dependent
   acceptance of status 130.
6. Audit normal launch construction for the shared callers, then rebuild only
   the needed package in the assigned build/install root. Run
   `tools/check_dependencies --profile all` before building and retain
   `--base-paths src` to exclude artifact snapshots from package discovery.
   The `launch_wait` executable is an installed copy: verify its SHA-256 against
   the edited source under `install/ridgeback_autonomy/lib/ridgeback_autonomy/`.

## Focused proof

| Case | Required result |
|---|---|
| Readiness already satisfied | Gate status 0, resources released, one normal downstream startup |
| Existing timeout fallback | Same warning/status-0 behavior and timeout value as the baseline |
| SIGINT during waiting | Explicit gate status 130, cleanup completed, no traceback-driven status 254 |
| Interruption during initialization | Only created resources are cleaned; no unbound-resource or double-shutdown error |
| External ROS shutdown | Controlled nonzero interruption outcome; parent accepts it only when already stopping |
| Second interruption during cleanup | Cleanup finishes within existing bounds; no abandoned node or unintended child startup |
| Genuine gate error | Nonzero failure remains visible and downstream nodes do not start |
| Gate exit 0 racing launch shutdown | No downstream startup after cancellation |

Run unit/launch-event tests first. Then, in the exclusive test lane, use a real
CPU-only ROS gate subprocess with an isolated domain, disposable readiness
publisher and unique topic. Exercise both the direct executable and the actual
`ros2 run ridgeback_autonomy launch_wait` wrapper. Record parent/child statuses,
trigger timing and process cleanup; verify status 130 survives the wrapper.
Use a controlled launch fixture with a downstream marker to prove no-start
behavior. A missing timing window is inconclusive and must not count as a pass.

The gate's standalone cancellation and launch-fixture proof are Agent A's
independent acceptance. A full public startup cancellation with only A applied
may still return 1 because Agent B's server/GUI escalation remains unresolved.
Retain that failure and demonstrate that the gate no longer contributes 254;
do not waive the remaining escalation to make A appear globally qualified.

## Parallel work and shared test lane

Follow the [shared isolation and test-queue protocol](BENCHMARKING_shutdown_lifecycle.md#parallel-work-and-integration).
Agent A prepares its correction and lightweight CPU-only unit tests in a private
worktree/source directory with private build/install/log outputs. Symlinked
Python modules count as source drift: do not edit the checkout used by B's
measured job or mutate its install. Standalone live ROS gate tests use the
exclusive integration lane even though they need no GPU. Preserve the input
and installed identities and every failed or excluded attempt.

## Handoff and completion

Deliver the narrow source/test diff, regression results, rebuilt executable
identity and standalone/parent-fixture receipts. Give the coordinator the
shared-caller audit and exact remaining failures. Product code is tracked
normally here; external dependency patch work belongs to Agent B.

After both corrections are integrated, the coordinator reruns the original
early-start public cancellation trigger with the signal-observer-disabled
control, checks gate status 130 and no downstream startup, and requires no
server/GUI escalation or owned leftovers. Follow with normal completion,
active cancellation and fresh recovery. Only that combined acceptance resumes
the held live edge-case matrix.

The coordinator updates implemented behavior in the maintained references and
archives dated evidence in the code change that establishes it. Rebuild
Graphify after product code changes and run the required documentation checks.
Close this plan when A's focused proof passes and its integration result and
remaining B-specific limits are recorded; do not call all lifecycle
qualification complete from the gate correction alone.

## Archived evidence

- [Readiness cancellation and guarded startup proof](../../archive/engineering/2026-11-27-readiness-cancellation.md)
- [Startup cancellation, independent control and fresh recovery](../../archive/engineering/2026-11-27-live-startup-cancellation.md)
