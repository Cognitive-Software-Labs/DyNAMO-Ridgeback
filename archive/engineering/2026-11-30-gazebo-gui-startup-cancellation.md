# Gazebo GUI cancellation at construction and event-loop entry

Recorded dates: 2026-11-30
Tested revisions: `eb6d3fdabba6ded33aaa2600bef1e720adcd7a1f`, `a6c67affcd35fb633656f8e7a47dbf525c514465`
Provenance: partial

## Result and boundary

Three controlled GUI cancellations before application construction pass with
native exit 0, no escalation or leftovers, and a responsive server before and
after each GUI verdict. The first control at event-loop entry fails: the GUI
requires SIGTERM after its unchanged five-second SIGINT allowance. It exits 0
after that escalation, which is still a failed shutdown outcome. The remaining
qualification matrix stops at this failure.

The server continues answering world-list and full-state requests after the
failed GUI check and then stops normally. This separates the GUI failure from
intentionally stopping its provider. The immediate-release event-loop control
does not establish when the actual Qt quit callback completed; the cause of
that failure is established by a separately labelled diagnostic below.

## Frozen input and isolation

The first revision covers construction and immediate-release controls; the
second covers the Qt call-through diagnostic and differs only in documentation.
Both contain the integrated core, provider and ROS
initializer corrections. No product source or installed library changes for
these GUI checks. One current `Gui.cc` translation unit gains timestamp records
and a two-second diagnostic hold at a selected phase; unchanged GUI objects are
relinked using the current CMake recipes and installed patched core. The build
takes about 5.50 seconds and recorded input/header hashes remain unchanged.
Private GUI SHA-256 is
`2af2d58fdb1a265463441c6a7fd630b3f6e1ddcf23625d84e5652648a7ac262a`;
GNU build ID is `442598f78feda271dd38946e7274034837069524`.

The real installed ROS server uses `empty.sdf`, namespace `r100_0001` and
simulated time. The GUI uses the product GUI configuration and `tools/gpu-run`;
the NVIDIA GL check passes. A successful `/gazebo/worlds` reply containing
`empty` and `/world/empty/state` reply precede GUI launch and follow its verdict,
including a failed verdict, before the provider receives its own single SIGINT.
Maps establish the private GUI and installed core, provider and ROS component.
For every measured GUI, the controller's owned process and phase-recorded native
PID are identical, so the recorded GUI status belongs to that process.

The initial host check reports GPU utilization 82% with two active compute
clients. After the user's recheck request, utilization is 0% and both clients
are confirmed in OS `stopped` state over three samples, with unchanged CPU
times. They retain GPU allocations. The additive admission policy permits only
their exact PID/creation identities while stopped; it still rejects active or
new compute clients and utilization above 20%. The original no-client probe
remains unchanged. This paused-client population is recorded explicitly; no
claim about active GPU contention follows. The probe sends those clients no
signals and neither stops nor resumes them.

## Schedules and outcomes

| Attempt | GUI boundary and release | GUI status | Escalation | GUI-controller elapsed |
|---|---|---:|---|---:|
| Construction 002 | Before application construction; release after registered creation callback receipt | 0 | None | 0.413 s |
| Construction 003 | Same schedule | 0 | None | 0.383 s |
| Construction 004 | Same schedule | 0 | None | 0.375 s |
| Event loop 001 | Before `app->exec()`; release immediately after sending SIGINT | 0 | SIGTERM at 5 s | 6.602 s |

The construction cases record signal request, callback receipt, then barrier
release in that order. They cancel before the normal GUI runner/event loop is
entered and do not establish complete rendered-workload shutdown. All twelve
before/after server queries succeed and all three providers exit 0.

The event-loop case records entry to the hold, one SIGINT and immediate release.
It does not use the temporary creation callback as a receipt because that
callback no longer exists at this boundary. The process only returns from
`app->exec()` around the later SIGTERM. Both post-verdict server queries succeed;
provider exit is 0, inputs remain unchanged, and there are no owned leftovers.
This demonstrates the failing schedule, not the exact lost-quit mechanism.

An earlier attempt 001 fails in controller preflight because a non-root user
cannot read `/proc/1/ns/pid`; no provider or GUI starts. The corrected controller
checks host PID 1 `systemd`, PID-namespace status fields and permitted namespace
links, retaining the permission limitation. That setup failure is not a product
verdict or one of the three valid construction repetitions.

## Evidence and remaining work

A diagnostic-only Qt call-through helper intercepts the real
`QCoreApplication::quit()` symbol and forwards each call exactly once. It logs
entry/return, call identity, PID/TID and the resolved real target. Only the GUI
command preloads it; the provider and Python controller do not. The helper's
source, ELF, two build attempts and final warning-free build are retained.
Its SHA-256 is
`9fd874553898b37dd263e39712487fcb7b40d9b4aa8099dc4d962d19e0107def`.

The diagnostic holds the same main-thread pre-exec boundary and releases it
only after matching post-SIGINT entry and return from the real quit function.
The caller maps to `SignalHandlerPrivate::OnSignal(int)` in packaged
`libgz-common5.so.5.9.0`; the forwarded target maps to `QCoreApplication::quit()`
in `libQt5Core.so.5.15.13`, both at their frozen hashes.

| Diagnostic event | Monotonic time, seconds |
|---|---:|
| GUI holds before event-loop entry | 320427.467535 |
| SIGINT requested | 320427.468903 |
| Real Qt quit entered | 320427.468931 |
| Real Qt quit returned | 320427.468932 |
| Pre-exec barrier released | 320427.469063 |
| SIGTERM requested after existing grace | 320432.508391 |
| Event loop returned | 320432.523755 |

Thus the real quit call completes before the loop can start, yet the later loop
does not exit until SIGTERM. The first quit request is ineffective across this
startup boundary. Native status is again 0 only after escalation, so the
diagnostic reproduces failure. All four server queries succeed, provider status
is 0, and no owned leftovers or recorded input drift remain. External compute
clients remain stopped, untouched by the test.

Interposition loads Qt earlier and changes timing; this diagnostic is a distinct
population. The preceding immediate-release control reproduces escalation
without the Qt helper. A correction must also pass matching checks without the
helper; the diagnostic alone is not acceptance of a fix.

Inputs, source diffs, controllers, GUI ELF, flags/link recipes, resource checks,
GL information, maps, phase logs and receipts are preserved under
`artifacts/benchmarks/startup_corrections_20261127/gui_startup_evidence_20261130/`.
The `construction/`, `event_loop_immediate/` and `qt_quit_diagnostic/` subdirectories retain original
absolute paths into private worktree artifacts. Build and consolidated host
receipts are adjacent in `gui_build_20261130/`. The complete vendor environment
and unchanged object population are not archived; provenance is partial.

The quit-call diagnostic establishes the startup loss above. A maintained GUI
correction and revalidation remain pending. The frozen full public startup,
normal completion, active cancellation, recovery and Isaac/RViz checks remain
open. These observations do not qualify full benchmark or SDK shutdown.
