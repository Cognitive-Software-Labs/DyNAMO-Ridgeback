# Gazebo state-provider teardown and timestamp control

Recorded dates: 2026-11-28, 2026-11-30
Tested revisions: `3311c6fd6f5ef606ec8d3f482b07e534540f214e`
Provenance: partial

## Result and boundary

The maintained SceneBroadcaster correction passes all six focused provider
checks: pending-request cancellation, ordinary live timeout, copied service
handlers after destruction, API stop/restart, static state and the existing
synchronous/subscription/asynchronous state test. Every native status is 0,
with one executed case per XML record, no failures/errors/skips, no escalation
and unchanged recorded inputs. This is CPU-only component proof. Combined
native startup, GUI/RViz and full benchmark lifecycle acceptance are separate.

The static-state control initially fails. Full timestamp diagnostics reproduce
the failure with both the old and corrected provider: the test compares only
the fractional nanoseconds across a second boundary. The correction changes
that test to compare complete durations, retaining strict positivity and forward
progress. Provider runtime bytes do not change for this test correction.

## Tested state and retained inputs

The listed root revision plus dirty maintained patch
`gz_sim_scene_state_shutdown.patch` is tested. The final patch SHA-256 is
`3137f6e507efe7a6c03d86a26c78b664246db501b853a0cefda1eb01a5069336`.
It follows the Sensors and process-signal patches at unchanged Gazebo pin
`446a44335a45b704b4d36dabcc5508ee34eeb3d8`.

Evidence is preserved under
`artifacts/benchmarks/startup_corrections_20261127/scene_provider_evidence/`:
baseline and failed fixed attempts, timestamp diagnostics, final sources and
patches, patch-stack contract and final six-case receipts. Adjacent
`provider_final_validation/` retains the genuine CMake rebuild and dependency
checks. Original worker evidence remains under
`/tmp/dynamo-gazebo-early-stop-20261127-p3kz0cm_/artifacts/benchmarks/gazebo_early_stop_b/`.
The vendor environment is not fully archived; provenance remains partial.

The final test executable SHA-256 is
`a7fa83932c8f84ffa1785016daf4c56f966c9118fb3e60faefef686391540772`.
Core SHA-256 is
`b49316a726f60221e0a31b23426df458b9a3ffac1f5697dd324f5bba1aee967e`;
provider build SHA-256 is
`59a23d592afb162fb9faada6089486c0a13e25affea20172783713dbf9e7df7a`.
Actual maps establish these identities, including the dynamically loaded
provider for the restart and normal-state controls. Direct-source ownership
tests require the core and reject a different provider if one is mapped.

After these checks, the generated plugin install script updates both installed
library locations. Their SHA-256 is
`d8ddecc1e704643b716e57fc869d7693974be91c596b689199b7d19e950d01f3`;
both match the build's GNU build ID
`d5970a84c4cc0583ef00cced0458e96de2f522a8` and major-8 SONAME. The hash
difference is consistent with the generated RPATH rewrite. Before/after ELF
identities and preserved old copies are in adjacent `provider_install/`.
Installation alone does not establish actual loading in a later application.

## Failure comparison and normal-state control

The baseline pending-request test includes the actual old provider source.
It fails its teardown deadline/log expectations after about 5.33 seconds;
the ordinary live-timeout control passes. The corrected pending-request case
completes in 0.14 seconds, while the live timeout still takes about 5.13 seconds.
These distinguish destructor cancellation from weakening the normal timeout.
Copied real transport handlers reject a destroyed provider without accessing
its fields. The old destructive callback path is not deliberately invoked
after destruction to manufacture an undefined-behavior baseline.

An initial restart result is excluded from loaded-plugin acceptance because its
maps do not establish the selected provider. A supported private install-prefix
override then verifies the new provider. The first accepted static-state
attempt fails with fractional values `926102017 -> 27196580`; its seconds were
not recorded, so that original attempt alone cannot prove a rollover.

A subsequent diagnostic builds one private test translation unit from the
original fixture, adding full timestamp logs before the unchanged assertions.
It does not include the provider implementation or export a plugin factory.
Two private prefixes differ only in their provider symlink. The original world,
core and other plugin inputs remain fixed; actual maps establish both variants.

| Provider | Real timestamp progression | Simulation time | Iterations | Native outcome |
|---|---|---|---|---|
| Old installed provider | 1.932300868 to 2.033334693 s | 0.002 to 0.004 s | 2 to 4 | 1; fractional-time assertion fails |
| Corrected build provider | 1.948015684 to 2.048959734 s | 0.002 to 0.004 s | 2 to 4 | 1; fractional-time assertion fails |

Both complete timestamps advance. The test-only increment therefore compares
`seconds + nanoseconds` for its four positivity/progression assertions. It does
not alter simulated time, state messages, physics, rendering or timeout policy.
The final six-case run passes, including the unchanged existing state test.

## Isolation and limits

Builds and native tests are serialized under the shared qualification lock,
with fresh CPU/RAM and ROS-domain/Gazebo-partition checks. These worlds have
no rendering/sensor workload. Other users' GPU jobs remain running; their
presence holds GUI/Isaac acceptance but does not supply evidence about these
CPU-only tests. No owned domain/partition process remains after the probes.

The exact combined pinned diff, reverse/reapply and rejection of a second
application pass. A genuine CMake rebuild recompiles the changed test
translation unit; core and provider hashes remain unchanged by that increment.
This record does not close the previously failed combined application schedule
or qualify SDK helper outcomes, GUI startup, RViz shutdown or full workloads.
