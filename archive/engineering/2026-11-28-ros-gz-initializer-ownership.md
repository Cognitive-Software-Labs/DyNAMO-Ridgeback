# ROS simulation-interface initializer ownership

Recorded dates: 2026-11-28
Tested revisions: `5fc7d297c070f5f53712d6d8d7219b064144ae80`
Provenance: partial

## Result and scope

The ROS initializer is owned and joined before its context or interface members
are destroyed. The production stop/creation primitive and owner-order helper
pass six focused tests. A genuine package build and all four selected CTest
targets then pass: 11 cases, zero failures/errors, 4.36 seconds. Loader evidence
verifies the newly built component, including the handler lifetime death-test
child. No simulator, rendering, sensor, detector or GPU workload runs.

This independently addresses the detached-worker gap in the
[state-sync diagnosis](2026-11-28-gazebo-state-sync-lifetime.md). It does not
qualify complete native shutdown: the provider's pending state callback still
needs a separate safe cancellation/drain correction. Combined native, GUI and
full-workload checks remain held.

## Tested state and correction

The listed root revision plus dirty maintained patch
`ros_gz_sim_initialization_shutdown.patch` is tested. Patch SHA-256 is
`ec52be85c09976ecceb77472c60cf3b5a4dbc8e38acfbe8cbf540fe08529338b`.
It follows the unchanged bridge, scene-state and handler-lifetime patches on
ros_gz pin `5912bfe7976a79d2cc9f373b2d40a8a3a3e33da2`. Source, patch,
hashes and receipts are retained under
`artifacts/benchmarks/startup_corrections_20261127/ros_initializer_evidence/`;
build/import/install receipts are in the adjacent `ros_initializer_integration/`
and `ros_initializer_install/` directories. The full vendor environment is not
archived, hence partial provenance. The later commit is not a tested revision.

The owner performs stop request, provider release, initializer join, ROS shutdown
and interface destruction in that order. The existing action worker requires
context shutdown before handler destruction; moving handler destruction earlier
would introduce a different wait. Handler creation is serialized against stop,
and cancellation is published before waiting for a constructor that may itself
be in service discovery. The blocking initial-state call remains outside that
creation guard and relies on provider teardown to release it.

An initial `RunOnce` failure/cancellation skips interface construction and the
next run. Existing initialization error logging remains; `Join` also returns an
error receipt. Historically logged-only errors do not gain a new process-status
API. No product timeout, watchdog, dependency pin or normal state content changes.

## Verification and lineage

The six tests exercise the exact production primitive and owner teardown helper,
including blocked initialization, late-creation rejection, normal completion,
error receipt, destructor join and stop during guarded discovery. This is
positive unit proof. An absent helper or facade on the old source is not counted
as a behavioral red test; the retained native lifetime failure is the baseline.

The private proxy layout changes. CMake's actual dependency audit identifies
16 affected translation units out of 19 component sources, all recompiled;
the other three have unchanged inputs. Existing tests using that layout also
recompile. All four focused CTest targets pass with isolated ROS domain 96,
Gazebo partition, packaged CycloneDDS configuration, writable logs and the shared
workstation lock. Preflight is 31.0% CPU with about 52 GiB available RAM.
Build-library precedence and actual loader records rule out accidentally testing
the old installed component. No owned test process remains.

The first main import check rejects the two newly created files until the
repository's standard intent-to-add marking is applied. That retained import
procedure failure runs no compiler or native test; the strict checker is not
weakened. All-profile dependency verification then passes.

Build component SHA-256 is
`bad7b0d1133cf0cec19e327a4bf631a3d1d239fd710bfa95c7408e1c91de96c4`;
installed component SHA-256 is
`4a300a296c235afd9e90924319389d7068375de694bfbf42457746227db15ea6`.
Both share GNU build ID `c647802ce65ca8895275422b8961e2332405e448`;
installation rewrites RPATH. The installed `gzserver` resolves to the rebuilt
executable, SHA-256
`1dcc1e91c76c6365db0b4409fcd0d7ec03ac977a4e1e426fd77c28b1094f8774`.
Original component/executable files are preserved before replacement.

The provider fix and another frozen native attempt remain required. Nothing in
these CPU-only component tests closes the broader lifecycle or repeatability
qualification.
