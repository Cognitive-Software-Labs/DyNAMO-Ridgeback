# Gazebo shutdown debugger capture

Recorded dates: 2026-11-26
Tested revisions: `07026e8c7dc774480df047f09a3010ce1feb5265`
Provenance: partial

## Finding and boundary

A public single-run Gazebo benchmark completed its measured trial and scene
rollback, then its uninstrumented `gzserver` exited on SIGSEGV. A debugger retry
captured a CycloneDDS receive thread in `ddsrt_recvmsg` while the main thread
was unloading shared libraries through `rcutils_unload_shared_library`,
`rcpputils::SharedLibrary::~SharedLibrary`, and a `librmw_implementation.so`
finalizer. Other CycloneDDS receive and worker threads remained live. The
Sensors render thread had already reported that it stopped.

This establishes a ROS middleware library/object lifetime investigation, not
which object retained that state or which lifecycle correction is safe. No
product change was made. Normal shutdown remains failed; active cancellation
and broader qualification were not run because there was no supported
correction to validate. The earlier
[November 22 failure](2026-11-22-live-lifecycle-checks.md) has no native stack,
so these observations do not prove that both failures had the same cause.

## Method and retained inputs

The checkout was clean at the tested revision. Both attempts used the public
`target_distance_benchmark.launch.py` workload: `single_facing_03`, lab
background, box/stereoscopic inputs, all three estimators, OWLv2 base ensemble,
humanoid target, threshold 0.30, configured 10 Hz, 640×480, one repeat, 2 s
settle and 10 s capture, GUI/RViz/overlay/video and debug output. The lab layout began with 47 props; scene placement removed `c_chair_a`
before capture, leaving the expected 46 background entities plus one target
for final rollback. `setup_path` retained its required trailing slash.

Runtime evidence is retained at
`artifacts/benchmarks/gazebo_shutdown_20261126/`. The
[summary](assets/gazebo_shutdown_20261126/summary.json),
[full receipts, input/source hashes, dependency diffs, consoles, maps, host samples and probes](assets/gazebo_shutdown_20261126/evidence_full.json.gz),
and [all-thread native stack](assets/gazebo_shutdown_20261126/native_stack.txt)
are preserved with this record. The unchanged workload definition is the
[public launch source](https://github.com/Cognitive-Software-Labs/DyNAMO-Ridgeback/blob/07026e8c7dc774480df047f09a3010ce1feb5265/src/ridgeback_autonomy/launch/target_distance_benchmark.launch.py).
Dependency provenance records the actual nested revisions and recorded patches;
`tools/check_dependencies --profile all` passed before collection.

Each attempt acquired the workstation flock, isolated ROS domain 91 and Gazebo
partition `shutdown_debug_gz_20261126`, and tracked owned PID creation times,
process groups and sessions. Declared bounds were 900 s overall, 180 s after
stop injection, then 10 s TERM and 5 s KILL reserves. Neither attempt reached
a watchdog or needed escalation. This capture used GDB as server parent,
without changing ptrace, driver or system-wide core settings.

| Attempt | Result | Interpretation |
|---|---|---|
| `normal` | 26.072 s; public exit 1; gzserver exit −11 | 100 measurement events; target and all 46 background rollbacks returned no failures; no owned leftovers. CLI debugger prefix did not cross the nested launcher, so this is an uninstrumented reproduction, excluded from stack evidence. |
| `normal_retry` | 25.021 s; public exit 1; GDB exit 1 | Same 100-event capture and successful rollback; actual GDB parent and native stack; no owned leftovers. |

The corrected evidence-only observer applied a prefix to the `gzserver` Node
inside the nested launch. Both probe versions are retained. Probe source was
not changed during either attempt. Receipt checks found no frozen source or
installed-executable changes during collection.

## Loaded libraries and shared workstation

Live server `/proc/PID/maps` resolved core `libgz-sim8.so.8.15.0`, sim rendering
`libgz-sim8-rendering.so.8.15.0`, and
`libgz-sim8-sensors-system.so.8.15.0` to this workspace's `install/gz-sim8`.
The server executable resolved to `build/ros_gz_sim/gzserver`. The general
`libgz-rendering8.so.8.3.0` came from the ROS vendor installation. Full maps,
resolved paths, SHA-256 and dynamic SONAME data are in the retained bundle.
The Sensors plugin hash was
`2a3c868fd868edf168a26f5c8d1544846a3cf5a3a9c09db7bb4a399113d506a8`.

This rules out selecting a different installed Sensors plugin in these attempts.
The [existing Sensors patch](https://github.com/Cognitive-Software-Labs/DyNAMO-Ridgeback/blob/07026e8c7dc774480df047f09a3010ce1feb5265/patches/gz_sim_sensors_shutdown.patch)
addresses waiter wakeups and concurrent joining of the same rendering thread;
the captured middleware unload stack is a different failure boundary.

Real-host preflight found no heavy GPU/simulator job, NVIDIA GPU utilization
0%, 354 MiB allocated, and an Xorg graphics process. Display `:10.0` used the
NVIDIA RTX PRO 6000 renderer, driver 595.99.02; the account belonged to `render`.
Full-host process lists, GPU graphics and compute tables, and render-device
ACLs were sampled every five seconds throughout both attempts (six and five
samples). Final host state again showed 0% GPU and 354 MiB with Xorg. These
samples do not show competing heavy simulation or an access loss. Five-second
sampling cannot exclude brief contention or an unsampled ACL transition.
No DDS bind/free-participant error was observed; measured trials and scene
service cleanup succeeded. The historical port-collision and GPU-ACL hypotheses
were not established as causes of this crash.

## Limits and next proof

The owner signals every descendant. Under GDB this includes both debugger and
inferior; forwarding produced two logged SIGINT receipts in the debugger
retry. The uninstrumented attempt independently reproduced SIGSEGV, but this
signal perturbation limits exact equivalence. The catchpoint covered SIGSEGV
and SIGABRT without recording `$_siginfo`; the retry's exact fault signal and
address were not separately saved. After the complete stack/register/library
dump, GDB reported `Couldn't get registers: No such process`; its exit 1 is
not a native clean-exit verdict. No usable core was assumed or required.
The full-host baseline preceding collection was inspected interactively; only
in-run and final host snapshots are retained as files. These gaps are why
provenance is partial.

The next narrow proof is to identify which ROS node/context/participant remains
alive when `librmw_implementation` unloads, recording its creation and release
boundaries. The GzServer worker join and explicit ROS shutdown already exist in
the tested dependency source. The scene-interface detached initializer is not
present in the crash stack; changing it alone would not be an evidenced fix.
After an owner-lifetime correction is supported, repeat the unchanged normal
shutdown and active-cancellation cases with native child-exit and leftover
checks before widening qualification.
