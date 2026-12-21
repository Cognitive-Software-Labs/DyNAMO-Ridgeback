# Gazebo initial-state wait and initializer lifetime

Recorded dates: 2026-11-28
Tested revisions: `2e897cf1042a5dcc0444776a149f0400796a736d`
Provenance: partial

## Result

One CPU-only diagnostic locates the remaining five-second startup-cancellation
wait in condition-variable destruction while a live initial-state callback is
waiting. Actual transport-node deletion takes only 95 microseconds; ROS context
shutdown takes 241 microseconds. Separately, the detached initializer has not
recorded completion before interface destruction. Both lifetime boundaries need
correction. Native cancellation still fails: SIGTERM is required after 5.005
seconds, followed by exit 0. No crash, input drift or owned leftover is observed.

This follows the [core stop-intent correction](2026-11-28-gazebo-startup-stop.md).
It is diagnosis, not passing native, GUI or full-workload qualification.

## Method and provenance

The product source, maintained patches and installed core remain at the listed
revision. Four copied translation units add phase-only observations to
SceneBroadcaster, the adapter owner, interface initializer and proxy request.
The previously built diagnostic core is reused. A derived condition variable
records destructor entry; an empty node deleter records the same-position actual
delete. Compile-time size/alignment checks preserve their layout, and the
original deletion order, callbacks, waits and deadlines remain unchanged.

The empty-world derivative changes only the SceneBroadcaster filename to the
absolute private plugin path. Loaded maps verify the exact private core,
adapter and plugin. The controller repeats the original pre-blocking-run phase,
sends one SIGINT to its verified owned process, observes the stop callback and
releases the startup barrier. SIGINT grace remains five seconds; no debugger,
signal forwarding, GUI, sensors or GPU workload is introduced.

The attempt holds the shared workstation lock, uses domain 97 and its isolated
Gazebo partition, and starts at 7.0% CPU with 59.69 GiB available RAM. Another
job retains most GPU memory, so GPU checks remain held. Only one attempt runs.

Sources, phase diffs, original copies, compile/link receipts, world derivative,
maps, console, phase times, input hashes and postflight are preserved under
`artifacts/benchmarks/startup_corrections_20261127/gazebo/`, in
`state_sync_probe_001/`, `state_sync_probe_build_receipt.json` and
`state_sync_attempt_001/`. Receipts retain original private-worktree paths.
The complete vendor installation was not archived; provenance remains partial.

## Observed order

All times below are native monotonic seconds from this attempt.

| Event | Time or interval |
|---|---:|
| StateService enters its wait | 131321.542106 |
| Condition-variable destructor enters | 131321.554834 |
| State wait returns after timeout | 131326.542163 |
| Actual transport-node deletion begins | 131326.542301 |
| Node deletion duration | 95 microseconds |
| CV destructor entry to node deletion entry | 4.987467 s |
| Complete server reset duration | 4.998349 s |
| Proxy returns; interface creation enters | 131326.542331; 131326.542335 |
| ROS shutdown | 131326.542423–131326.542664 |
| Interface implementation destruction begins | 131326.542668 |
| SIGTERM request | 131326.549024 |

```mermaid
sequenceDiagram
    participant I as Initializer and local state callback
    participant O as Server owner
    participant C as Controller
    I->>I: Enter state wait
    O->>O: Enter CV destruction while callback waits
    Note over I,O: CV destruction to node deletion takes 4.987 s
    I->>I: State wait times out after 5.000 s
    par Short node deletion
        O->>O: Delete node in 95 microseconds
    and Initializer resumes
        I->>I: Proxy returns and interface creation starts
    end
    O->>O: Shut down ROS in 241 microseconds
    O->>O: Begin interface destruction
    Note over I,O: Worker completion is not observed before destruction
    C->>O: SIGTERM after server reset has returned
```

This diagram describes the single diagnostic attempt. It shows neither a proven
crash nor SIGTERM causing the recorded destructor progress.

The callback runs on the initializer's thread: the initial transport request is
dispatched locally in process. Its wait begins before CV destruction, so the
ownership schedule is observed rather than inferred from a missed timing window.
Node deletion and ROS shutdown are short and follow the retained wait. SIGTERM
arrives after server destruction returns; it did not cause that progress.

Neither interface-creation return nor worker-return is recorded before interface
destruction or process exit. This does not prove a crash or characterize every
worker instruction. It establishes that normal completion before owner teardown
is not demonstrated; source independently shows detached execution without an
owned join.

## Correction boundary

SceneBroadcaster must wake and drain its state callback while the condition
variable, message and mutex remain alive. ROS initialization needs an owned
worker, stop requests before provider destruction, and a join before context
shutdown or interface/proxy member destruction. Existing action handlers require
context shutdown before their own destruction, so joining the initializer does
not imply moving handler destruction earlier. Joining before a blocked provider
request can be released would introduce a wait cycle.

Keep normal state synchronization, API restart, ordinary timeout behavior and
existing error visibility. Neither extending timeouts nor reordering ROS shutdown
alone addresses the demonstrated ownership boundaries. Separate maintained
patches and focused proof precede another combined native attempt; all remaining
repetitions, controls and broader qualification stay held.
