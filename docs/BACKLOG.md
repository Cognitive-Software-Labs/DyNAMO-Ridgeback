# Documentation-backed engineering backlog

This backlog owns robot, exploration, deployment, and cross-cutting gaps.
The [target-distance benchmarking backlog](target_distance_benchmarking/BACKLOG.md)
owns benchmark tooling and controlled estimator-evaluation work. Each item
has one owner; cross-cutting prerequisites are linked rather than copied.

Only active, evidenced gaps belong here. Implemented behaviour belongs in the
technical references; dated experiments and migrations belong in the archive;
unselected alternatives belong in `docs/do_not_try_again/`. Closing an item means satisfying
its completion criteria and moving durable results to the relevant reference or
archival record, rather than retaining a crossed-out entry here.

## Isaac exploration recertification / P5

**Gap.** No statistically valid autonomous Isaac exploration baseline exists
for the current robot. The September 17–18, 2026 closed-loop qualification
passed its bounded gates; it did not qualify frontier exploration or supply a
matching Gazebo coverage comparison. Its noisy-seed tradeoffs motivate the
SLAM-source follow-up below. Earlier invalidated exploration numbers remain void.

**Completion criteria.** With corrected seating, regenerated maps, and the
qualified LiDAR pipeline, run autonomous exploration over 3–5 seeds per
comparison condition on a suitably quiet host. Establish a current matching
Gazebo baseline. P5 passes
only when 3/3 runs complete, coverage is at least the Gazebo mean minus 10
points, genuine aborts do not exceed the Gazebo maximum, and throttled headless
RTF is at least 0.8.

**SLAM-source follow-up.** Compare `front_only` and `merged` with matched
seeds at zero and configured noise during exploration. Investigate the noisy
seed-0 regression and larger EKF/SLAM yaw components using signed yaw traces
and total yaw error; component RMS values are not additive. Report per-seed
pose/map quality, coverage, aborts, and timing alongside aggregate results.
Keep `front_only` as the public default until a separate, evidence-backed
default decision addresses these tradeoffs and the exploration/P5 results.

**Context.** [Exploration evaluation](exploration/evaluation.md),
[Isaac lidar pipeline](isaac/lidar-pipeline.md), and the resolved orphan-lidar
investigation in the archived evidence below.

## Physical command-chain validation

**Deployment gate.** The hardware adapter is attach-only and autonomous motion
defaults off (`autonomous_motion_enabled:=false`). Keep it off until every open
gate below passes on the approved robot configuration.

**Qualified so far.** Every hop from Nav2 to the base carries `TwistStamped`
and delivers on the live graph (stationary, no goal sent). The
[commissioning guard](physical/commissioning_guard.md) bounds every source.
D1 (six bounded floor directions), D4 (live handover) and D5 (stationary
field-age acceptance) passed. The [driving](physical/driving_readiness.md) and
[feedback](physical/drive_feedback_diagnostics.md) references own installed
state; the [qualification plan](plans/PHYSICAL_remaining_qualification.md#driving-and-feedback)
schedules the trials and their acceptance counts.

**Open gates.**

- **D2.** Re-confirm deadman release, command loss and physical e-stop stops on
  the current build. Earlier observations remain historical evidence only.
- **D3.** Repeated abrupt and silent wireless input loss, neutral reconnect and
  restored input. One post-repair reconnect passed; repeated reliability and
  genuine silent report loss are untested. Manual recovery or link-connected
  status alone is not a pass.
- **D6.** Feedback fault while the wheels turn (raised), fault latch and
  supervised recovery.
- **D7.** Actual motor-link loss, including outgoing zeros that cannot be
  delivered, and recovery. It drops bridge packets; electrical CAN loss is a
  separate, untested case.
- **D8.** Measured stopping distance and clearance at the approved limits.
- **Abrupt starts.** Abrupt direction changes hit repeatable startup-transient
  aborts. Resolve physical versus feedback-timing causes before qualifying
  those profiles.
- **Collision-monitor bypass.** Manual mux inputs bypass the Nav2 collision
  monitor; optional software stop locks had no publishers during inspection.
- **P4, then P5.** Not yet run: the navigation TF chain, collision-monitor
  suppression and stale-source handling, Nav2 command-chain integration with
  the base, and then a bounded autonomous clear-space smoke. Both need explicit
  session approval.

**Completion criteria.** On the exact approved robot configuration, trace the
message type, topic, QoS, frame/timeout semantics, mux ownership, collision
monitor, controller input, e-stop, and deadman behavior from Nav2 to the base.
Reconcile drive feedback frequency targets and direct/aggregated fault
reporting, including complete controller-manager and EKF parameter reads.
Resolve any mismatch at the narrowest owning layer; then perform stationary,
lifted/blocked-wheel where approved, low-speed clear-space, stop, timeout, and
e-stop tests before enabling `autonomous_motion_enabled:=true`.

**Benchmark rerun.** The 2026-10-13 live trace found `controller_server`
subscribed to `odom`, which has no publisher on the robot (record under
[Archived evidence](#archived-evidence)). `nav2_params.yaml` now sets its
`odom_topic` to `platform/odom/filtered`, the topic `bt_navigator` and the
velocity smoother already use in every backend. Earlier simulator benchmarks
ran the controller without velocity feedback, so rerun any benchmark before
comparing it with results from after this change.

**Context.** [Exploration architecture](exploration/architecture.md#hardware-safety-boundary)
and the public hardware workflow in the [README](../README.md).

## Deferred hardware gates

The stationary sensor, host and perception work (S1–S10, P1–P3 in the
[qualification plan](plans/PHYSICAL_remaining_qualification.md)) closed on
2026-10-22 for the agreed scope. The gates below were deliberately not
qualified. Each needs a new scope decision; reopen it before the named use.

| Gate | Not qualified | Reopen before |
|---|---|---|
| LiDAR timeout recurrence | The 2026-09-18 simultaneous front/rear timeout is unexplained, and no loaded multi-hour soak ran (`tools/hardware/run_loaded_soak.sh` is ready). In-driver reconnect after a session reset is fixed and verified on both LiDARs ([troubleshooting](troubleshooting.md#hokuyo-drivers-stuck-reconnecting)). | Long unattended operation |
| Boot without internet time | The boot clock step passed three boots with internet time; the no-source path is untested. | Field use without internet time |
| Remote desktop continuity | Repeated-boot ownership and automatic VNC/proxy process recovery passed ([recovery reference](physical/ridgeback_recovery.md)). Network loss, display corruption, browser-side session persistence and vendor webserver reloads are untested. | Relying on the desktop across those events |
| D455 at 1280x720 | Not supported on the robot (user decision, 2026-10-29): no HD testing or development is planned. Raw HD to Thor exceeds the 1 Gb/s link, so Thor stays at 640x480; the one local HD check failed one of nine captures with a 166.8 ms source dropout. | Any hardware use of 1280x720, which first needs its own development and qualification |
| Hardware localization accuracy | Distance accuracy at taped marks (including off-centre), silhouette re-measurement and G1 target cases. Person detection scores sit near 0.3, leaving little threshold margin. | Quoting localization accuracy |
| IMU calibration | Factory calibration is accepted without a reference calibration; covariance stays reported as unknown. | Heading drift or SLAM smearing that points to the IMU |
| Battery health | Only pack voltage, total current and MCU/PCB temperatures exist; the battery model is unidentified. | Long or unattended missions that depend on battery health |
| Driving-stack cold boot | The guard unit's `After=network.target` does not wait for `wlp3s0` ([boot ordering](physical/commissioning_guard.md#boot-ordering-limitation)). The consumer plugin has one supervised post-install reboot check; the 2026-10-22 field driver and the repair's DDS-readiness helper have no reboot or cold-boot evidence. | Unattended power-up |
| Feedback timing under load | Field age and live queue timing are measured stationary and in short moving captures only; no sustained motion or CPU load. Ages exclude MCU, wire and kernel delay. | Long missions, or quoting feedback latency |
| Consumer CAN-ID check | The consumer learns CAN IDs from feedback without checking them against the robot declaration. | Changing wheel IDs or the controller configuration |
| Electrical motor-link loss | D7 drops CAN-over-UDP bridge packets; a physical CAN or power loss on the motor link is untested ([fault paths](physical/motor_link_fault_injection.md#electrical-link-loss)). | Relying on stopping after a motor-link hardware failure |

**Completion criteria.** A row leaves this table when a scope decision reopens
it as an active item with its own criteria, or when its gate is qualified and
the result is recorded in its reference.

## Missing physical operator procedures

**Gap.** The runbooks found three operator steps with no maintained procedure:
releasing the physical e-stop and confirming that motor fault 8 clears (or
recovering after a stop press in normal driving); writing the
`boot-baseline.json` that `verify_auxiliary_boot.py` reads (only its `boot_id`
field is documented); and pairing and trusting a replacement controller and
recreating `controllers.txt`.

**Completion criteria.** Each step has a verified procedure in the owning
runbook under `docs/physical/`, tried once on the robot with the physical stop
in reach, or a maintained tool that performs it.

## Optional physical organized-pointcloud qualification

**Status.** Separate optional follow-up; not a blocker for core D455 colour and
aligned-depth integration. The hardware input contract leaves pointcloud unwired
until its organization and correspondence are demonstrated.

**Completion criteria if needed.** Before wiring a RealSense pointcloud input,
prove `PointCloud2.height > 1`, colour-grid dimensions and row-major pixel
correspondence, frame/TF correctness, compatible timestamps, and documented
invalid-point representation/density. Preserve device/profile provenance and
application evidence. An unverified or unsuitable cloud remains disabled.

**Context.** [Camera pointcloud contract](target_localization/camera_stack.md)
and [PHYSICAL — Robot measurements and stationary sensor validation](plans/PHYSICAL_robot_measurements_and_validation.md#completion-and-separate-work).

## Camera-LiDAR calibration

**Deployment gate.** Resolve this before treating polar-profiling measurements
from the physical robot as valid. Hardware bring-up and data collection may
precede it, but deployment must not rely on camera-to-LiDAR projection results
until the completion criteria below have been satisfied.

**Gap.** Simulation has exact model transforms; a documented physical
camera-to-LiDAR calibration and clock validation is absent.

**Why it matters.** Polar mask membership projects a free-running scan through
that transform. Spatial or temporal error can select the wrong beams.

**Completion criteria.** Define and execute a repeatable target/measurement
procedure; record transform convention, uncertainty, storage/ownership, and
timestamp evidence; validate projected beams on independent poses/ranges and
under robot motion; document recalibration triggers. Do not silently tune polar
segmentation to absorb an extrinsic error.

**Context.** [Polar profiling](target_localization/polar_profiling.md) and the
stationary alignment check in
[PHYSICAL — Robot measurements and stationary sensor validation](plans/PHYSICAL_robot_measurements_and_validation.md#stationary-cameralidar-alignment).
That field check can expose a calibration problem without requiring a workshop
survey. It does not establish formal extrinsic uncertainty or moving-robot
validity; those parts of this gate remain open after an integration pass.

**Progress.** Stationary overlay captures on `r100_0160` show camera depth at
projected LiDAR pixels reading long, from about +1 cm below 1.5 m to +23 cm at
2.5–4 m; the cause is not separated. No flat-target test, calibration with
uncertainty or motion check has run, so polar profiling remains unqualified on
hardware. The [alignment session plan](plans/PHYSICAL_camera_alignment_session.md)
holds the prepared next session.

## Shared camera mast and bracket geometry

**Implemented.** One shared Xacro now supplies both simulators' mast and bracket.
The camera pose and retained backend decks are preserved; Isaac adapts the shared
boxes onto its existing chassis body. See [shared camera support](robot/geometry.md#shared-camera-support).

**Remaining gap.** Detailed hardware attachment dimensions and mass/inertia are
not fully measured. Focused stationary/turn checks passed in both simulators;
broader sensor/contact qualification and affected benchmark reruns remain required.
The implemented shared definition alone does not close this item.

**Completion criteria.** Record the remaining physical attachment dimensions
and measurement uncertainty. Qualify rendered/collision geometry, TF, sensor
self-occlusion and relevant contact behavior in both simulators, including
motion; correct any discrepancy in the shared source. Rerun the benchmarks
affected by the geometry change before quoting new results.

**Context.** [Shared robot geometry](robot/geometry.md#known-representation-differences)
and [Isaac additions](isaac/robot-model.md#hand-authored-parts). The
[field measurement visit](plans/PHYSICAL_robot_measurements_and_validation.md#quick-measurements)
supplies recorded offsets; mount photos were waived. Detailed
attachment dimensions and qualifying the shared assets remain owned by
this item, not prerequisites for the field visit.

## Deck basket and mast-top payload measurements

**Gap.** The simulated deck basket is provisional: the thesis bin's plan size,
rim and floor heights, seated on the deck. The mast-top enclosure and the mast
base plate are not modelled, and nothing models G1's hands reaching into the
crate. See [photographed payload](robot/geometry.md#photographed-payload-and-the-provisional-basket).

**Completion criteria.** Measure the crate's outside size, position and rim
height on the deck, the inserts and the enclosure's size and top height, with
their uncertainty. Update the shared Xacro and the Isaac colliders from them,
and recheck the parking task point and the 0.25-1.15 m overhead band against
them. Validate G1's reach into the opening before changing the 0.30-0.60 m band.

**Context.** [Parking scenarios](exploration/parking_scenarios.md#robot-height-and-the-basket).

## G1 detection in parking scenes

**Gap.** OWLv2 scores a Gazebo G1 at about 0.42-0.60 depending on the view, and a
static view scores the same on every frame. The parking detector now runs at
0.40, with search confirmation at 0.50 and hysteresis from 0.40 near the known
G1, which let `heading_90` and `no_feasible` reach planning. A
side-on G1 in front of a matching background (a steel column) still scored below
0.40 at one observation pose, and that relocalization timed out. Gazebo's
walking person scored at most 0.19; Isaac's demo world has no person, and no
second humanoid robot was tested. The 2026-11-05 detection-gaps record under
archived evidence holds the runs.

With G1 at a workstation out of the robot's sight (2026-11-08), G1 was confirmed
while the robot moved, but the static view after the stop scored 0.42-0.45 and the
first localization timed out under its 0.50 floor; a worktable edge and a panel end
inside G1's detection box became G1's position (1.25 m and about 1 m off), and one
run parked beside the wrong one and reported `MISSION_COMPLETE`. Since 2026-11-09
the robot turns toward a confirmed detection left off its camera axis, the first
localization accepts 0.40 on the confirmed detection's ray, and every position must
show G1's head and torso in depth ([G1 position check](exploration/architecture.md#g1-position-check)).
That check is qualified on Gazebo views only; the 2026-11-09 G1 position-check
record under archived evidence holds the runs.

A 2026-11-17 trial ran Gazebo's demo in the hospital ward Isaac uses, for clearer
screenshots. In `no_feasible` the head check re-seeded G1 0.55 m to its right
(0.57 m from ground truth); a pose beyond the panel passed planning and only the
live LiDAR check stopped the attempt. The head region had measured the far panel
behind a half-hidden G1, and the panel passed the torso check. A position with
depth above G1's height is now refused, and when the head region shows such an
object the surface estimate is kept if G1's legs agree
([G1 position check](exploration/architecture.md#g1-position-check)). Both
simulators now load the ward. On that code each completed `standard` (Isaac twice;
in its recorded run G1's heading was not estimated and it parked behind G1) and
Gazebo `no_feasible` refused as intended, with G1 0.05-0.15 m from ground truth in
Gazebo against 0.015-0.041 m in the warehouse. Open: the head region still misses
G1's head in oblique, close and partly hidden views; one Gazebo run estimated G1's
heading 65 degrees off from a view 0.68 m from G1 (14589 points on the forearm
band, against 41-506 elsewhere), which moved the parked bin behind G1 and the
reach to 0.607 m, and two reproductions near that pose gave no heading. The
2026-11-17 and 2026-11-18 hospital records under archived evidence hold the runs.
Since 2026-11-19 a heading is accepted only from a view that shows G1's lower legs,
so such a close view now gives no heading, and the mission steps back once to look
again ([G1 heading](exploration/architecture.md#g1-heading)). Why that fit went 65
degrees wrong is still unexplained; the gate refuses the view, not the fit.

**Completion criteria.** Measure detection over G1 headings, backgrounds and a
humanoid distractor in both simulators; qualify the head, torso and height checks
on Isaac and hardware depth (the real D455 is noisier beyond 4 m, where Gazebo G1s
were localized from up to 10 m); qualify the heading quality gate and the step back on
Isaac and hardware depth over several ward runs, and check the parked reach against
ground truth over several ward runs; decide whether a view that still gives no
heading after the step back needs a second viewpoint at another bearing.

## G1-relative parking order under pose uncertainty

**Gap.** Parking poses are ranked G1's right, left, front, rear, then diagonal
([G1 heading](exploration/architecture.md#g1-heading)), with a fixed 15° heading
margin. The heading estimator reports no per-estimate uncertainty, so the margin
cannot follow a weaker or stronger estimate, and G1's position error, which also
turns a pose's bearing, is not in it. One Isaac run has used the strict order
(2026-11-19), with valid poses on G1's right only; no run has yet chosen between both
sides or used the batches or budget, and a right class larger than the route-check
budget fails planning rather than falling to the left. In Gazebo, at 0.8-1.2 s a
check, the 10 s batch timeout ends a search after about 12 checks with
`planner_timeout`; the mission then neither explores nor parks, and returns to the start
only when that is shown safe ([planning timeout](exploration/parking_mission_states.md#incomplete-route-search)).

**Completion criteria.** Run the order live in both simulators; decide whether the
estimator should report an uncertainty (for example from the spread of the frames'
headings) and whether the position error should widen the margin; measure how often
the budget ends a search with a class incomplete.

## More than one G1 in a scene

**Gap.** The detector reports every humanoid without an identity. Once a G1 is
chosen, the mission keeps it by geometry only: among several detections it takes the
one at the chosen G1's expected image column, and relocalization samples must lie
within 0.75 m of the known position (2026-11-11, unit-tested). Nothing tells two G1s
apart by appearance, the first choice is the highest-scoring confirmed detection,
two G1s standing within 0.75 m cannot be separated, and no scene with two G1s has
been run: the demo startup spawns exactly one G1 and refuses existing ones.

**Completion criteria.** Add an optional scenario with a second G1 (a spawn name
other than the demo G1, and the metrics told about it), run it in both simulators
with the second G1 in view during search and during relocalization, and decide
whether target choice needs a rule (nearest, or operator-selected) and whether
identity needs more than geometry (tracking, appearance).

## Parking clearance beside G1

**Gap.** The reach band (task point 0.30-0.60 m from G1's axis, planned to 0.54 m),
the rear bin 0.217 m inside the rear edge and the 0.29 m generic keep-out stop the
rear edge 0.29-0.32 m from G1's axis, while depth puts G1's lower legs within
0.17 m of it. The remaining 0.12-0.15 m must hold the LiDAR monitor's 0.05 m margin,
the stopping path and the relative error between the camera-based G1 estimate and
the robot's live map pose. In the Gazebo workstation scene that error was 0.08-0.2 m
(the estimate against G1's mapped legs, and a return seen in free space while
driving), and the monitor vetoed every approach on 2026-11-08 and 2026-11-09. The
planner now refuses poses within the monitor's margin of mapped obstacles; nothing
aligns the final approach to G1's legs as the LiDARs see them. The 2026-11-09 G1
position-check record under archived evidence holds the runs.

**Completion criteria.** Decide between a final-approach alignment on G1's live
LiDAR leg returns, a G1 reference taken from its mapped legs, or a revised reach or
keep-out budget; then park beside G1 in the workstation scene with ground-truth
reach and clearance. After the group's outline was merged (2026-11-14) the band
widened (0.121-0.170 m to the legs) but the LiDAR check still vetoed both sides in
Gazebo; that mission parked behind G1 instead.

## Parking plan invalidated by a delayed odometry stamp

**Gap.** After a feasible parking pose is selected, the plan check counts an
`odometry_timestamp` motion fault (an odometry stamp ahead of the manager's clock)
as lost motion evidence and ends the mission in `PARKING_PLANNING_FAILED`, with no
retry and no return to the start. With G1 at a distant workstation the route
checks are long (10.5 m); most likely the manager's callbacks back up behind them and an
odometry message can be handled before the clock catches up. The robot stops
safely at its observation pose. The 2026-11-05 workstation-scenes record under
archived evidence holds the run. It recurred in a Gazebo ward run on 2026-11-19
(`motion_evidence_lost: collecting_stationary_interval`, after two such stamps
restarted the stationary interval); the G1 re-observation record holds that run.
That run's log cannot tell a motion fault from an expired restart allowance; since
2026-11-20 the failure names which, and the mission state records each restart's cause
with the odometry stamp and the manager's clock
([stop evidence](exploration/parking_mission_states.md#stop-evidence)).
A controlled Gazebo run on 2026-11-20 found the cause: the route revalidation
re-swept the route on almost every tick, because its cache keyed the whole map, which
SLAM rewrites every 0.5 s. That starved odometry (`odometry_stale`), while the
manager's stamp skew stayed under 0.1 s. Since `9f7120e` only the map cells along the
route sweep it again. One controlled run with routes of at most 2.78 m confirmed it.
One restart per attempt remains, during the route search itself.

The same blocking checks made a verified plan's G1 estimate older than its 5 s
limit before driving on 2026-11-09 (`target_stale`); while the robot stands still
for planning, new views of G1 where the localization measured it now keep the
estimate's stamp fresh (compared with that view's surface estimate, which the head
check may have moved off a table edge).

**Completion criteria.** Rerun a long-route scene (about 5 m or more) live; decide
whether a planning failure after a feasible plan should return to the start.

## Orientation-aware navigation through narrow passages

**Gap.** Nav2 plans routes for a point with an inflated cost, and the MPPI
controller then fits the full footprint to them. Neither chooses the heading at
which the robot enters a narrow passage. Ridgeback's navigation footprint is
0.80 m wide but 1.05 m across its diagonal, so a passage between those widths fits
only when the robot is nearly aligned with it. On 2026-11-17, in the hospital
ward's `no_feasible` scene, a frontier goal routed the robot east through the
1.10 m strip between the pen's bed and the corridor wall. The robot reached the
strip's end turned 58 degrees from it, with 0.03 m to spare on each side: below the
0.05 m costmap cell. It was also too close to the wall to turn in place (0.005 m to
spare). Nav2 reported no progress; the explorer blacklisted the goal after three
60 s stalls and chose the next goal through the same strip. G1 was never seen, and
the run was stopped after six minutes at the same pose. The scene's bed was moved
0.3 m closer to G1 so the strip is 1.40 m, which fits at any heading; nothing in
navigation changed.

**Completion criteria.** Investigate whether entry headings that fit can be derived
from the full collision footprint and the costmap, for example by checking the
rotated footprint along a route's narrowest section and turning before it where
there is room. Do not weaken collision checking. Also decide whether the explorer
should stop choosing goals whose routes share a section that has already stalled
the robot. Validate in a scene with a 0.9-1.2 m passage that the robot crosses it
or refuses it, rather than wedging at its end.

**Status (2026-11-23, local and unreviewed).** Explorer and mission goals (the way home,
the pre-parking pose, views of G1) share one crossing: align, a route checked against both
live scans and watched on every scan, checked retreat, one retry, refusal memory
([narrow passages](exploration/parking_mission_states.md#narrow-passages)). Covered by
automated tests and offline replays only. The first controlled Gazebo trial
(`expA_west_doorway`, `8009711`) never reached the doorway, because a broken overhead-map
integration had emptied both costmaps (fixed in `9998345`). The second (`phaseA3_doorway_trial`,
`a0ca862`, 2026-11-24) ran after the stationary costmap checks had passed. It refused at
planning: with LiDAR marking, which the costmaps lacked until `c6cf32c`, the arena's ~1.0 m
opening reads 0.875-0.90 m. Cells marked by the simulated LiDAR's 0.036 m range noise
put the aligned footprint within 0.05 m: that noise matches the real sensor, and the north
jamb is seen obliquely. On the true geometry the footprint clears the opening by 0.084 m
([handover](exploration/parking_handover.md#evaluation-readiness)).
That is a safe refusal, but the trial is inconclusive: no crossing has been driven live.
Next: a scene whose passage leaves a clear margin above one cell (for example 1.1 m), to
exercise the crossing itself.

## Collision-envelope and navigation-footprint validation

**Drive scope.** Retain the [Isaac planar drive](isaac/robot-model.md#why-this-abstraction-fits-the-current-work)
for flat-floor navigation/perception work. Physical roller simulation is deferred
until a traction, terrain, traversal, or wheel-control requirement justifies it.
Geometry and footprint validation can proceed independently; shared outlines do
not establish wheel-contact parity.

**Qualified simulator state.** The local and global footprints are one 24-point
outline with no padding, enclosing the raw Gazebo and Isaac collision projections
with at least 5.1 mm clearance. On the September 22 16-point outline, front, side
and 45° contact, held contact, and stop/reverse recovery passed at
0.05/0.10/0.20 m/s across three cold boots per backend. The [collision reference](robot/collision_model.md) owns the policy,
limits and reproduction path.

**Hardware footprint.** Since 2026-10-30 both costmaps and the collision
monitor use the Clearpath mesh shape plus 5.1 mm (95.2 × 80.1 cm, no padding),
on the premise that `r100_0160` has that shape. Under the 2026-10-16 direct
survey (96.0 × 79.3 cm, 5.5 cm corner gaps) the robot's corners would sit up to
58 mm outside it; the preliminary survey (about 0.92 × 0.80 m) agrees better.
Tape the centreline tip-to-tip length and the end-face setback at the corners,
then confirm or replace the outline. The change, with the 0.05 m costmaps, also
invalidates any earlier exploration baseline.

**Remaining gap.** The current footprint has no static simulator comparison
or Gazebo/Isaac contact matrices yet, and the affected benchmarks have not been
rerun with it. Height-dependent attachment limits, an uncertainty model and a
physical stopping/clearance test are still missing.

**Completion criteria.** Add the measured physical envelope to the existing
same-frame overlay, including height-dependent attachment limits and explicit
uncertainty. Fix any violation of the documented containment policy. Qualify
hardware clearance under the physical command-chain validation gate; simulator
contact results do not close that gate. Rerun affected benchmarks if a geometry
or footprint correction changes their inputs or measured behavior.

**Context.** [Collision model and footprint](robot/collision_model.md),
[Isaac colliders](isaac/robot-model.md#colliders), and
[physical command-chain validation](#physical-command-chain-validation). The
[field measurement visit](plans/PHYSICAL_robot_measurements_and_validation.md#quick-measurements)
flags visible protrusions; it does not supply a surveyed outline or contact and
stopping proof. Those are separate tasks under this gate.

## Obstacles outside the 2D LiDAR plane

**Gap.** Both LiDARs scan at 0.25 m. The chassis reaches 0.31 m, the provisional
basket 0.67 m and the mast with the D455 1.12 m above the floor
([geometry](robot/geometry.md)). The RoboCup arena's collision mesh has table and
shelf tops at 0.39-1.05 m that neither LiDAR sees; Nav2's costmaps and the explorer
use only the LiDARs. Only the mission's planning grid adds what the camera saw at
0.25-1.15 m within 1.6 m of G1 (parking, step back, closer views). On 2026-11-21 the
mast passed 0.09 m (in plan) from a 0.78-0.91 m slab during an observation turn, and
a frontier goal lay under a 1.04 m tabletop the mast would hit. The same run's chassis
also passed within about 0.02 m of a cabinet the LiDARs do see, during ordinary Nav2
driving: outside passages Nav2 keeps no 0.05 m margin.

**Depth camera (assessed 2026-11-21).** Gazebo and Isaac publish
`sensors/camera_0/points`; the hardware D455 profile has `pointcloud.enable: false`
and `depth_image_proc` is not installed. The local costmap's voxel layer could take the
cloud, but the camera is level at about 1.06 m, sees 80 x 64 deg ahead only from 0.3 m,
and loses a surface at 0.39 / 0.61 / 0.78 m within 1.07 / 0.72 / 0.45 m of it: the
sides, rear (basket) and near field stay blind, so only remembered marks would protect,
and a tabletop near camera height is seen edge-on. Nav2's costmaps are 2D, so marking
0.25-1.15 m would also mark G1's forearms over the parking pose, which the bin is meant
to pass under (the mission's own overhead filter excludes 0.45 m around G1). Offline,
an ideal camera would have seen every invisible surface the 2026-11-21 tracks came near
before the approach; that is an upper bound, not real depth returns.

**Simulation evaluation (2026-11-23, local).** RoboCup arena missions in Gazebo add a
ground-truth-assisted overhead-obstacle map through Nav2's KeepoutFilter in both costmaps and
into the mission's planning grid
([overhead-obstacle maps](../src/ridgeback_autonomy_gz/sim/overhead_obstacles/README.md)).
It blocks the recorded hazards and keeps G1's surroundings reachable; every route between
the start and G1 passes one 1.0 m opening, which the shared passage handling must cross.
The first integration, a second StaticLayer, erased both costmaps in the controlled trial
and was replaced by a KeepoutFilter. On 2026-11-24 (`a0ca862`) the live stationary checks
passed: the mask was lethal in both costmaps, also over unknown SLAM cells, as running,
after clearing and after re-activation. The opening was then refused (see
[narrow passages](#orientation-aware-navigation-through-narrow-passages)), so no arena
mission has completed.

**Completion criteria.** Decide how such obstacles reach planning outside simulation (a
height-aware camera layer that excludes G1, or per-part envelopes) and validate it; validate
the arena integration live on a fixed revision.

## MyBotShop follow-ups

Open questions for the next call with MyBotShop, the robot's integrator.

**Completion criteria.** Each question is answered, and the answer is recorded
in the reference that owns the fact or moved to the item that owns the work.

- **Rear LiDAR offset.** Where did x = −0.4278 come from in
  `/etc/clearpath/robot.yaml` (first seen 2026-08-06) and the scan-merger
  `params_ridgeback.yaml` (2026-08-10)? Was it measured? The merger comments say
  the offsets still needed live calibration. We changed it to the symmetric −0.3922
  ([deployed hardware mounts](robot/geometry.md#deployed-hardware-mounts)). Confirm that their
  tooling will not restore the old value.
- **Slow platform stop.** Five of six `clearpath-robot` restarts on 2026-10-06
  took 60 s to stop `clearpath-platform`; one took 7 s and the stop during a
  reboot took 10 s. A `proton_ros2_node` segmentation fault in `librcl.so` was
  logged once during a stop. Which process ignores the stop request, and is the
  fault known? Every Clearpath restart costs that minute of motor power.
- **Battery model.** Which battery is installed? Only pack voltage, total
  current and MCU/PCB temperatures are exposed; battery temperature and
  per-cell voltages need its BMS or added sensors.
- **Unit files changed on disk.** On 2026-09-18 systemd reported that the
  `realsense-camera`, `camera-web-ready`, `clearpath-platform` and
  `clearpath-sensors` units had changed since they were loaded. Which edits are
  intended, and is a `daemon-reload` safe?

## Archived evidence

- [Parking scenarios](../archive/engineering/2026-11-05-parking-scenarios.md) — G1 detection rates by layout and heading, and the localization timeouts they caused.
- [Parking detection gaps](../archive/engineering/2026-11-05-parking-detection-gaps.md) — OWLv2 scores by view, the parking detector floor and relocalization hysteresis, and the `heading_90` and `no_feasible` reruns.
- [Parking workstation scenes](../archive/engineering/2026-11-05-parking-workstation-scenes.md) — G1 out of the robot's sight at a worktable, the presentation captures and pages, and the planning failure after a delayed odometry stamp.
- [Gazebo parking in the hospital ward](../archive/engineering/2026-11-17-parking-gazebo-hospital-ward.md) — the first Gazebo trial in the ward and its 0.57 m mislocalization in `no_feasible`.
- [Parking in the hospital ward](../archive/engineering/2026-11-18-parking-hospital-validation.md) — why the head region measured a panel or wall, the height check and surface fallback, the bed strip that wedged the robot, and the ward runs in both simulators.
- [G1 heading quality gate and step back](../archive/engineering/2026-11-19-parking-g1-reobservation.md) — why close views give no heading, the gate's limits, and three live runs on `a162527` (the step back not yet triggered live; the 2026-11-19 Gazebo plan invalidation)
- [G1-relative parking order](../archive/engineering/2026-11-19-parking-g1-relative-order.md) — offline replay of the strict order on the ward maps; the batches and budget unexercised there
- [LiDAR/closed-loop SLAM qualification](../archive/engineering/2026-09-17-isaac-lidar-qualification.md)
- [paired results and interpretation](../archive/engineering/2026-09-17-isaac-lidar-qualification.md#interpretation)
- [Isaac port history](../archive/engineering/port-history.md#lidars-detached-from-the-articulation-2026-09-11)
- [removed D435 transform](../archive/engineering/operational_incidents.md#d435-static-camera-transform--removed-2026-08-31)
- [Hokuyo reconnect lockout](../archive/engineering/operational_incidents.md#hokuyo-reconnect-lockout--2026-09-18)
- [r100_0160 field readings and LiDAR box checks](../archive/engineering/2026-09-18-r100-0160-field-measurements.md)
- [r100_0160 D455 camera service qualification](../archive/engineering/2026-10-06-r100-0160-camera-service.md)
- [r100_0160 first Thor localization smoke](../archive/engineering/2026-10-12-r100-0160-thor-localization-smoke.md)
- [r100_0160 Nav2 command chain, stationary](../archive/engineering/2026-10-13-r100-0160-nav2-command-chain.md)
- [r100_0160 D455 calibration vs the nominal model](../archive/engineering/2026-10-13-r100-0160-d455-calibration-vs-nominal.md)
- [urg_node reconnect leak and recovery](../archive/engineering/2026-10-13-urg-node-reconnect-leak.md)
- [r100_0160 rear LiDAR side-target recheck](../archive/engineering/2026-09-24-r100-0160-rear-lidar-recheck.md)
