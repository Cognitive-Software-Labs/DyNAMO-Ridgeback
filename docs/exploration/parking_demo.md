# Simulation parking demonstration

`start_parking_demo.sh` runs the autonomous parking mission beside a Unitree G1
in one simulator. The mission's components and Nav2 ownership handoff are
described in [exploration architecture](architecture.md#parking-mission-coordination);
the phase-by-phase work is tracked in the
[parking mission migration plan](../plans/EXPLORATION_parking_mission_migration.md).

## Running the demonstration

Run one simulator at a time from the checkout. The wrapper sources this
workspace, uses CycloneDDS on loopback-only domain 83, and refuses a concurrent
simulator instead of killing shared workstation processes. Point inference at
an existing perception environment if it is outside this checkout:

```bash
export RIDGEBACK_PERCEPTION_VENV=/path/to/perception_venv
bash start_parking_demo.sh gz --plan-only
# After stopping Gazebo with Ctrl-C:
bash start_parking_demo.sh isaac --plan-only
```

`--plan-only` is stationary validation: no frontier explorer, an explicit idle
handoff stub, and parking navigation disabled. Both real simulators still run
SLAM, Nav2, collision monitoring, perception, one mission manager and the
unchanged parking RViz layout. It does not demonstrate active exploration
handoff or autonomous parking. Unknown footprints can correctly prevent a
stationary plan in an initially unmapped scene. To validate the unchanged
exploration-to-planning sequence, use `--planning-only`: the simulated robot
may explore, map around G1 and return to its observation pose, but parking
navigation remains disabled. A path-feasible snapshot expires under the
existing freshness rules; it is not a persistent authorization to drive.

The full-mission commands enable the existing simulation execution path:

```bash
bash start_parking_demo.sh gz
# After stopping Gazebo with Ctrl-C:
bash start_parking_demo.sh isaac
```

Cancelled or vetoed legs hold Nav2 goal ownership until a terminal result, as
described in [mission navigation goal ownership](architecture.md#mission-navigation-goal-ownership).
During both parking legs the live LiDAR clearance monitor checks the stopping
path and the validated route still ahead of the robot; the route it has already
driven is not re-checked. The return to the G1
observation pose uses a temporary tight goal checker and a verified view before
relocalizing ([observation return](architecture.md#observation-return)); it can
still fail explicitly, including in `--planning-only` mode. No execution
safeguard or motion-settlement threshold is relaxed by this launch change.

## Parking display

The parking RViz starts with the scene in front: the Displays, Selection, Tool
Properties and Views docks start hidden (*Panels* reopens any of them; no display is
removed). RViz ignores the layout's *Hide Left Dock* flag when it restores the saved
window state, so the launcher clears each dock's visibility in that state instead.
The camera-image dock is lowered, and a top-down view in the map frame frames the
robot's start and the scenario's G1 workstation, turned so that their axis runs
across the screen; pan and zoom work as usual. The screen overlays share one style
([`hud_style.py`](../../src/ridgeback_common/ridgeback_common/hud_style.py)), set
by the state-machine panel: 9 pt monospace light-grey text on a dark panel, green
for completed, blue for active or a section title, grey for pending or a label,
red for failure. The legend keeps a proportional font so its labels stay narrow,
and the target-distance columns keep their estimator colours on their titles only,
matching the 3D rings. The donut rays keep their own colours. The four overlays sit
in the four corners: velocity, coverage and localization top left, target
distances top right, state machine bottom left, legend bottom right. They need a
3D view about 620 px tall, which a 1920 x 1080 screen leaves; on a smaller window
the left two overlap. For a smaller screen, `rviz_layout:=compact` (for example
`bash start_parking_demo.sh isaac rviz_layout:=compact`) opens a 1280 x 598 window
without the camera-image dock and with the general HUD (velocity, coverage,
localization) switched off, which gives the state machine, the legend and the
target distances their corners at the same text size; *Panels > Perception
overlay* and the HUD display's checkbox bring the others back.

RViz shows the plan on `parking/visualization`, with a colour legend overlay on
`parking/legend`. The donut is 360 radial lines, one per degree, each drawn in
one colour from the inner to the outer reach limit (grey rings). A ray is judged
at its own poses: the task point on the ray, at both ends of the reach band
that the G1 keep-out and the reach budget allow, using the planner's own
checks. Planner candidates cannot judge a direction, because they sit at map-cell
centres, each with its own bearing, and that band (about 0.51–0.54 m from the
generic G1 estimate with the live 0.06 m allowance) is narrower than one cell.
The ray takes the first class that applies:

- green: one of its poses passes, or a valid planner candidate has that bearing,
  so a selected pose always lies on a green ray; this is not a Nav2 path check;
- orange: no valid pose, and unmapped space or the map edge leaves one undecided;
- red: no valid pose, and obstacles block its poses;
- grey: keep-out and reach allow no pose at all. Both depend only on the reach,
  so this applies to every ray or to none.

Unmapped space wins over obstacles, so an undecided direction is never shown
as definitively blocked. A green ray may have no cell-centred candidate exactly
on it, because candidate generation is unchanged.

Candidates are not drawn as dots. The Nav2-checked choice is the blue selected
pose (arrow, footprint, rear-bin task point) and its validated route.
The status text above the donut gives G1's estimated heading and the selected
pose's side ([G1 heading](architecture.md#g1-heading)).

## Scene, configuration and startup gates

The wrapper calls `ridgeback_mission.launch.py` with `demo_scene_enabled:=true`.
Both simulators load the hospital ward `parking_demo`, `initial_test_world`
without its distant authored G1 (Gazebo's `parking_demo.sdf`, Isaac's USD layer).
On Gazebo, `world:=depot` (native world `warehouse`) selects the warehouse used
until 2026-11-17 instead. Startup creates exactly one demo G1 and the objects of
the selected [parking scenario](parking_scenarios.md) (`demo_scenario`, default
`standard`: G1 at its workstation, facing a worktable 0.75 m ahead, at
`(0.5, -4.5)` in the ward and `(-4.5, -0.6)` in the warehouse) through `/gzserver`
or `/isaac_sim` standard scene services.
Creation failures or existing G1 entities abort startup rather than renaming
or deleting an existing target. Manual `gz service` calls and the removed
`benchmarking.simulation.spawn_model_command` helper are not needed.

The demonstration maps both LiDARs: `ridgeback_mission.launch.py` defaults
`slam_source` to `merged` on Gazebo and Isaac, and an explicit
`slam_source:=...` still wins. Front-only SLAM never
observes the floor behind the spawn pose, which left the start of every
parking route unknown, so path feasibility rejected all of them
(`path_footprint_unknown`). The merge, its frames and its range limits are
owned by the [LiDAR pipeline](../isaac/lidar-pipeline.md#merger-and-range-limits);
navigation, the collision monitor and the mission's LiDAR clearance keep the
two raw scans, and the shared exploration default stays `front_only`.

The mission explicitly selects this checkout's `clearpath/robot.yaml`; an
explicit `setup_path:=...` remains supported, but Isaac rejects a sensor rig
different from its committed USD. Manager odometry defaults to
`platform/odom/filtered` on Gazebo and `platform/odom` on Isaac, with
`odometry_topic:=...` available as an override. Nav2 retains filtered odometry.
The detector runs at `detection_threshold:=0.40` in local localization mode, for
the [localization hysteresis](architecture.md#observation-return); the mission
still confirms G1 at 0.50. Every localized position must show
G1's head and torso in the same depth frames
([G1 position check](architecture.md#g1-position-check)): a worktable or panel
inside G1's detection box no longer becomes G1's position, and a position that
fails the check is never planned or parked against.
Use the normal pinned dependency installation, including the maintained
Clearpath sensor and namespaced SLAM patches; an old system-only generator is
not the repository's sensor contract.

Startup waits for advancing clock, scene services, verified spawns, fresh
LiDAR/odometry/perception messages, sensor/map TF, active Nav2 lifecycle nodes
(including collision monitor), and MissionGuard interfaces. In a full demo,
the existing guard starts latched. The one manager saves its start pose before
startup resumes exploration and admits detections. `startup_timeout_s:=300.0`
bounds each startup gate; failure shuts down the launch's processes. Ctrl-C
stops the owned stack. Additional `name:=value` arguments are forwarded, for
example `headless:=true` for Isaac without its viewport; RViz remains enabled.

Each run writes its ROS logs to a new
`artifacts/exploration/parking_<date>_<backend>.<suffix>/ros/` directory, which
the wrapper prints at startup. `LOG_DIR` moves that root and an explicit
`ROS_LOG_DIR` replaces the `ros/` directory; console output stays on the
terminal.

## Thesis-evaluated configuration

The parking method evaluated in the final Isaac Sim room benchmark (64
randomized trials in `parking_room`, December 2026) is the default
configuration of this branch. Its source tree is byte-identical to the
evaluation tag `final-eval-room-benchmark` (method `0313c0e`, ranking rule
`d2ad9ac`); that tag lives in the evaluation clone, not on GitHub, and the
import commit message records the correspondence. Keep these defaults when
reproducing the evaluated behaviour:

| Setting | Default | Meaning |
| --- | --- | --- |
| `parking_placement_region_file` (launch) | `config/placement_region_F.yaml` | Generated basket-F placement region; the planning band (about 0.505–0.533 m from G1) prefers its near edge. Empty selects the earlier annulus |
| `parking_direction_tiers` | `lateral`, `other`, `front,rear` | Left and right rank equally ahead of other directions, then front/rear |
| `parking_side_preference_enabled` | `false` | Optional operator side preference (for example through `mission_params_file:=...`) |
| `target_require_verified_estimate` | `true` | Plan only against a verified G1 estimate |
| `target_max_reobservations` | `1` | One closer view or step back for a provisional estimate, then explore around G1, then refuse (`g1_estimate_unverified`) |
| `target_verified_requires_reliable_view` | `true` | Verification needs G1's head in view within the reliable camera range |
| `parking_route_heading_envelope_rad` | `0.6` | Route validation also sweeps the footprint at ±0.3/±0.6 rad around the travel direction and its reverse |
| `front_offset_m` (launch) | `ROBOT_FRONT_OFFSET_M` | One measurement reporting origin shared by the measurement nodes and the mission |
| `elevated_obstacle_protection` (launch) | `false` | Opt-in forward depth obstacles in the collision monitor; not part of the evaluated configuration |
| `contacts_csv` (launch, Isaac) | empty | Records robot contacts with G1 and scene objects for evaluation |

Prerequisites are those of the demonstration above: the workspace built as in
the [root README](../../README.md), the perception environment and, for
`isaac`, a working Isaac Sim installation. One benchmark scene can be run
interactively; each trial's start pose is `robot_start` (`x`, `y`, `yaw_rad`) in
`tools/final_evaluation/room/trials_final.json`:

```bash
bash start_parking_demo.sh isaac world:=parking_room demo_scenario:=room_final_000 x:=<x> y:=<y> yaw:=<yaw_rad>
```

The unattended runner, protocol and evaluator are described in the
[final-evaluation tooling](../../tools/final_evaluation/README.md). The parking
unit tests run with `colcon test --packages-select ridgeback_autonomy ridgeback_autonomy_isaac`;
the tooling README gives the command for its own tests.

Known limitations of the evaluated implementation, documented rather than
changed so that the code stays identical to what was evaluated:

- The estimate gate (`_gate_unverified_estimate`) runs once, on entry into
  `G1_LOCALIZED`. When it starts a closer view (whose goal is sent
  asynchronously) or defers one (stale LiDAR), the state stays
  `G1_LOCALIZED`, and the next control tick calls `try_plan_parking` without
  re-checking the gate. A deferred view is polled only in
  `RETURNING_TO_OBSERVATION`, and a started view's goal callback is dropped
  once the state has changed. Benchmark trials 008, 013 and 042 planned and
  parked from a provisional estimate this way.
- `driven_poses` treats an intermediate path pose with an exact identity
  quaternion as "no orientation" and holds the previous yaw, so a deliberate
  zero-yaw intermediate pose cannot be distinguished from a placeholder.
- The 0.6 rad heading envelope applies to candidate routes, the pre-parking
  leg and replanned paths; the final straight leg and the cached
  continuous revalidation (`RouteCheckCache`) check the held heading only.
- `placement_region_F.yaml` still carries its generator's `status: PROPOSED`
  line; the file is generated and was left unchanged.
