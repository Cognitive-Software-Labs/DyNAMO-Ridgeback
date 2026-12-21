# Leader following

Crowd leader following: the robot locks onto one person and follows them
through people. This page owns the implemented packages, messages and nodes.
The remaining work, target node graph and evaluation protocol live in the
[FOLLOWING plan](plan/FOLLOWING_leader_in_crowds.md). A plain-language
visual explainer for people outside the project is
[assets/explainer.html](assets/explainer.html);
[assets/progress.html](assets/progress.html) explains in detail how the lock,
the six cases and the safety layers work, what has been done and what is left.

## Packages

| Package | Contents |
|---|---|
| `src/leader_follow_interfaces` | `Person`, `People` and `LeaderState` messages |
| `src/ridgeback_leader_follow` | Leader lock, `leader_identity`, RGB-D/lidar people fusion and simulation/benchmark helpers |

Both are additive: no existing package depends on them. Identity/tracking
nodes use standard topics and TF; the separate F1 helpers own simulated
pedestrian motion and ground-truth recording.

## Messages

The `.msg` files are the authority; this summarizes their contract.

- **`People`**: header plus `Person[]`. Positions and velocities are in the
  header frame (normally `odom`).
- **`Person`**: stable `id`, `position`, `velocity`, detection `confidence` and
  an L2-normalised re-identification `appearance` embedding that is empty while
  the person is out of camera view.
- **`LeaderState`**: header, `state` (`SEARCHING`, `LOCKED`, `UNCERTAIN`,
  `LOST`), machine-readable `reason`, and the selected person's `track_id` and
  `position` when `has_leader` is true. Only `LOCKED` may drive motion; while
  `SEARCHING` or recovering, the selected person is a candidate being confirmed.

## `leader_identity` node

Subscribes to `leader_follow/people` and publishes one `LeaderState` per
message on `leader_follow/leader`; both topics are relative, so they follow the
robot namespace.

```bash
ros2 launch ridgeback_leader_follow leader_identity.launch.py namespace:=r100_0001 use_sim_time:=true
```

| Parameter | Default | Meaning |
|---|---|---|
| `people_topic`, `leader_topic` | `leader_follow/people`, `leader_follow/leader` | Input and output topics |
| `base_frame` | `base_link` | Frame in which "in front" is judged |
| `acquire_range` | `2.0` | Metres; farthest person that can be locked onto |
| `acquire_half_angle_deg` | `30.0` | Half-width of the front sector |
| `acquire_interval` | `8` | Messages between acquisition attempts while searching |
| `acquire_frames` | `3` | Consecutive matching messages needed to lock or recover |
| `lost_frames` | `8` | Unconfirmed messages before `UNCERTAIN` becomes `LOST` |
| `match_threshold` | `0.72` | Minimum cosine similarity to the leader's appearance gallery |
| `recovery_margin` | `0.05` | Minimum similarity separation from competing recovery candidates |
| `tf_wait_timeout` | `0.25` | Seconds to queue an observation for exact-stamp TF before failing closed |
| `acquire_distance_tolerance`, `acquire_lateral_tolerance` | `0.0`, `0.0` | Optional geometric tie tolerances; selected F3 profile supplies its configured values |
| `reidentify_frames`, `reidentify_threshold`, `reidentify_margin` | `0`, `0.75`, `0.05` | Recovering a leader lost for over 3 s by appearance: messages one person must be the only match, the similarity to the leader they need, and how far that must exceed their similarity to any remembered bystander. 0 messages keeps a long loss permanent; `follow_leader.launch.py` uses 10 |
| `view_gallery_size`, `view_isolation` | `0`, `1.0` | Views of the leader unlike the stored ones, kept while the track has passed the continuity check for 5 messages and nobody else is within this many metres; they then count as the leader. `follow_leader.launch.py` uses 24 |
| `low_confidence_hold` | `0.0` | Seconds a `LOCKED` track may stay below `continuity_min_confidence` after its last confident observation, while its position still fits its motion and nobody competes for it. `follow_leader.launch.py` uses 0.5 |

Behaviour:

- **Acquisition.** The nearest person inside the front sector, with positions
  transformed into `base_frame` through TF at the message stamp. Without that
  transform nobody is proposed (`reason: no_base_transform`).
- **Confirmation.** A proposal locks only after it matches its own appearance
  gallery for `acquire_frames` messages. Recovery after a loss also requires the
  stored gallery to match with separation from competing appearance candidates.
- **Fails closed without appearance.** A person whose `appearance` is empty
  cannot be confirmed, so the lock never reaches `LOCKED` until the tracker
  supplies embeddings. Once verified, an empty appearance can hold the existing
  lock through fresh, physically consistent observations of the same track.
  Recovery normally requires appearance; the original lidar track can also
  recover after a short, motion-consistent observation gap. The [recognition reference](recognition.md)
  owns the F3 implementation and its validation limits.

```mermaid
stateDiagram-v2
    [*] --> SEARCHING
    SEARCHING --> LOCKED: proposal matches its gallery for acquire_frames
    LOCKED --> UNCERTAIN: leader missing or appearance mismatch
    UNCERTAIN --> LOCKED: original track matches, or a confirmed\nproposal matches the gallery for acquire_frames
    UNCERTAIN --> LOST: unconfirmed for lost_frames
    LOST --> LOCKED: same recovery rule
```

## People tracker node

`people_tracker` publishes camera-confirmed RGB-D/lidar Kalman tracks as
`People`, including velocity and stable association IDs. The
[tracker reference](people_tracker.md) owns sensor synchronization, calibration,
parameters and launch commands. Optional F3 encoders populate appearance vectors
for camera observations; the default remains empty until a model is configured.
The [benchmark reference](benchmarks.md) owns candidate selection and evidence.

## Camera people module

`ridgeback_leader_follow/camera_people.py` detects every person with YOLO and
associates them over frames with BoT-SORT; the appearance embedding function is
injected so a learned re-identification model plugs in unchanged. It is a
library only and one candidate in the F2 detector and tracker benchmark, not a
chosen method; it needs `ultralytics` in the compute environment.

## `follow_controller` node

F4 closed-loop following, started in simulation. `follow_controller`
subscribes to `leader_follow/leader` and sends Nav2's `navigate_to_pose` a
standoff goal `follow_distance` short of the leader, facing it, with the
[`follow_leader.xml`](../../src/ridgeback_leader_follow/config/behavior_trees/follow_leader.xml)
behaviour tree. While the lock holds it refreshes that goal on `goal_update`;
the tree replans at 5 Hz. The goal leads the leader's smoothed velocity by
`lead_time` plus the state's age. Without that lead the robot only matched the
leader's speed and trailed by a constant gap. Within
`follow_distance + hold_tolerance` the robot only turns to face the leader.

Only a `LOCKED` state starts or sustains following. When the lock drops while
the robot is following, it keeps following the last `LOCKED` position, carried
forward at the leader's estimated velocity, for `coast_time`; perception gaps
of 0.3–0.4 s are common and previously cancelled and restarted navigation each
time. After that, or when the `LOCKED` state is older than `stale_timeout`, is
not in `global_frame`, or the robot pose is unavailable, it cancels
navigation, which stops the robot. A stopped robot that has lost its leader
does not translate but looks for them: for a few seconds it faces where the
leader was heading (the last position carried forward `search_lead` seconds),
then turns at `search_rate` in the direction they were moving until
`search_time` after the last lock. Nav2 supplies planning, obstacle clearance
and the collision monitor.

The controller server publishes `cmd_vel_mppi`. While following or holding,
`follow_controller` replaces its turn rate with `heading_gain` times the
leader's bearing error, limited to `max_heading_rate`, and republishes it on
`cmd_vel_nav`. The holonomic base then keeps the camera on the leader while
MPPI steers translation around people. While following, it also sets the
translation speed, keeping MPPI's direction: MPPI chose about 0.2–0.5 m/s on
the short, moving follow goal whatever the gap, and restarted from zero after
every cancelled goal. The pace is the leader's velocity away from the robot
plus `pace_gain` per metre beyond `follow_distance`, at most `max_pace` and
people_predictor's `speed_limit`. The leader's velocity is the lower of a
smooth and a quick estimate, and counts less inside the follow distance (not
at all 0.3 m inside it), because it lags when the leader turns or slows. The
pace limits how fast the gap closes, not how fast the robot moves: only the
part of MPPI's direction that points at the leader counts, so a robot cutting
a corner toward where the leader is heading does not run into them. Sideways
speed stays within `max_lateral_speed`; a reversing or near-zero MPPI command
is only capped, never sped up. The robot slows and stops with the leader, and
a leader who turns back toward the robot stops it. The pace is also held to
the speed from which the robot can still stop `stop_distance` from the
leader after `reaction_time` at `braking`, because the leader's motion
arrives about half a second late and a tracked person who turns back is
first reported as still walking away; the gap therefore grows with speed
(about 1.7 m behind a 0.8 m/s leader). While following or holding, a leader
closer than `follow_distance - retreat_margin` makes the robot back straight
away from them at `retreat_gain` per metre, up to `max_retreat`; the
collision monitor still guards that motion. While people_predictor's
`leader_follow/escape` is non-zero and under `escape_timeout` (0.3 s) old, its
velocity replaces the translation in every mode, so the robot steps aside from
someone about to walk into it; only the collision monitor checks that motion
against obstacles. Outside following the command otherwise passes through
unchanged. `leader_follow/follow_status` publishes
`following`, `holding` or `stopped` with its reason.

| Parameter | Default | Meaning |
|---|---|---|
| `follow_distance` | `1.2` | Metres from robot centre to the leader |
| `hold_tolerance` | `0.15` | Extra metres within which the robot only turns |
| `lead_time` | `1.5` | Seconds of predicted leader motion added to the goal |
| `stale_timeout` | `0.5` | Seconds before a missing `LOCKED` state stops the robot |
| `heading_gain`, `max_heading_rate` | `2.0`, `1.0` | Turn toward the leader: rad/s per rad of bearing error, and its limit |
| `coast_time` | `1.0` | Seconds a dropped lock is bridged on the last `LOCKED` position and velocity; 0 stops at once |
| `search_time`, `search_lead`, `search_rate` | `20.0`, `2.0`, `0.6` | After a loss: seconds of turning in place, seconds the last position is carried forward, and the sweep rate (rad/s) |
| `pace_matching`, `pace_gain`, `max_pace` | `true`, `0.8`, `1.3` | Drive at the leader's receding speed plus this gain per metre of gap error, and its limit |
| `stop_distance`, `reaction_time`, `braking` | `0.95`, `0.5`, `1.0` | Approach-speed limit: metres to stop short of the leader, seconds of delay, and the base's braking (m/s²) |
| `retreat_margin`, `retreat_gain`, `max_retreat` | `0.1`, `1.5`, `0.4` | Backing away from a leader inside the follow distance |
| `max_lateral_speed` | `0.5` | Sideways speed limit when the pace speeds MPPI's command up |
| `global_frame`, `base_frame` | `odom`, `base_link` | Goal frame and robot frame |

Whenever the controller server is silent for 0.15 s (navigation cancelled,
aborted or not started), `follow_controller` publishes an explicit zero
command, still turning toward a locked leader. Gazebo's drive bridge has no
command timeout and otherwise kept executing the last non-zero command.

## `people_predictor` node

`people_predictor` tells Nav2 where bystanders are heading. It takes the
tracker's people and its lidar-only walkers (`leader_follow/moving_people`,
people outside the camera view; see the [tracker](people_tracker.md#lidar-walkers)).
Walkers are moved on at their velocity from their scan's stamp to the people
message's, since scans can run late (about 0.3 s in Isaac).
It drops the leader, any other track within `duplicate_radius` of the
leader (closer than two bodies can stand, so the tracker's duplicate of them),
and any lidar walker within `leader_exclusion` of the leader's last track,
extrapolated for up to `leader_memory` seconds. In Gazebo a duplicate 0.2–0.4 m
beside the standing leader had held the robot back at the start of the crowd
scenes. For
everyone else it publishes:

- `leader_follow/people_obstacles`: a `PointCloud2` in the robot frame marking
  each body (0.3 m) where it is now, and along `mark_horizon` seconds of
  constant-velocity prediction when that is set. The
  `people_layer` in both follow costmaps consumes it; a ring of points beyond
  its 6 m marking range clears the previous marks on every update.
  Predicting walkers' paths is left to the speed limit: with 1 s of predicted
  path in the costmaps, MPPI slowed the robot onto an Isaac crosser's line
  while the speed limit was letting it pass ahead, and the robot then stopped
  in the walker's way (closest 0.04 m in crowd-4). Marking only current
  positions kept every Isaac crowd run at 0.42 m or more and Gazebo's at
  1.34 m or more.
- `speed_limit`: Nav2's controller speed limit. Candidate speeds from
  `max_speed` down to `min_speed` along the robot's direction of travel (its
  heading when nearly still) are rolled out with the `acceleration` limit over
  `horizon` seconds. Each is scored by how close and how soon its nearest pass
  comes: zero at `comfort`, one at `contact`, and still growing inside
  `contact`, where the robot's speed times the depth of the contact adds to
  it, so an unavoidable contact is met slowly. The lowest score wins, with a
  small preference for speed. The robot brakes for a walker it would meet, but
  not for one who will pass behind it, and grazing ahead of a crosser beats
  stopping in their path. When every contact scored the same, a robot curving
  slightly towards an Isaac crosser chose to stop in their path rather than
  pass them at 0.67 m, and the walker caught the slowed robot at 0.43 m.
  Nav2 reads 0 as "no limit", so the floor is 0.05 m/s.
- `leader_follow/escape`: a robot-frame `TwistStamped`, zero unless every
  speed along the current direction still scores `escape_threshold` or more,
  as when someone walks straight at the robot or a crossing was misjudged.
  Then `escape_directions` directions around the robot at each of
  `escape_speeds` are rolled out from the current velocity and scored the same
  way, plus `escape_cost` per m/s, with sideways speed within
  `escape_lateral`. The best is published if it beats going on by
  `escape_margin`, and `follow_controller` drives it in place of Nav2's
  translation while it is under 0.3 s old; a zero escape hands control back
  to Nav2 at once. An escape published for the previous message no longer
  needs `escape_margin`: it goes on while it scores better than going on
  plus `escape_keep`, and until going on scores under `escape_release`. Its
  velocity is kept unless another candidate beats it by `escape_switch`.
  Decided afresh on every message, a marginal escape in Gazebo crowds lapsed
  every few messages and changed direction. Nav2's forward command in
  between carried the robot from 1.3 m/s into the fast crosser's lane, where
  it then stopped. A stickier hold (`escape_keep` 0.2, `escape_switch` 0.1)
  cleared Gazebo crowds by 1.07 m but tripled Isaac's passes under 0.5 m:
  with Isaac's command lag and swinging walker speeds it held escapes after
  going on had become better, and a held step toward a walker left the robot
  frozen in the stop zone. For `escape_hold` seconds after an
  escape the speed limit is scored along the robot's heading, turning the
  current velocity back toward it: what Nav2 resumes when the escape ends.
  Scored along the escape's own direction instead, the clear sidestep ended
  the escape at once, and the robot turned back into the walker's path. Nav2
  cannot find the escape itself: MPPI scales its sideways and turning limits
  with the speed limit, so at 0.05 m/s it could strafe at only 0.02 m/s. In
  Gazebo crowds the robot stood frozen while an oncoming walker, who does not
  give way, walked into it. With the escape, 20 Gazebo crossing and crowd runs
  kept every bystander 0.83 m or more away (7 had passed under 0.5 m), and
  Isaac crossings 0.91 m or more (0.62 m before). Isaac crowds still had 5
  passes under 0.5 m in 30 runs, either when a lidar walker's speed estimate
  swung by about 40% within half a second and the limit swung with it, or
  when the collision monitor's stop zone, which stops motion in every
  direction, held an escaping robot as the walker reached it. Rollouts
  delayed 0.25 s for Isaac's command lag did not help: 7 such passes in 60
  runs against 6.

The speed limit and the escape leave out a person standing still (under
`still_speed`, 0.2 m/s) when Nav2's latest plan (`plan`, at most
`plan_max_age` old and passing within `plan_offset`, 1 m, of the robot) stays
`plan_clearance` (0.95 m) or more from them over its next `max_speed` ×
`horizon` metres. Slowing does not widen the gap to someone who stays put,
only delays it. With noisy Isaac sensors (2026-12-14) a walker stopped 0.95 m
ahead and 0.46 m beside a stopped robot. Every faster speed brushed them
sooner, so the limit stayed at 0.05 m/s for the last 9 s of crowd-8 and the run
ended 7.1 m behind the leader. Scoring along a plan that passes 1.1 m from them
still chose the crawl, because the discount for later approaches favours
putting off an approach that cannot be avoided. Without a plan, everyone
counts as before.

The exemption is safe only because the plan keeps a standing person out of
the collision monitor's stop zone, which reaches 0.65 m to each side of the
robot's centre; their legs add about 0.2 m. Marked with `body_radius` alone
(0.3 m), a person lets NavFn, which treats inscribed cost as an obstacle,
plan 0.7 m from their centre: the 0.3 m disc plus the robot's 0.4 m
half-width. A first version exempted at 0.6 m; the robot then drove to 0.74 m
from a standing walker and the stop zone held it for the last 12 s of
an ideal-sensor crowd-8. A standing person is therefore also marked with a
ring at `standing_radius` (0.6 m), so plans keep about 1 m from their centre,
beyond `plan_clearance`. The ring's points within `standing_keep_out` (0.7 m)
of the robot are left out, so someone who stops right beside the robot never
covers its footprint. A test reads the stop zone and footprint from
`follow_nav2_params.yaml` and checks these settings against them.

| Parameter | Default | Meaning |
|---|---|---|
| `horizon`, `mark_horizon` | `3.0`, `0.0` | Seconds of prediction for the speed limit and for the costmap |
| `comfort`, `contact` | `1.2`, `0.7` | Centre distances: no slowing needed, and treated as touching |
| `min_speed`, `max_speed`, `acceleration` | `0.05`, `1.3`, `1.0` | Speed-limit range (m/s) and the platform acceleration used in rollouts |
| `leader_exclusion`, `leader_memory` | `1.0`, `2.0` | Metres and seconds around the leader's last track where lidar walkers are ignored |
| `duplicate_radius` | `0.45` | Metres around the leader within which other tracks are the leader's duplicates |
| `moving_max_age` | `0.5` | Seconds between a lidar-walker message and the people message it is combined with |
| `escape_hold` | `0.5` | Seconds after an escape during which the speed limit is scored along the heading |
| `plan_topic`, `plan_max_age` | `plan`, `1.0` | Nav2's plan, and its oldest usable age (s) relative to the people message |

The standing-person settings `still_speed`, `plan_clearance`, `plan_offset`,
`standing_radius` and `standing_keep_out` and the escape settings `escape_threshold` (0.3), `escape_margin` (0.2),
`escape_release` (0.15), `escape_switch` (0.05), `escape_keep` (0),
`escape_speeds` (0.3, 0.5, 0.8 m/s), `escape_directions` (12),
`escape_lateral` (0.5 m/s) and `escape_cost` (0.05 per m/s) are
`PredictionSettings` fields, not node parameters.

## Following launch and simulation

`follow_leader.launch.py` starts the F3 recognition pipeline, the Nav2
servers from `config/follow_nav2_params.yaml`, `people_predictor` and
`follow_controller`. That
file is the exploration Nav2 configuration with `odom` as the global frame (no
map or SLAM), a 20 m rolling global costmap without a static layer, a 10 m
local costmap, the platform's 1.3 m/s as MPPI's forward limit with wider
forward-speed sampling (`vx_std` 0.3), a stronger `PathFollowCritic` (weight
20, offset 20), a `people_layer` in both costmaps, and a 0.3 rad goal heading
tolerance. With the exploration weights MPPI itself stayed near 0.6 m/s, and a
5 m local costmap capped it below 1 m/s because MPPI follows only the path
inside it. The launch gives every costmap observation source its fully
qualified topic: Jazzy resolves relative ones inside the costmap's namespace,
where nothing publishes. The
collision monitor adds a stop zone about 0.25 m around the body and counts
two lidar points, so a person's legs register. Exploration
configuration is unchanged. In both simulators `--drive` lets the crowd
runner move the robot from `cmd_vel`, paces simulation to
`--real-time-factor` (default 0.5, so perception keeps up) and holds people at
their start poses until the follow stack publishes. The factor is an upper
bound: Isaac writes the achieved one to `pacing.json`. On 2026-12-14 the
modern office reached only 0.54–0.57 headless when 1.0 was asked for, with
performance rendering too, so perception still had about twice its real-time
budget. Isaac's sensors are ideal unless
`--sensor-noise realistic` is given: it publishes D455 depth with disparity
noise instead of geometric depth and lets odometry drift with the production
Isaac model (σ 0.01 m and 0.4° per √m travelled). It also writes
`robot_truth.csv` from simulator truth: the Isaac rig pose, or the Gazebo
`r100_0001/robot` model pose. Gazebo's odometry topic is
`platform/odom/filtered`; pass `odom_topic:=platform/odom/filtered` to the
launch. Gazebo's mecanum wheel model reports about twice the true heading
change when the base strafes while turning, and Clearpath's EKF takes
absolute yaw from wheel odometry. Gazebo `--drive` runs therefore write a
run-local `ekf_node` override that fuses only wheel velocities and takes yaw
from the IMU rate. Wheel velocities still overstate strafing, so odometry
position can drift by about a metre over the explainer scene; heading stays
within about one degree. Run the two in one private ROS domain:

```bash
export ROS_DOMAIN_ID=171 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
OMNI_KIT_ACCEPT_EULA=YES isaac_venv/bin/python -m ridgeback_leader_follow.crowd_runner \
  --backend isaac --scene-profile f3 --scenario leader_alone --drive --ros-domain 171 &
ros2 launch ridgeback_leader_follow follow_leader.launch.py
```

For Gazebo, run `ros2 run ridgeback_leader_follow crowd_scene --backend gz ...`
with the same scene options. Run both from the workspace root so the tracker
finds `perception_venv`. Add `--scene-profile realistic --environment
modern_office --scenario explainer` for the explainer office with all eleven
walkers. Two more scenarios use the same office and walkers:
`explainer_weave`, where the leader drifts 0.6 m either side of the
illustrated route, and `wander`, where the leader walks a random route through
the open hall for 40 s (`--seed`, default 0), clear of furniture and of the
other walkers. In `wander` the other walkers stand once their 24 s routes end.
`roam` keeps all of them moving for 60 s, each walking its route forward and
back, which preserves their spacing. Its leader takes 2–4.5 m legs with turns
up to 120° and never stops: a new pace of 0.6–1.35 m/s is drawn every 3–7 m
and the pace eases from one to the next. Routes that would walk the leader within 0.9 m of a
simulated follower are rejected (`--seed` as for `wander`).

`tools/run_leader_follow_sim` runs one simulation with the follow stack in a
private ROS domain and stops both when the scene ends. It defaults to Isaac,
the office and the wandering leader:

```bash
tools/run_leader_follow_sim --backend isaac --scenario crowd --gui
```

`--backend gz`, `--scenario NAME`, `--seed N`, `--output DIR` and other
`crowd_runner` options pass through. The six plan scenarios then use the
[following routes](simulation.md#following-routes), where the leader walks a
35 m loop of the hall. With `--gui` the simulator window's camera rides
behind the robot: Isaac eases its heading toward the robot's and, in the
modern office, keeps the eye at 2.4 m, under the 3.0 m ceiling, and inside the
walls (above the slab the view was a white sheet); Gazebo uses the GUI's
follow mode. Isaac also marks the person the robot follows with a ring at
their feet and an arrow over their head, green while `LOCKED`, amber
`UNCERTAIN` and red `LOST`, at the position `leader_identity` publishes
(the robot's belief, not ground truth). It is an `omni.ui.scene` overlay on
the viewport window, so the robot's camera and lidars never render it:
debug-draw lines, tried first, appeared in the camera image. Each run links the 1.2 GB of simulation assets into
its folder instead of copying them. `--rviz` opens RViz with
`rviz/follow.rviz`: the leader and tracked people from `follow_markers`
(leader green while `LOCKED`, amber `UNCERTAIN`, red `LOST`), the global and
MPPI plans, the follow goal, both costmaps, predicted bystanders, the lidar
scans, the collision stop zone and the front camera. `--no-pace-matching`
turns the speed cap off. Evidence goes to
`artifacts/leader-following/<time>-follow-<backend>-<scenario>/`, with the
follow-stack log, `follow_recorder` events (`.events.jsonl`) and the
`follow_metrics` result (`.metrics.json`) beside it.

## Following metrics

`follow_recorder` logs the leader state, follow status, collision-monitor
actions and odometry during a run, and the velocity command at each stage
(`mppi` from the controller, `nav` after `follow_controller`, `out` after the
smoother and collision monitor) with people_predictor's speed limit and its
non-zero escapes, so a slow robot can be traced to the stage that slowed it. It also logs the tracker's
people and lidar-only walkers (id, position, velocity), so the predictor's
decisions can be replayed offline. `follow_metrics RUN...` scores runs against
simulator truth with the plan's metrics: correct-lock fraction, wrong-follow
time (locked on a bystander while not stopped), ID switches (changes of the
simulated person the lock points at), recovery time after each loss of the
leader and any unrecovered loss at the end, distance-keeping error
|centre distance − 1.2 m| from the first lock, closest leader approach,
minimum bystander clearance and collision-monitor stops. Lock targets are
mapped from odometry into the world through the recorded odometry and truth
robot poses, so odometry drift does not mislabel them. A run succeeds when the
scene completed with no wrong-follow time, locked on the leader in its last
second and within 3 m of them. For repeated configurations it reports the
success rate and each metric's median and range.

`tools/run_leader_follow_campaign` runs the matrix: by default the six
scenarios, with crowds of 2, 4 and 8, in both simulators, ten repetitions
each, one after another. It retries a run whose simulator failed or whose
Gazebo controller spawner timed out, keeps finished runs so an interrupted
campaign resumes, and writes `metrics.json` and `metrics.md`. In the seeded
scenes (`wander`, `roam`) each repetition gets its own seed (`--seed-start`
plus the repetition number), so repetitions are different random routes, and
`--domain-base` picks the block of 100 ROS domains a campaign cycles through.
`tools/leader_follow_results_page` turns the archived F2/F3 candidate
tables, this campaign, the adopted escape-hold repeats and every
following-route run into table fragments,
`docs/leader_following/site/data/tables.js`; the site places them on the
results, perception, identity and sources pages.

Scripted walkers do not avoid the robot, so a stopped robot can still be
walked into. A lock lost for more than 3 s recovers only through appearance
re-identification, which needs the leader to have been seen from a similar
side before. In the last six Isaac `roam` runs of 2026-11-13
(seeds 0–5) every run succeeded with no wrong-lock time: 88–99% of the time on
the leader, median distance error 0.66–0.98 m (1.36 m before the pace-driven
speed), closest leader approach 0.37–0.94 m (0.37 m in seed 3, otherwise at
least 0.62 m) and 5–9 safety stops. Five runs had no loss longer than 0.7 s;
in seed 0 the tracker lost the leader's track and re-identification took
6.7 s. Most approaches inside 0.95 m are the robot's: the leader changes
direction toward its side while the robot drives at 0.8–1 m/s, the turn
reaches the controller about 0.4 s late (0.15 s before the stamp, about
0.27 s after it), and the base brakes at the platform's 1 m/s². A headway
that let the robot close in briskly behind a leader walking straight away,
assuming they need time to turn round, was tried on 2026-11-17 and
rejected: scripted walkers reverse within that delay, so in six seeds it
made the robot's own approaches deeper (to 0.59 m) and safety stops more
frequent. Before `low_confidence_hold`, each run also
lost the leader once to `track_discontinuity` on an unbroken track: the
detector's confidence in a leader about 1 m away dipped to 0.23, under the
0.25 continuity floor, for a frame. Earlier the same day a looser
re-identification (lock threshold 0.65, 6 messages) locked onto a bystander
for 38 s, which is why it now asks for 0.75 over 10 messages; that setting
rests on these few runs. The tracker's output stalls under host load (28–122
gaps above 0.2 s per run on a busy shared host, 1–5 on a quiet one), which
drops the lock each time.

The ten-repetition campaign of every scenario (crowds of 2, 4 and 8) in both
simulators, 160 runs, succeeded in every run with no wrong-follow time and no
identity switch. Each run spent at least 94% of its time on the leader, no
loss went unrecovered, and the longest recovery took 0.7 s. The robot came no
closer than 1.0 m to the leader and ended within 1.7 m of them. In Gazebo
crowds the robot trails by more than in Isaac (median distance error
1.6–2.8 m against 1.0–1.3 m).

Wrong-follow rate. Across the 291 scored runs (the campaign, the escape-hold
repeats and the following routes) wrong-follow time was 0. Leaving out the 24
`leader_alone` runs, where nobody else is present, that is 0 in 267. For
independent runs the 95% upper bound of zero events in n is about 3/n, here
1.1% (about 1 in 90). The runs are not independent: they repeat 30
scenario, simulator and route-set combinations, so the bound is optimistic
and holds only for the current recognition settings (the looser setting of
2026-11-13 did follow a bystander). A tighter, honest bound needs different
scenes per run, such as `roam` with one seed per repetition. A `roam` pilot
on 2026-12-21 (seed 1000, 60 s, `artifacts/leader-following/20261221-wrong-person-pilot`)
took 2 min 33 s in Isaac and 2 min 25 s in Gazebo from start to finish; both
succeeded with no wrong-follow time. At that pace 600 seeds (bound 0.5%) take
about a day one after another and 3000 (0.1%) about five days.

In that campaign bystanders still came close. A stopped robot can be
walked into, since scripted walkers do not avoid it; this happened in both
simulators at 0.3–0.5 m. In Gazebo crowds the fast crosser passed within
0.03–0.37 m of the robot in five of 30 runs: marginal escapes lapsed and
flipped between updates, and Nav2 carried the robot into the walker's lane
between them. With the escape held (see `leader_follow/escape` above), ten
more repetitions of crossing and every crowd in both simulators all
succeeded with no wrong-follow time. Gazebo had no pass under 0.5 m (closest
0.57 m, against 0.03 m), and Isaac had 2 against 6 (closest 0.25 m, against
0.29 m). Both remaining Isaac passes ended with the collision monitor's stop
zone halting the robot as a walker reached it. Escapes in Isaac crowds took
up to 5.4 s per run (2.9 s before), and the `crowd-4` median distance error
rose from 1.25 to 1.89 m. The other scenarios publish almost no escapes and
were not rerun.

On the [following routes](simulation.md#following-routes), where the leader
walks a 35 m loop of the hall, one Isaac run of each scenario (crowds of 2, 4
and 8) succeeded on 2026-12-13 with no wrong-follow time and no identity
switch. The robot drove 29–36 m behind the leader (15 m in `leader_stop`) and
was on the leader 98.2–99.9% of the time. Losses lasted at most 0.33 s, and
the robot ended 1.2–1.6 m behind the stopped leader. No bystander came closer
than 0.89 m. The look-alike crossing kept the leader as the two crossed paths.
That scenario first failed only because the leader started outside the
start-up lock's sector. The earlier campaigns used the stationary-observer
routes.

Under heavy host load, Clearpath's Gazebo controller spawner used to time out
after 5 s, leaving the robot unable to move. It now waits up to 30 s
([patch](../project/dependency_patches.md#controller-switch-timeout-patch)).
Gazebo runs pin Gazebo transport to loopback (`GZ_IP=127.0.0.1` unless the
caller sets it). Left to all of the host's interfaces, discovery logged
`Exception sending a multicast message: Network is unreachable`, and the crowd
start request went unanswered five times in a row. On the following routes, a
Gazebo crowd-8 run then succeeded with no wrong-follow time: the robot drove
29 m and stayed 1.21 m or more from every bystander.

## Crowd simulation

The F1 `crowd_scene` and `qualify_crowd` executables provide all six scene
families, including three crowd densities, in Gazebo and Isaac. They use a
shared licensed animated human asset, the production Ridgeback model and
camera/lidar bindings, and separate simulator-observed ground-truth logs.
The observation robot stays stationary unless an Isaac run passes `--drive`
(see [following launch](#following-launch-and-simulation)). The [F2 benchmark](benchmarks.md)
evaluates tracking; [F3 recognition](recognition.md) uses separate outfit-profile
recordings.

The [crowd simulation reference](simulation.md) owns scene definitions,
commands, asset attribution, sensor readiness, recording, artifact contracts,
qualification gates and limitations.

## Provenance

The lock state machine and camera tracker were ported from the OmTrackVLA
repository's
[`leader_follow` package](https://github.com/Cognitive-Software-Labs/OmTrackVLA/tree/86b1c6e/leader_follow),
where the state machine was checked against the original OmTrackVLA target
wrapper on 24,000 scripted frames with no differences.

## Archived evidence

- [First closed-loop following in Isaac](../../archive/engineering/2026-11-11-f4-first-follow.md) — leader-alone tuning runs and distance-keeping results.
- [Closed-loop following in Gazebo](../../archive/engineering/2026-11-11-f4-gazebo-follow.md) — first Gazebo leader-alone run.
- [Following speed and heading in the explainer office](../../archive/engineering/2026-11-11-f4-office-speed.md) — MPPI speed cap, stop zone, leader-facing turn control and the Gazebo lock losses.
- [Gazebo odometry heading during following](../../archive/engineering/2026-11-11-f4-gazebo-odometry.md) — mecanum yaw error, the IMU-yaw EKF override and the corrected explainer result.
- [Predicting bystanders during following](../../archive/engineering/2026-11-12-f4-people-prediction.md) — the side-crosser near miss, the speed-limit crossing grid, Gazebo office runs and closest approaches.
- [F4 ten-repetition campaign in both simulators](../../archive/engineering/2026-12-10-f4-campaign.md) — 160-run results before and after the lock-recovery fix, and the Gazebo fast-crosser close passes.
- [Holding an escape under way](../../archive/engineering/2026-12-11-f4-escape-hold.md) — fresh, sticky and light escape holds on crossing and crowds in both simulators.
