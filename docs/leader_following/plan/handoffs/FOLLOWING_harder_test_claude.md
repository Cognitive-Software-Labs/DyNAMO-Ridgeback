# Handoff: F4 harder simulation test (sensor noise, real-time)

Author: Claude (Claude Code session on the `leader-following` branch)
Date: 2026-12-14
Tested revision: `3dece4fc` plus the uncommitted changes listed below
Governing plan: [FOLLOWING — Leader following in crowds](../FOLLOWING_leader_in_crowds.md)

## Why this work exists

Every F4 result so far ran Isaac with ideal sensors: geometric depth without
noise, odometry without drift, and simulation paced at half real time, which
gives perception twice its real-time compute budget. The robot's nodes never
read simulator truth (truth only animates the scripted walkers, scores runs and
places the GUI camera), but these conditions make the results easier than the
robot will see. This test reruns the six plan scenarios with realistic sensor
noise at real-time pacing to see what survives before F5.

## Live state at handoff

- No physical robot was used.
- The harder-test batch (eight Isaac runs, 11:30–11:43) has finished; no
  simulator from it is running. Two `follow_recorder` processes from earlier
  runs (`20261214T093833Z-*` and `20261214T094201Z-*` event files) were still
  alive at handoff; they were left alone because they may belong to the
  user's own terminal runs. Check with
  `pgrep -u "$USER" -af 'isaac_venv|follow_leader|follow_recorder|crowd_runner'`.
- Batch script and log (scratchpad, may be cleared):
  `/tmp/claude-1001/-home-pratham-Documents-ChatGPT-DyNAMO-Ridgeback/9fa3fd18-bb90-4566-b642-7b8e2fcbe77b/scratchpad/hard_batch.sh`
  and `hard_batch.log` beside it. Runs are in
  `artifacts/leader-following/20261214-hard-isaac-*`, each with its own
  `pacing.json`.

## Uncommitted changes (working tree)

Tests pass (`289 passed, 2 skipped`); graphify not yet rebuilt; not committed.

| File | Change |
|---|---|
| `src/ridgeback_leader_follow/ridgeback_leader_follow/simulation_performance.py` | `DriveOptions.sensor_noise` (`off` or `realistic`) with `depth_fidelity` (`ideal`/`d455`) and `odom_noise` (0/1) properties |
| `src/ridgeback_leader_follow/ridgeback_leader_follow/crowd_runner.py` | `--sensor-noise {off,realistic}`; requires `--drive` and `--backend isaac` |
| `src/ridgeback_leader_follow/ridgeback_leader_follow/crowd_isaac.py` | Passes depth fidelity and odometry noise to the camera and rig; `write_pacing` writes `pacing.json` (requested and achieved real-time factor) per driving run |
| `src/ridgeback_leader_follow/test/test_sensor_noise.py` | New: option validation, argument errors, pacing record |
| `docs/leader_following/architecture.md` | Run paragraph: factor is an upper bound, 0.54 achieved, what `--sensor-noise realistic` does |

Also uncommitted, but **not part of this handoff's changes**: at 11:45
`people_predictor.py` and `test/test_people_predictor.py` held another
session's work in progress on next step 1. It leaves a standing person out of
the speed limit and the escape when Nav2's latest plan keeps `plan_clearance`
0.6 m from them (`still_speed`, `plan_clearance`, `plan_offset`,
`path_ahead`). Coordinate with that session before editing or committing those
two files.

`tools/run_leader_follow_sim` passes unknown options through, so
`tools/run_leader_follow_sim --backend isaac --scenario crowd --crowd-size 8
--sensor-noise realistic --real-time-factor 1.0` works as is.

## Results so far

Smoke run `artifacts/leader-following/20261214-hard-isaac-crowd-8`
(noise on, 1.0 requested, headless):

- **Real time is not reachable here.** `pacing.json`: 40 s of scene took 74 s,
  achieved factor 0.541. Earlier runs at 0.5 were also near half speed.
- **Identity held:** correct lock 98.7%, wrong-follow 0 s, no switch, two
  losses recovered in 0.25 s. Odometry drift stayed under 0.21 m.
- **The run failed on following:** final distance 7.11 m (success needs at
  most 3 m), median distance error 3.53 m.

Cause, traced from `20261214-hard-isaac-crowd-8.events.jsonl`: from 32 s to
40 s `people_predictor` held the speed limit at 0.05 m/s while the robot stood
at (14.0, −0.9) facing −x. Walker `lf_crowd_4` ends its route standing at
(13.0, −0.3), 1.1 m ahead and 0.45 m to the side of the robot's straight-ahead
line (tracked as id 42 at 12.96, −0.41; a real person, not a noise phantom).

- `speed_decision` scores candidate speeds only along the robot's current
  direction of travel, so driving on scores as brushing the person and the
  limit drops to `min_speed`.
- `escape_velocity` starts only when the forward score reaches
  `escape_threshold` 0.3; at 1.1 m the closeness is 0.2, so no escape starts.
- Nav2's plan bends around the person, but MPPI scales all motion by the
  0.05 m/s limit, so the robot cannot take it. In the clean runs the robot had
  passed x = 13 before the walker stopped; noise changed the timing.

This is a real deadlock (a person standing near the robot's path freezes it),
not a sensor artefact.

### All runs: clean (2026-12-13) against noisy (2026-12-14)

Clean runs are `20261213-follow-isaac-<scenario>` (ideal sensors, 0.5
requested); noisy runs are `20261214-hard-isaac-<scenario>` (realistic noise,
1.0 requested). All headless, one run per scenario.

| Scenario | Success clean / noisy | Correct lock | Losses | Distance error (m) | Final distance (m) | Closest bystander (m) | Achieved speed |
|---|---|---|---|---|---|---|---:|
| leader alone | yes / yes | 99.9% / 100% | 0 / 0 | 0.93 / 1.01 | 1.23 / 1.24 | – | 0.570 |
| crossing | yes / yes | 98.2% / 98.2% | 3 / 3 | 1.42 / 1.37 | 1.56 / 1.56 | 0.91 / 0.89 | 0.568 |
| look-alike parallel | yes / yes | 99.9% / 100% | 0 / 0 | 0.98 / 1.02 | 1.23 / 1.24 | 1.72 / 1.72 | 0.563 |
| look-alike crossing | yes / yes | 99.9% / 99.7% | 0 / 1 | 0.98 / 1.00 | 1.23 / 1.28 | 1.64 / 1.65 | 0.568 |
| leader stop | yes / yes | 99.9% / 99.5% | 0 / 1 | 1.05 / 0.91 | 1.61 / 1.62 | 2.65 / 2.59 | 0.546 |
| crowd 2 | yes / yes | 99.2% / 98.3% | 1 / 3 | 1.22 / 0.97 | 1.56 / 1.25 | 1.56 / 1.76 | 0.565 |
| crowd 4 | yes / yes | 98.9% / 99.3% | 2 / 1 | 1.02 / 1.02 | 1.23 / 1.24 | 1.47 / 1.36 | 0.550 |
| crowd 8 | yes / **no** | 98.6% / 98.7% | 2 / 2 | 2.05 / 3.53 | 1.48 / **7.11** | 1.23 / 1.12 | 0.541 |
| crowd 8, performance render | – / yes | – / 98.9% | – / 2 | – / 1.63 | – / 1.54 | – / 1.30 | 0.546 |

Every noisy run kept wrong-follow at 0 s with no identity switch; every loss
recovered (median 0.10–0.27 s). Eight of nine noisy runs succeeded. The noisy
crowd 8 failure is the standing-person stall above; the repeat with
performance rendering passed, so the stall depends on walker timing rather than
on noise itself.

Real time was not reached in any run: achieved 0.54–0.57 against 1.0
requested, and performance rendering did not help (0.546). Perception
therefore still had close to twice its real-time budget; the remaining gap to
the robot is compute timing, not sensor noise.

## Update 13:05 — standing-person fix: wider ring for standing people (first session)

Cause of the regression above: the costmap marks each person with a 0.3 m
disc, and NavFn keeps the robot's centre only its 0.4 m half-width beyond it,
so plans may pass 0.7 m from a person's centre. The collision monitor's stop
zone reaches 0.65 m to each side, and legs add about 0.2 m, so a person passed
at 0.7 m trips it.

Fix in `people_predictor.py`: a person standing still also gets a ring at
`standing_radius` 0.6 m in `leader_follow/people_obstacles`, so plans keep
about 1 m from them; `plan_clearance` is now 0.95 m, so they are exempt from
the speed limit only when the plan really keeps them outside the stop zone;
ring points within `standing_keep_out` 0.7 m of the robot are dropped, so
someone stopping beside the robot never covers its footprint. A test checks
these settings against the stop zone and footprint in
`follow_nav2_params.yaml`. `299 passed, 2 skipped`; package rebuilt (the
installed node is a copy, not a link).

Isaac runs `artifacts/leader-following/20261214-ring-isaac-*`, all headless,
**13 of 13 succeeded** with no wrong-follow time:

| Run | Final distance | Closest pass to the standing walker `lf_crowd_4` | Stop zone held it? |
|---|---:|---:|---|
| crowd 8 ideal ×3 | 1.49 / 1.60 / 1.51 m | run 2: 1.07 m | no |
| crowd 8 noisy ×3 | 1.57 / 1.57 / 1.34 m | runs 2 and 3: 1.09 m, 0.91 m | no |
| leader alone, crossing, look-alike ×2, leader stop, crowds 2 and 4 | 1.22–1.54 m | – | no |

Three crowd-8 runs met the standing walker and drove past at 0.91–1.09 m
without crawling or stopping; for comparison, before any fix the noisy run
crawled beside them at 1.12 m, and the 0.6 m exemption parked 0.74 m from them
under the stop zone. The other three never passed close to a standing walker.

## Open next steps

1. Standing-person deadlock: fixed by the wider standing ring (update 13:05).
   Repeat crowd 8 more often (for example 10 runs each way) before relying on
   it, since only three runs met the standing walker.
2. If real time remains unreachable, report results at the achieved factor and
   state that perception had about twice its real-time budget.
3. Commit the option, test and doc (graphify already rebuilt), refresh the
   results page with `tools/leader_follow_results_page`, and republish it.
4. When absorbed, move this file to
   `archive/engineering/2026-12-14-f4-harder-test-handoff.md` with the standard
   archive header.

## Update 12:05 — batch read, first deadlock fix regressed (second session)

Remaining noisy batch runs all succeeded (leader stop, crowds 2 and 4, crowd 8
with `--render-quality performance`). Every noisy run's metrics match its
clean 20261213 run except the crowd-8 stall. `pacing.json`: achieved factor
0.541–0.570 with 1.0 requested; performance rendering 0.546, so it does not
make real time reachable.

Uncommitted attempt (in the working tree): `people_predictor.limiting_people`
drops a standing person (under 0.2 m/s) from the speed limit and escape when
Nav2's `plan` stays 0.6 m from them; six tests in `test_people_predictor.py`;
`architecture.md` paragraph; results page gained Sensors/Pace columns and
skips metrics files with no runs. Scoring along the plan alone was rejected:
offline, crawling still scored best along a plan passing 1.1 m away.

Post-fix runs (`20261214-hardfix-*`, `20261214-fix-isaac-*`): 9 of 10
succeeded, but **clean crowd 8 failed** (final gap 8.17 m, one safety stop).
`lf_crowd_4` stopped at (13.0, −0.3); exempt, it no longer slowed the robot,
which drove at 1.3 m/s along a plan about 0.7 m (NavFn's inscribed minimum)
from them and came to rest at (13.15, −1.03), 0.74 m away. The collision
monitor's StopZone (±0.73 × ±0.65 m, stops every direction) then held it for
the last 12 s. The two noisy post-fix crowd-8 runs never met a standing
walker, so they do not test the fix. The exemption therefore only moves the
freeze from the speed limit to the stop zone; the plan must keep a standing
person outside the stop zone (about 0.9–1.0 m centre to centre) before
exempting them is safe.
