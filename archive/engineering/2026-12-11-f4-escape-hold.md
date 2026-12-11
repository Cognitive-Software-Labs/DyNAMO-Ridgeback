# Holding an escape under way, F4 crossing and crowd campaigns

Recorded dates: 2026-12-11
Tested revisions: `ef38864d82c853a7c2d43ba2fad88f1ec6a34ed9`
Provenance: partial

Both campaigns below ran at the revision above plus the uncommitted
lock-recovery fix of the
[ten-repetition campaign](2026-12-10-f4-campaign.md) and an uncommitted
change to `people_predictor`. The predictor change at the final settings is
preserved as [escape_hold.patch](assets/2026-12-11-f4-escape-hold/escape_hold.patch);
the first campaign differed from it only in the `escape_keep` and
`escape_switch` defaults. Host load was not controlled: the workstation was
shared with other users' Isaac jobs. The baseline is that record's
`20261210-f4-shadow` campaign, which decided every escape afresh.

## Problem

In `20261210-f4-shadow` the fast crosser passed within 0.03–0.37 m of the
robot in five of 30 Gazebo crowd runs. Replaying the recorded predictor inputs
showed that a marginal escape was published on some messages and not on the
next ones, and sometimes changed direction. Between escapes Nav2's forward
command carried the robot from 1.3 m/s into the walker's lane.

## Change

An escape published for the previous message is passed back to
`escape_velocity`, which then holds it:

- It no longer has to beat going on by `escape_margin` (0.2).
- It ends when going on scores under `escape_release` (0.15) or when the
  escape scores worse than going on plus `escape_keep`.
- Its velocity is kept unless another candidate scores better by
  `escape_switch`.

## Campaigns

Both ran `tools/run_leader_follow_campaign --backends gz isaac --scenarios
crossing crowd --repetitions 10 --retries 2`: crossing and crowds of 2, 4 and
8, 80 runs each. Every run in both succeeded with no wrong-follow time and no
identity switch.

| Campaign | `escape_keep` | `escape_switch` |
|---|---:|---:|
| `20261211-f4-escape-hold` (sticky) | 0.2 | 0.1 |
| `20261211-f4-escape-light` (light) | 0 | 0.05 |

Passes are centre distances from simulator truth. "Stopped" means the robot
moved at 0.3 m/s or less.

| Backend | Setting | Passes under 0.5 m | Closest | Escape s per crowd run | Distance error, crowd medians |
|---|---|---|---:|---|---|
| Gazebo | fresh | 6 (0.03–0.43 m), 2 moving | 0.03 m | 2.9–3.2 | 1.60, 2.70, 2.76 m |
| Gazebo | sticky | 0 | 1.07 m | 2.3–4.1 | 1.73, 2.83, 3.23 m |
| Gazebo | light | 0 | 0.57 m | 2.4–4.7 | 1.62, 2.85, 3.13 m |
| Isaac | fresh | 6 (0.29–0.50 m), all stopped | 0.29 m | 1.7–2.9 | 1.02, 1.25, 1.12 m |
| Isaac | sticky | 9 (0.08–0.43 m), 2 moving | 0.08 m | 4.9–6.1 | 1.52, 1.77, 1.60 m |
| Isaac | light | 2 (0.25, 0.48 m), 1 moving | 0.25 m | 2.2–5.4 | 1.13, 1.89, 1.06 m |

Crossing alone had no pass under 0.5 m in any campaign; its closest were
1.29–1.37 m in Gazebo and 0.56–0.80 m in Isaac. Gazebo crowd safety stops
fell from 46 (fresh) to 29 (light); Isaac's were 59 and 56.

## Why the sticky hold failed in Isaac

Three Isaac passes were traced with
[pass_trace.py](assets/2026-12-10-f4-campaign/pass_trace.py)
and replayed with
[predictor_replay.py](assets/2026-12-10-f4-campaign/predictor_replay.py):

- `crowd-8` r00: at 13.87–14.0 s going on at 1.3 m/s scored 0.26–0.35,
  better than the held escape at 0.33–0.38, but the 0.2 keep margin held the
  escape. A later held escape stepped toward the walker, and the collision
  monitor's stop zone froze the robot.
- `crowd-2` r01: a head-on walker, and the escape flipped between left and
  right.
- `crowd-4` r05: the escape lapsed despite the hold, as in the Gazebo
  pattern, and the stop zone froze the robot.

Isaac commands take effect about 0.25 s late, and its lidar walker speed
estimates swing by about 40% within half a second, so the best answer
changes faster than in Gazebo.

## Offline loop

[loop2.py](assets/2026-12-11-f4-escape-hold/loop2.py) closes the loop
offline with the stop zone, a command lag and swinging speed estimates, for
crossing and head-on walkers.
[cross_loop.py](assets/2026-12-11-f4-escape-hold/cross_loop.py) is the
Gazebo crossing loop without them. Both import the predictor from an absolute
workspace path.

| Setting | Isaac-model passes under 0.5 m | Isaac-model closest |
|---|---:|---:|
| fresh | 4 | 0.27 m |
| sticky | 6 | 0.13 m |
| light | 2 | 0.36 m |

The Gazebo-model loop had no pass under 0.5 m at any setting. In
`cross_loop.py` the light hold had 2 passes under 0.5 m (closest 0.40 m),
fresh 2 (0.14 m) and sticky 1. The light settings were chosen from this
sweep before the light campaign ran.

## Remaining Isaac passes with the light hold

- `crowd-4` r01, 0.25 m: a walker came from the side at 0.8 m/s while the
  robot escaped ahead of them, in their direction, at about 0.5 m/s. At
  16.77 s the stop zone halted all motion, and the walker reached the robot
  at 17.5 s.
- `crowd-8` r07, 0.48 m: the robot drove on at 1.0–1.1 m/s without an escape
  and crossed just ahead of the walker, who passed behind it. The
  collision monitor commanded a stop at 8.0 s, as the walker came within
  0.45 m; the robot was still moving at 1.0 m/s when they were closest.
