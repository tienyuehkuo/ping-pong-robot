# TX60 arms in the rally demo

Both rally viewers draw two Stäubli TX60 arms holding the rackets. This is the arm
named in Lin and Syu, *Table tennis ball landing control in a robotic system by
cameras* ([Robotica 42, 2024](https://doi.org/10.1017/S0263574724001693)).

**The cameras see the arms.** While the rally runs, both arms are drawn into every
picture the controllers receive, so an arm can hide the ball from its own cameras or
the opponent's. The controllers are not told where the arms are.

**The arms are not simulated bodies.** They follow the rackets, never limit or change
a swing, have no motors and cannot touch the ball. The moving racket is what hits it.

## Dimensions and mounting

| Item | Value |
| --- | --- |
| Shoulder height above the base plate | 0.375 m |
| Upper arm, forearm, wrist to flange | 0.290, 0.310, 0.070 m |
| Joint ranges (degrees) | ±180, ±127.5, ±142.5, ±270, −122.5 to 132.5, ±270 |
| Joint speeds (degrees/s) | 435, 410, 540, 995, 1065, 1445 |
| Flange to racket centre (our choice) | 0.22 m, handle in the plane of the face |
| Base plate (our choice) | 0.28 m behind the table edge, level with its surface |

The arm figures and the 3D shapes come from ROS-Industrial's
[staubli_tx60_support](https://github.com/ros-industrial/staubli_experimental)
package (Apache 2.0), which cites Stäubli's TX60 instruction manual, D28082802D. We
have not read that manual ourselves. The seven shape files, their licence and exact
revision are in `src/ping_pong_sim/data/models/staubli_tx60/`. The stand, the racket
handle and its attachment are ours; the paper's text does not describe its own.

## How an arm follows its racket

The racket face is a round disc, so turning it about its own normal changes nothing
for the ball. The follower uses that freedom to pick a smooth motion. A TX60 can reach
one pose in eight ways, and changing between them would make the arm jump, so each arm
keeps one of them for the whole rally. It prefers poses inside the joint ranges and
clear of the table, but holding the racket comes first.

During a rally, each new racket command makes the arm plan along the commanded path,
starting from its current joints. It uses only commands already given, never the ball
or later commands. The viewer shows these same poses. This planning time is not
charged to the controllers' clock. The arm can still move very fast when it is almost
straight or the racket leaves its reach; the warnings show this.

The code is in `simulation/tx60.py` (geometry), `simulation/rally_arm.py` (following,
diagnostics and drawing) and `simulation/live_arms.py` (planning during a rally).

## Colours and warnings

In the viewer, a yellow arm has no warnings and a red arm has at least one. The robots'
cameras always see yellow arms, because a real arm would not change colour.

- `unreachable`: the racket is beyond the arm. Links are never stretched; a magenta
  line shows the gap to the racket.
- `joint_limit`, `joint_speed`: a joint is outside the range or speed above.
- `near_singularity`: the elbow or wrist is almost straight.

Warnings are per frame, under `samples[].arms`, with totals in `arm_kinematics`.
Joint speeds and accelerations are finite differences between recorded frames.
Accelerations are exported without a warning because we have no published limit.

## What this shows, and what it does not

In rallies, at least one arm often has a warning, mostly for joint speed or range, and
the racket sometimes goes beyond the arm while braking after a wide hit. So a real TX60 could not perform these swings as they are; the
planner does not know about the arm. Torque and collisions with the table, net or ball
are not checked. The planner also does not avoid blocking its own cameras.

## Replay a saved recording

```sh
MUJOCO_GL=osmesa python -m ping_pong_sim.experiments.arms.replay_rally_arms \
  recorded.json --output reports/rally-arm/replay --host 0.0.0.0 --port 18808
```

This attaches arms to an existing rally without running the controllers again. It picks
the smoothest motion for the whole recording, so its poses can differ from the ones the
cameras saw.
`tools/validation/browser/verify_rally_arm_playback.cjs` checks the warnings shown
during playback.
