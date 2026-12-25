# TX60 arms in the rally demo

Both rally viewers draw two Stäubli TX60 arms holding the rackets. This is the arm
named in Lin and Syu, *Table tennis ball landing control in a robotic system by
cameras* ([Robotica 42, 2024](https://doi.org/10.1017/S0263574724001693)).

**The arms are display only.** They are added after both camera controllers have
finished, follow the recorded rackets, and never limit or change a swing. They are
not simulated bodies: they have no motors, cannot touch the ball, and do not appear
in the controllers' camera images. The moving racket is what hits the ball.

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
for the ball. The follower uses that freedom, plus the eight ways a TX60 can reach
one pose, and picks the smoothest motion for the whole recording. It prefers poses
inside the joint ranges and clear of the table, but holding the racket comes first.
Because it sees the whole recording, it is not something a live robot could run.

The code is in `simulation/tx60.py` (geometry) and `simulation/rally_arm.py`
(following, diagnostics and drawing).

## Colours and warnings

A yellow arm has no warnings. A red arm has at least one:

- `unreachable`: the racket is beyond the arm. Links are never stretched; a magenta
  line shows the gap to the racket.
- `joint_limit`, `joint_speed`: a joint is outside the range or speed above.
- `near_singularity`: the elbow or wrist is almost straight.

Warnings are per frame, under `samples[].arms`, with totals in `arm_kinematics`.
Joint speeds and accelerations are finite differences between recorded frames.
Accelerations are exported without a warning because we have no published limit.

## What this shows, and what it does not

On the first six seconds of four saved rallies, at least one arm had a warning in
22–49% of frames, mostly for joint speed. The largest gap was 0.29 m, while braking
after a wide hit. So a real TX60 could not perform these swings as they are; the
planner does not know about the arm. Torque, collisions with the table, net or ball,
and camera views blocked by an arm are not checked.

## Replay a saved recording

```sh
MUJOCO_GL=osmesa python -m ping_pong_sim.experiments.arms.replay_rally_arms \
  recorded.json --output reports/rally-arm/replay --host 0.0.0.0 --port 18808
```

This attaches arms to an existing rally without running the controllers again.
`tools/validation/browser/verify_rally_arm_playback.cjs` checks the warnings shown
during playback.
