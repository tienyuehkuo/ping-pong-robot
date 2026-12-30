# Real-time replay of recorded camera pictures

The rally demo runs on a simulated clock: a calculation is timed, and that time is
added to the clock. This experiment runs the same controller on a real clock to ask
one question: **are the swings ready in time on this computer?**

One rally is recorded with every picture both controllers saw. Each controller then
gets its own pictures again, at the moments they originally arrived. Ball detection
and decisions run in one process; estimation and planning each have their own.
Nothing waits for a slow calculation.

```sh
python -m ping_pong_sim.experiments.control.real_time_replay record --seed 11 --output results/rally-11.zip
python -m ping_pong_sim.experiments.control.real_time_replay replay results/rally-11.zip --output results/real-time.json
```

Recording a six-second rally takes a few minutes. Do not run other heavy work during
a replay, because it measures speed.

## What it does and does not show

- The replay is **open loop**. The recorded ball does not react to the replayed swings,
  so it says nothing about where a replayed shot would land.
- The controller receives only pictures, calibration and timestamps. The recorded ball
  and contacts are used for scoring after the replay has ended.
- Picture delivery keeps the modeled 15–25 ms delay. Sending pictures from a real
  camera and commands to a real arm is not included.
- It is ordinary Python on a general-purpose computer, with no real-time guarantee.

## Results (2026-12-26)

Ten six-second rallies, both sides, in Docker on an Apple M4 with 10 CPUs. A command
is issued 40 ms before the planned hit and counts as on time if at most 5 ms late.
Both real-clock columns replay the same recordings.

| | Simulated clock | Real clock, first version | Real clock, one current plan |
|---|---|---|---|
| Balls to return | 86 | 86 | 86 |
| Swings planned | 82 | 82 | 82 |
| Commands on time | 82 | 7 | 81 |
| Commands issued after the planned hit | 0 | 19 | 0 |
| Median command delay | 0 ms | 19 ms | 0.8 ms |
| Longest command delay | 0 ms | 204 ms | 5.5 ms |

All 6478 pictures were processed in both replays.

**What was wrong.** The controller solves the hit about twenty times per ball. Every
solution set its own alarm at its swing time, and every alarm went through all earlier
solutions and estimates again. These checks piled up just before the swing, and the
command waited behind them.

**What changed.** The controller now keeps one current plan. A new solution or estimate
is compared once, when it takes effect, and only the current plan has an alarm. The rule
for choosing a plan is the same: on these recordings the old and new versions agreed on
all 3601 checks.

| Calculation, after the change | Median | 99% below | Longest |
|---|---|---|---|
| Detect the ball in one picture | 4 ms | 10 ms | 13 ms |
| Estimate the flight | 13 ms | 20 ms | 1603 ms |
| Plan a swing | 30 ms | 37 ms | 49 ms |
| Check whether to swing now | 0.2 ms | 1.4 ms | 2.9 ms |

## Still open

- An estimate occasionally takes more than a second, which would lose that ball.
- The simulated clock still does not charge for the swing checks. They are now short,
  but the rally demo remains slightly optimistic about timing.
