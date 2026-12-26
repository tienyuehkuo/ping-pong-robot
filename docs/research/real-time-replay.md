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

## First result (2026-12-26)

Ten six-second rallies, both sides, in Docker on an Apple M4 with 10 CPUs. A command
is issued 40 ms before the planned hit and counts as on time if at most 5 ms late.

| | Simulated clock | Real clock |
|---|---|---|
| Balls to return | 86 | 86 |
| Swings planned | 82 | 82 |
| Commands on time | 82 | 7 |
| Commands issued after the planned hit | 0 | 19 |

All 6478 pictures were processed. Commands were 19 ms late in the median and 204 ms
at worst.

| Calculation | Median | 99% below | Longest |
|---|---|---|---|
| Detect the ball in one picture | 4 ms | 10 ms | 178 ms |
| Estimate the flight | 14 ms | 39 ms | 1572 ms |
| Plan a swing | 30 ms | 40 ms | 51 ms |
| Check whether to swing now | 3 ms | 10 ms | 14 ms |

A traced example shows where the delay comes from. Every plan schedules its own check
at its swing time, and each check goes through the whole flight history again. About
twenty checks fall together just before the swing, so the command waits behind them.
**The simulated clock does not charge for these checks**, so the rally demo is
optimistic about the controller's timing.
