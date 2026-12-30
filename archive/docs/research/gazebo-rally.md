# Two robots rally in Gazebo, in real time

Two camera-only controllers play each other live in Gazebo. Nothing waits for them: a late
swing misses.

```sh
docker compose --profile gazebo run --build --rm rally --free-rackets
docker compose stop gazebo-table gazebo-view
```

This plays the 12 rally serve types for 6 seconds each. Add `--seeds 951 952` to choose the
serves and `--duration 10` for longer rallies. The results are text. [Watch it live](../demos/gazebo-live-view.md) at <http://localhost:8777>.

Without `--free-rackets`, [TX60 arms hold the rackets](gazebo-arms.md). This page is about
rackets that fly by themselves.

## How it works

The table, its physics and its contact models are those of
[one return](gazebo-one-return.md). What is new:

- **Two separate controllers.** Each robot runs in its own process with its own connection.
  It receives the time and the pictures of its own two cameras, and can move only its own
  racket. The robots share nothing but the ball.
- **One clock.** Both controllers follow the table's time. The ball starts only when both are
  ready. Commands started at the same time take turns at the table and are never mixed.
- **Separate processors.** With at least six processors, each robot gets three of its own.
  With fewer, the system spreads the work. Gazebo may use all of them; keeping it on the
  remaining four made it slower.
- **No garbage collection during play.** Python's clean-up pauses grow with the length of a
  rally, so they are put off until the rally has ended.

A return counts when the ball lands on the other half after the hit; brushing the net on the way
is allowed. The rally ends at the first ball that is not returned. Scoring uses Gazebo's true
ball path, which is sent only after the rally has ended.

## Results (2026-12-26)

Docker on an Apple M4 with 10 CPUs. Seeds 951 and 952 were not used during development: 24
rallies of at most 10 seconds.

| | |
|---|---|
| Balls returned | 202 of 218 (93%) |
| Returns per rally | median 8, longest 17 |
| Rallies still going after 10 s | 8 of 24 |
| Median distance from the target | 10 cm |
| Table speed, median / slowest | 99.998% / 99.994% |
| Furthest the table fell behind | 11 ms, then caught up |
| Picture delay, median / 99% within | 15 ms / 30 ms |
| Swing commands late, median / longest | 1.3 ms / 9.5 ms |

The 16 lost balls:

- 9 were hit past the table.
- 4 were hit into or off the net. The planner does not consider the net yet.
- 3 were not hit. The robot noticed the ball but had no accepted plan in time.

Strong spin is still harder: robots returned 133 of 137 balls (97%) that they hit below
100 rad/s, and 69 of 78 (88%) above it.

By the true path, every counted return crossed above the net; one brushed it.

## Limits

- Both rackets float and move without limits, and pass through the table. Real arms could
  not [follow every swing](gazebo-arms.md).
- Rallies were stopped after 10 seconds, so the longest possible rally is unknown.
- Results vary between runs, because calculation times differ slightly each time.
- Both robots, the table and the drawing of four cameras share one computer. A slower one may
  not keep up; check `speed` and `largest_lag_ms` in the output.
- The limits of the [one-robot test](gazebo-one-return.md#limits) on air, contacts and picture
  delay apply here too.
