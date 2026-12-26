# TX60 arms hold the rackets in Gazebo

The [two-robot rally](gazebo-rally.md) now uses two jointed Stäubli TX60 arms. A racket no
longer flies by itself: it is fixed to the last link of an arm and moves only when the six
joints turn.

```sh
docker compose --profile gazebo run --build --rm rally
docker compose stop gazebo-table gazebo-view
```

Add `--free-rackets` to play without arms.

## How it works

- **The arm.** Lengths, joint axes and shapes are those of the TX60 in the
  [rally viewer](../demos/rally-arms.md#dimensions-and-mounting), with the same stand, handle
  and place behind the table.
- **From command to joints.** The controller sends the same racket commands as before. Turning
  the round racket about its own normal changes nothing for the ball, so the table compares 27
  such turns for each stage of a swing and uses the one with the least joint effort. This takes
  about 2 ms, inside Gazebo's own process, and is included in the lag below.
- **Ideal motors.** Each joint moves exactly as commanded in every 0.5 ms step, whatever the
  torque. No joint range or speed is enforced; they are only compared with the real arm
  afterwards.
- **Contacts.** Only the racket can touch the ball. The arm passes through the table and net.
- **What the cameras see.** Both arms are in the pictures, and can hide the ball. The
  controllers are not told where the arms are.

## Keeping real time

Gazebo draws four cameras on the processor and waits for them. The full shapes have 75,000
triangles for both arms and slowed the table to 0.6 times real time. The table therefore draws
coarser copies, made when it starts: corners are merged within 3 cm, or 1 cm for the small
wrist parts. The original files are unchanged. Drawing with three threads was also faster than
with ten, which competed with the controllers.

## Results (2026-12-26)

Docker on an Apple M4 with 10 CPUs: seeds 951 and 952, 24 rallies of at most 10 seconds. The
[free rackets](gazebo-rally.md#results-2026-12-26) played the same serves, before the changes
here. Rallies differ from run to run, so small differences mean little.

| | Arms | Free rackets |
|---|---|---|
| Balls returned | 130 of 152 (86%) | 202 of 218 (93%) |
| Longest rally, returns | 17 | 17 |
| Rallies still going after 10 s | 2 of 24 | 8 of 24 |
| Median distance from the target | 11 cm | 10 cm |
| Table speed, median / slowest | 99.998% / 99.7% | 99.998% / 99.994% |
| Furthest the table fell behind | 329 ms | 11 ms |
| Picture delay, median / 99% within | 22 ms / 63 ms | 15 ms / 30 ms |

**The arm's reach explains the difference.** The racket is now attached, so it cannot go where
the arm is too short. That happened in 20 of 160 swings and lost 11 of the 22 lost balls. For
the other 11, the racket was in its planned place (7) or no swing was planned (4). The planner
does not know the arm's reach.

The joints put the racket within 0.002 mm of where their angles say it should be.

**The table had less time to spare.** It usually fell 40 to 180 ms behind, mostly in the first
two seconds, and then caught up. While it is behind, the controllers get slightly more
computing time than a real game would give them.
In a later check of eight rallies, one averaged only 97% of real speed.

### Compared with the real arm

Measured over the 0.3 s before each of the 160 planned hits, and never enforced:

| Swings with | |
|---|---|
| the racket in its planned place | 140 |
| all joint angles within the real range | 47 |
| all joint speeds within the real limit | 18 |
| all three | 7 |

The fastest joint typically needed 2.1 times its real speed limit. **A real TX60 could not play
these swings as they are.** The joint choice is quick rather than the best possible, so a better
one would need somewhat less speed.

## Limits

- Motor torque, joint acceleration and collisions of the arm are not checked. Link masses are
  guesses; with ideal motors they hardly matter.
- Where the base stands and how the racket is held are our own choices.
- A slower computer may not keep up. Check `speed` and `largest_lag_ms` in the output.
