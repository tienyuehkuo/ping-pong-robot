# One robot returns a served ball in Gazebo, in real time

The camera-only controller plays live against a different simulator than the one it was
developed in. Nothing waits for it: a late swing misses.

```sh
docker compose --profile gazebo run --build --rm one-return
docker compose stop gazebo-table
```

This serves the 12 rally serve types once. Add `--seeds 821 822` to choose the serves.

## How it works

Two containers run side by side:

- **`gazebo-table`** runs Gazebo Jetty with the table, net, ball, one moving racket and one
  robot's two cameras.
- **`one-return`** runs the ordinary controller.

Only pictures and the table's time go to the controller, and only racket commands come back.
The true ball path is sent after the serve has ended and is used only for scoring.

| Part | Who provides it |
|---|---|
| Gravity, table bounce, racket contact, net | Gazebo's own physics |
| Drag and spin force on the ball | Our air model, added at every step |
| Racket motion | Follows the commanded path exactly, with no arm or speed limits |

As in the MuJoCo rally, the free racket touches only the ball and would pass through the table.

**Keeping real time.** Physics runs in steps of 0.5 ms. Gazebo's own pacing skips a beat after
every late step and slowed to about 85–90% speed while the controller was thinking. The table
now paces each step by the real clock and makes up for late ones.

**Contact models.** Gazebo's contacts grip the ball more than MuJoCo's, so the controller has
separate models for this table (`surfaces='gazebo'`). They were learned from pictures of 24
practice bounces and 36 practice throws at a held racket (18 were seen well enough to use),
none of which are test serves:

```sh
docker compose --profile gazebo run --rm --entrypoint python one-return \
  -m ping_pong_sim.experiments.gazebo.calibrate_contacts /tmp/models
```

Scored afterwards against Gazebo's own record, the median velocity error is 0.07 m/s for the
table and 0.04 m/s for the racket. The racket's friction limit was **not** identified: no practice
ball slipped, so the stored 0.3 is only the fit's starting value.

## Results (2026-12-26)

Docker on an Apple M4 with 10 CPUs. Each seed gives the 12 serve types with fresh variations.

| Serves | Returned onto the other half | Median distance from the target | Table speed, median / slowest |
|---|---|---|---|
| Seeds 811, 812 | 21 of 24 | 5 cm | 99.99% / 99.93% |
| Seeds 821, 822 | 22 of 24 | 7 cm | 99.99% / 99.94% |

The racket models differ slightly: the second was recalibrated with stronger practice spin after
the first set was seen. The difference between the sets may be chance.

- All 48 balls were hit, each with one swing. Of the five failures, four flew past the table
  and one hit the net.
- The table was at most 9 ms behind the real clock, and then caught up.
- Pictures reached the controller 10 ms after they were taken (99% within 16 ms).
- Swing commands left at most 3 ms late.

**Strong spin is the weak point.** Below 100 rad/s, 30 of 31 balls were returned; above it, 13 of
17. The contact model is equally accurate for both, so the error comes from estimating the
incoming ball, whose spin the cameras cannot see directly.

## Limits

- One robot and one ball per serve. For two robots, see the [rally](gazebo-rally.md).
- The racket floats and moves without limits. A real arm could not follow every swing.
- The controller's air model has the same formula and values as the simulated air.
- Pictures arrive faster than the 20 ms assumed in the MuJoCo rally. Real cameras may be slower.
- Gazebo's bounce and friction settings are plausible values, not measurements of a real table.
- The controller starts receiving pictures at the moment of the serve.
