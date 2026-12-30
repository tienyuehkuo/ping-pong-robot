# Ball physics of the ROS 2 controller

`ros2/src/ball_physics` is a small C++ library that predicts the ball. It is not a node, because
several nodes need it. It has three parts:

| Part | Question | Its numbers |
|---|---|---|
| `FlightModel` | How does the ball move through air? | `drag`, `curve` |
| `ContactModel` | How does the ball leave a surface that it hits? | `bounciness`, `friction` |
| `PathPrediction` | Where will the ball be, through bounces on the table? | None, it uses the other two |

The flight estimator will use the path prediction to explain what the cameras saw. The hit planner
will use it to look ahead, and the contact model with the racket's numbers to choose a hit.

## In the air

With position, velocity and spin in the `table` frame:

```
acceleration = gravity - drag * speed * velocity + curve * (spin x velocity)
```

## At a surface

One rule serves the table and the racket. A surface faces some way, may move, and has its own two
numbers. The table is simply a surface that faces up and stands still. Only the ball's movement
compared with the surface matters: the ball keeps part of its speed toward it, and friction acts
against the sliding of the point that touches. Friction stops the sliding completely unless it is
too weak for that. How it splits between speed and spin follows from the ball being a hollow shell.

Real racket rubber also stretches and springs back, which this rule cannot do. If real hits do not
fit, the racket needs a third number.

## Calibration

| Number | Meaning | Best seen in |
|---|---|---|
| `drag` | How strongly air slows the ball | Fast balls with little spin |
| `curve` | How strongly spin bends the path | Spinning balls that also bounce |
| `bounciness` | Part of the speed toward the surface that is kept | A simple drop |
| `friction` | How strongly the surface grips | Spinning balls that also bounce |

The table and the racket each have their own last two, so there are six numbers in all.

They are to be found by calibration and never adjusted during play. In the air only `curve`
times spin can be seen, so twice the spin with half the `curve` looks the same. A bounce depends on
the spin itself and tells them apart. The calibration is not built yet.

## Compared with Gazebo (2026-12-27)

The 48 saved serves of the [one-return test](../../archive/docs/research/gazebo-one-return.md). The model got only the true
state at the serve, and predicted up to the racket hit, 0.6 to 1.2 seconds later. `drag` (0.134) and
`curve` (0.00342) came from the formula that the simulated air uses, `bounciness` (0.847) and
`friction` (0.293) from the old project's camera calibration of this table. Nothing was fitted to
these serves.

| Distance from the true position | Median | Largest |
|---|---|---|
| Just before the bounce | 3 mm | 5 mm |
| Just before the racket hit | 28 mm | 85 mm |
| The same, leaving out the curve | 68 mm | 425 mm |
| The same, leaving out friction | 385 mm | 703 mm |

- **The bounce causes most of the error.** Gazebo's friction pushes a little too far, by up to
  0.15 m/s. How far depends on where in its 0.5 ms step the ball lands, so no bounce law can
  predict it, and the model does not try. A real table has no such steps, but its own scatter is
  not known yet.
- **Slow balls with extreme spin curve too much.** The simulated air limits the curve once the
  ball's surface turns faster than the ball flies. The model has no limit. That added 12 to 27 mm
  in 3 of the 48 serves.
- One prediction of 0.8 s with a bounce took 7 microseconds on an Apple M4. A Raspberry Pi was not
  tried.

## Limits

- The contact model was compared with Gazebo only for the table. The saved serves do not tell how the
  racket faced and moved, so its racket use has only been tested against cases worked out by hand.
- The air agrees this well because it has the same formula as the simulated air. It is no evidence
  about a real ball.
- Left out: spin slowing down, bounciness that changes with speed, wind, and a table that is not
  level. These are the first things to add if real flights do not fit.
- The net and the edges of the table are ignored.
