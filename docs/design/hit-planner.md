# Planning a hit

The hit planner decides when, where, at what angle and how fast the racket meets the ball. Its answer is
the racket's state at the moment of the hit. How the racket gets there and back is not its concern, but
that of the [racket path planner](racket-path.md).

It chooses where to hit, finds how the racket must meet the ball, and gets the ball over the net. These
parts are plain C++ in `ros2/src/hit_planner`, and a node connects them to the `flight` and `hit`
topics.

## Where to hit

The ball is hit where it crosses a fixed line across the table. The planner follows the predicted
path in steps of 0.01 s until the ball is past the line, then halves that step again and again to
find the moment. The answer is the time and the ball's position, velocity and spin, or why there is
no hit:

- it never gets to the line
- it gets there without a bounce on our side
- it bounces on our side a second time before the line
- it is too low at the line

The path ahead does not show whether the ball has already bounced. The estimator knows, as it
follows the flight from its start, and sends the count with every flight. If it wrongly starts a new
flight after a bounce, that count is lost, and the planner sees no hit.

## Where the line is

40 cm before the end of the table, with the ball's middle at least 10 cm above it. This was chosen
to make returning serves work in the demo (2026-12-29). The best line depends on how the ball comes
in. In saved rallies of the earlier controller, this many balls were playable:

| Line | 24 serves | 197 shots of the opponent |
|---|---|---|
| 60 cm before the end | 20 | 26 |
| 40 cm before | 20 | 62 |
| 20 cm before | 18 | 87 |
| At the end | 9 | 133 |
| 20 cm behind | 4 | 134 |

Most serves bounce twice before they get behind the table, and most shots of the opponent have not
bounced yet 40 cm before its end. A rally will need more than one line: 24 and 196 of these balls
were playable somewhere. The 10 cm is an assumption, to leave room for the racket.

## Tested on recorded serves (2026-12-29)

24 serves of the simulated table, seen by the real ball observers. The true ball could be hit in 23
of them; one was too low. The planner, given only the estimated flight, came to the same answer in
all 24. Its hit point compared with where the ball really crossed the line, median and 95%:

| Camera error | 0.2 s before | 0.1 s before |
|---|---|---|
| As recorded | 0.6 and 1.4 cm | 0.6 and 1.2 cm |
| With 2 mrad added | 1.1 and 4.4 cm | 0.7 and 1.3 cm |

One choice takes about 0.006 ms on a laptop. It has not run on a Raspberry Pi or with real cameras.

## Finding the racket's facing and velocity

A target comes on the topic `/target`, or from the settings until then. The one in use is on `/aim`.
A target says how the ball arrives: the landing place, the flight time and the spin, as a vector in
the table frame. For a ball that flies straight ahead, y is topspin and z is sidespin. In the flight
model the spin does not change in the air, so the ball leaves the racket with the same spin.

These are six numbers, but the racket has only five to choose: two for its facing and three for its
velocity. The place and the time are always met. The spin is a wish, and the ball gets the nearest
spin that the racket can give:

- The spin around the direction of the push cannot change, so that part of the wish is dropped.
- If friction is too weak for the rest of the change, the ball gets only a part of it.

**First, the velocity at which the ball must leave.** Start with a straight line to the target. In
each round, work out the spin, predict where the ball is after the flight time, and change the
velocity by the miss divided by the flight time. Without air this is exact after one round. With air
each round usually makes the miss about five times smaller, and there are always ten. That is too few
for long flights with much spin, such as 0.9 s with 300 rad/s. If the ball would then land more than
1 mm from the target, there is no hit.

**Then the racket, from formulas.** `change` is the velocity after the hit minus the velocity before.

- Facing: along `change`, tilted so that a part of the push rubs the ball and gives the spin.
- Speed straight out of the racket: the speed of the ball in that direction, plus the push divided by
  (1 + bounciness).
- Speed along the racket: such that the racket slides past the ball just as fast as the rub needs.

There is also no hit if the racket would have to pull the ball. The limits of an arm are not considered,
and the net only in the next part.

The earlier project searches for the racket's facing and velocity in one go. That can weigh limits of
the arm, which these formulas cannot, but it has more unknowns and only finds an approximate racket.

## Hits for the recorded serves (2026-12-29)

For the 23 playable serves, with the target in the middle of the other half, 0.5 s of flight and the
racket numbers of the earlier Gazebo calibration (bounciness 0.854, friction 0.3):

| Topspin asked for | Topspin given | Racket speed |
|---|---|---|
| -100 rad/s | -100 to -89 | 0.8 to 3.0 m/s |
| 0 | -1 to 3 | 1.3 to 2.8 m/s |
| 100 rad/s | 3 to 65 | 2.3 to 3.5 m/s |

According to the same physics models, every ball lands within 0.001 mm of the target, and passes the
net at least 16 cm above it. One solution takes 0.035 ms on a laptop.

Planned from the estimated flight 0.1 s before the hit, without spin asked for, the balls would land
0.9 cm (median) and 5 cm (largest) from the target. With 2 mrad of added camera error it is 4 and 14
cm. This assumes a racket that does exactly what was planned and a contact like our model, so it
shows only what the estimate costs. For real contacts, see
[the first hits in Gazebo](racket-path.md#the-first-hits-in-gazebo-2026-12-30).

## Getting over the net

Place, time and spin leave only one path to the target, so its height over the net is a result. If
the ball would pass too low, the flight time gives way: a longer flight is higher. The place stays.

The planner first tries the target's own time. If that is too low, it tries 0.05 s more, again and
again, up to the longest time allowed. Once a ball gets over the net, it halves the last 0.05 s six
times. That gives the shortest time that gets over the net, to within a millisecond.

The start values are 5 cm between the net and the ball, and 1 s for the longest flight. A target that asks for more is refused.

## Clearance for the recorded serves (2026-12-29)

For the same 23 serves, target and racket numbers as above, with -100, 0 and 100 rad/s of topspin
asked for:

| Time asked for | Balls that needed longer | Longest time taken | Lowest clearance planned |
|---|---|---|---|
| 0.5 s | none | 0.5 s | 16 cm |
| 0.3 s | 4 to 8 of 23 | 0.39 s | 5 cm |

In all these cases a longer flight was also a higher one, from 0.2 to 1 s. The search relies on that.
One plan takes 0.04 ms on a laptop, or up to 0.5 ms if the time has to change.

How much clearance is needed depends on how wrong the height can be. Planned from the estimated
flight 0.1 s before the hit, the ball would pass the net this far from the planned height:

| Camera error | Median | Largest | Most below the plan |
|---|---|---|---|
| As recorded | 0.3 to 0.6 cm | 1.8 cm | 1.3 cm |
| With 2 mrad added | 0.6 to 0.9 cm | 4.2 cm | 2.9 cm |

So 5 cm is enough for the errors of the estimate. As before, this assumes a perfect racket and a
contact like our model. Errors of a real racket come on top and are not measured yet.

## Plans change until the hit

The node plans again for every flight and remembers nothing, so a better estimate gives a better
hit. It does not decide when a plan is final: that depends on how fast a racket can still react, so
it is left to the racket path planner.

Live, for 11 serves of the simulated table (2026-12-29), this is how far each plan was from the last
one before the hit, median and 95%:

| Time before the hit | Racket place | Hit time | Facing | Racket velocity |
|---|---|---|---|---|
| 0.3 to 0.5 s | 1.3 and 3.9 cm | 11 and 26 ms | 1.7 and 3.3° | 0.06 and 0.11 m/s |
| 0.2 to 0.3 s | 0.3 and 1.2 cm | 4 and 13 ms | 0.5 and 2.0° | 0.02 and 0.09 m/s |
| 0.1 to 0.15 s | 0.2 and 0.4 cm | 0.6 and 4.6 ms | 0.1 and 0.6° | 0.00 and 0.03 m/s |

This shows how plans settle, not how right the last one is.
