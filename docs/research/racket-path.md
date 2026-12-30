# Moving the racket to the ball

The [hit planner](hit-planner.md) says where the racket must be at the hit, how it must face and
how fast it must move. The racket path is the way there. It is plain C++ in `ros2/src/racket_path`,
with a node around it that sends the path as points with times. A racket in Gazebo follows it. To
watch it, see [the ROS 2 demo](../demos/ros2-ball-observer.md).

## One smooth curve

The racket always moves from its current state to one goal: the hit, or home if there is none. A
state is a place and an orientation, with their velocities and accelerations.

Each number follows a polynomial of the fifth degree. That has six coefficients, just enough for
value, velocity and acceleration at both ends. Of all curves with the same ends, it has the smallest
squared jerk, added up over the time.

At the hit, the acceleration is zero and the racket does not turn. So its speed and facing hardly
change shortly before the hit, and a small error in time does little harm.

Solving again on the way to the same goal gives exactly the rest of the same curve. So the path can
be solved again for every new plan, and only bends as much as the plan has changed.

## Orientation

The orientation is stored as one turn away from home: a vector along the axis, as long as the angle.
Its three numbers follow the same curves as the place.

A planned hit says where the racket faces, but not where its handle points, which makes no difference to
the ball. The path takes the smallest turn from home that gives the right facing, so the handle stays
about where it was.

While the axis of the turn changes, the real angular velocity is not just the velocity of those three
numbers, because the order of rotations matters. A formula corrects this.

## One loop

The planner keeps answering one question: from where the racket is now, what is the smoothest way to the goal?
The goal is the newest hit, or home if there is none.

```text
  /hit
   │
   ▼
racket path planner ── /racket_path ──→ arm
   ▲                                     │
   └────────── /racket_state ────────────┘
```

It plans again whenever one of the two is updated, the racket's state or the goal. There is no clock. So an error of
the arm is not corrected separately: the next path simply starts where the racket really is. The planner knows
nothing about the arm.

A path starts at the measured racket, at the time of the measurement. That is already a few milliseconds ago when the
path is planned. The arm looks up what the path wants at the moment its command takes effect, so the first few
milliseconds are never used. Meanwhile the racket still follows the path before, but near their start both are almost
the same.

A measurement tells place, facing and speed, but no acceleration. That comes from the path before. If each
path started without acceleration, the racket would hardly get going.

If the racket was never measured, as the free rackets in Gazebo, it is taken to be on its path. Then only a new goal
gives a new path.

**It never plans a move shorter than 0.1 s**, because even a small one would need a large acceleration. From this follows:

- In the last 0.1 s before a hit, the last path is carried out.
- A hit that is closer than that is not begun.
- At home, a measured racket is led gently back, always within the next 0.1 s.

The way home after a hit takes half a second and is planned together with the hit. One more rule protects from late
messages: a hit less than 0.3 s after the last one must be the same ball, so it is ignored.

With a pretend racket and no arm, which is measured 500 times a second and where a path takes 10 ms to have
an effect, the loop does this:

| Racket | Off at the hit without the loop | With the loop |
|---|---|---|
| Pushed 5 cm away, 0.3 s before the hit | 5.0 cm | less than 0.01 cm |
| Always moves at 98% of the asked speed | 1.2 cm | 0.4 cm |
| At 90% | 5.9 cm | 2.7 cm |

At 500 updates a second, the planner needed about a tenth of a core of a Mac. The web console shows only 30 paths a
second, because showing all of them took almost a whole core.

A slow racket still misses, because each new path starts from its low speed. Nothing notices when
an arm cannot reach a hit in time, or when it stops telling where the racket is.
[How it works with a simulated UR15](ur15-arm.md#one-loop-with-the-planner-2026-12-30).

## It swings back first

The curve does not know what is in the way, and it never waits. If the way is shorter than 0.4 times
the speed at the hit times the time, it goes back first to gain room. The more time there is, the
gentler the motion, and the farther back it goes. Upwards, this means a dip towards the table.

## Where home is

Home is in the middle, **13 cm behind the table's end and 40 cm above the table**, facing the
opponent: (-1.5, 0, 0.4) in the table frame. The racket does not wait before it swings.

This was chosen by replaying 24 recorded serves (2026-12-29): simulated sight lines with 1 mrad of
error, the real estimator, planner and path, and each plan used 15 ms after its picture. The racket
is a disc with a radius of 12 cm, as in Gazebo. The target asks for no spin and 0.5 s of flight.

| Home above the table | Waits until 0.4 s before the hit | Through the table before the hit | Closest of the others | Top acceleration, median |
|---|---|---|---|---|
| 30 cm | no | 5 of 23 | 0.4 cm | 8 m/s² |
| **40 cm** | **no** | **4 of 23** | **0.8 cm** | **9 m/s²** |
| 60 cm | no | 4 of 23 | 2.6 cm | 12 m/s² |
| 40 cm | yes | 4 of 23 | 6.0 cm | 20 m/s² |

In the remaining serve, the ball came too low to be hit. How far home is behind the table made no
difference to the clearance, but farther away needs more acceleration.

So waiting gives more room, but costs twice the acceleration and does not save a single serve. With
2 mrad of error, it is the same: 5 of 24 go through the table, with or without waiting.

The ball was at most 1.4 cm from the middle of the racket. This compares the path with the recorded
flight of the ball.

## The first hits in Gazebo (2026-12-30)

The whole chain ran live, from Gazebo's pictures to a racket that follows the path, for 47 serves.
Only pictures went in, and only the path came out. Gazebo's own record was used afterwards, to score.

| | Serves | Landed on the other half | From the target, median | Largest |
|---|---|---|---|---|
| Racket stayed clear of the table | 35 | 35 | 1.1 cm | 3.1 cm |
| Racket went through the table before the hit | 10 | 10 | 2.2 cm | 4.9 cm |
| Not hit, because the ball was too low | 2 | - | - | - |

**The 10 in the middle row do not count as real returns.** Gazebo's racket touches only the ball, so it
passes through the table, up to 11 cm deep. A real one would crash. The height of the ball at the hit
decides it: at 22 cm or less above the table the racket always went through, and at 25 cm or more never.

In the two serves without a hit, the ball was really 9 and 10 cm above the table at the hit line, where
the planner wants at least 10 cm. In one, a hit was planned first and then withdrawn, and the racket went
home. So such a path ends far from its last plan, here 53 cm, and that is right.

Also measured:

- The ball met the racket 0.5 cm from its middle (median), 1.8 cm at most.
- The flight to the table took 0.499 to 0.510 s, and the target asks for 0.5 s.
- Every path reached the table at least 4 ms before it started.
- After a hit, no second hit was planned by mistake.

These hits are this accurate because the racket does exactly what it is told, with any acceleration,
and because the racket's bounciness and friction were measured earlier with practice balls on this same
Gazebo table. A real arm lags and bends, and a real rubber has to be measured first.

## The first rallies (2026-12-30)

Two separate controllers played each other for 12 games of 10 s, on side 1 and side -1 in turn. In 11 games
the ball was still in play at the end, after 13 or 14 returns. In one, the serve was not hit. The estimators
noticed every hit of the opponent from the sight lines alone.

The paths of 53 of these returns were recorded. The balls landed 1.2 cm (median) and 3.8 cm (largest) from
the target. But in 47 of the 49 hits after the first return, the racket went 2 to 3 cm deep through the table
on its way. So these long rallies do not show yet that a real robot could play them.

Low balls are not the reason here: the ball was 26 to 33 cm above the table at the hit. A trial with 0.6 s of
flight raised it to 33 to 38 cm, and still 42 of 50 went through. The racket swings back first, and with the
upward speed of the hit that means down, see [above](#it-swings-back-first). Waiting before the swing would
make it swing back less.

## Not solved: low balls

In four of the recorded serves the ball is only 13 to 20 cm above the table at the hit, and the racket has to come
from below, where the table is. No home and no waiting changes that. In three of them, the swing goes
up at 2 to 2.6 m/s.

That fast swing comes from the target. These balls arrive with 120 to 140 rad/s of topspin, and
asking for no spin means cancelling it. If the target asks for 100 rad/s of backspin instead, no
racket goes through the table before the hit. But then some swing down, and go through it just after
the hit. Hitting such balls farther back, where they are higher, may be another way out.

Also open: a first plan that arrives just over 0.1 s before the hit is still followed. That can need
more than 100 m/s², which no real arm could do.
