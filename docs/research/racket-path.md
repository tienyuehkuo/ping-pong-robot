# Moving the racket to the ball

The [swing planner](swing-planner.md) says where the racket must be at the hit, how it must face and
how fast it must move. The racket path is the way there. It is plain C++ in `ros2/src/racket_path`,
with a node around it that sends the path as points with times. No racket in Gazebo follows it yet. To
watch it on the console, see [the ROS 2 demo](../demos/ros2-ball-observer.md).

## One smooth curve

The racket always moves from its current state to one goal: the hit, or home if there is no swing. A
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

A swing says where the racket faces, but not where its handle points, which makes no difference to
the ball. The path takes the smallest turn from home that gives the right facing, so the handle stays
about where it was.

While the axis of the turn changes, the real angular velocity is not just the velocity of those three
numbers, because the order of rotations matters. A formula corrects this.

## Following changing plans

A new plan arrives with almost every picture. There is always one goal, and one path to it from where
the racket is at that moment:

- With a hit, the goal is the hit. The way home after it is planned at once.
- Without one, the goal is home, half a second away. Hearing "no hit" again does not start that half
  second anew.
- A new hit on the way home is followed at once.

Two rules protect this from bad messages. In the last 0.1 s before a hit, the goal no longer changes,
and no new hit is begun. And a hit less than 0.3 s after the last one must be the same ball, so it is
ignored.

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
flight of the ball. No racket has hit it.

## Not solved: low balls

In four serves the ball is only 13 to 20 cm above the table at the hit, and the racket has to come
from below, where the table is. No home and no waiting changes that. In three of them, the swing goes
up at 2 to 2.6 m/s.

That fast swing comes from the target. These balls arrive with 120 to 140 rad/s of topspin, and
asking for no spin means cancelling it. If the target asks for 100 rad/s of backspin instead, no
racket goes through the table before the hit. But then some swing down, and go through it just after
the hit. Hitting such balls farther back, where they are higher, may be another way out.

Also open: a first plan that arrives just over 0.1 s before the hit is still followed. That can need
more than 100 m/s², which no real arm could do.
