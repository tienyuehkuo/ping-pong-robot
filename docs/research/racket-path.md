# Moving the racket to the ball

The [swing planner](swing-planner.md) says where the racket must be at the hit, how it must face and
how fast it must move. The racket path is the way there. So far only its formulas are built, as plain
C++ in `ros2/src/racket_path`. No node uses them yet, and no racket moves.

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

## It swings back first

The curve does not know what is in the way, and it never waits. If the way is shorter than 0.4 times
the speed at the hit times the time, it goes back first to gain room. The more time there is, the
gentler the motion, and the farther back it goes.

A first try with the swings for 23 recorded serves (2026-12-29), from rest 23 cm behind the table's
end and 25 cm above it. This place was only a guess:

| Time until the hit | Top acceleration, median and largest | Dips below start and hit by up to |
|---|---|---|
| 0.36 s | 25 and 37 m/s² | 17 cm |
| 0.5 s | 12 and 24 m/s² | 25 cm |
| 0.78 s | 7 and 14 m/s² | 39 cm |

These are the shortest and longest times seen live, and one between. Such a dip can take the racket
through the table. Where home should be, and whether the racket has to wait before it swings, is still
to be found out.

In all these cases, the racket was already within 0.05 m/s of its speed and 0.01° of its facing 10 ms
before the hit.
