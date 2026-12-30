# Can a UR15 play these swings?

The ROS 2 controller moves a free racket that has no limits. The next step is an arm that follows the same
path as closely as it can. We use the **UR15** from Universal Robots, because its maker provides everything for our
versions of ROS 2 and Gazebo: the description with masses and limits, the simulation, and a driver for the
real arm with the same kind of interface.

Start the arm alone, without table or ball:

```sh
docker compose --profile arm run --build --rm arm
```

The first build downloads 517 MB and needs about 2.6 GB. The arm holds a racket and moves it along `/racket_path`.
There is no window.

## On paper (2026-12-30)

The racket paths of recorded rallies and serves were turned into joint angles, and compared with the maker's
limits for speed and torque. The arm's place and the way it holds the racket were searched for.

| Swings it can follow | UR15 | UR5e |
|---|---|---|
| Rally, 66 | 66 | 0 |
| Serves, 47 | 34 | 0 |

The two rows use different places for the arm. In the rally, a typical swing needs 74% of the UR15's joint speed and
73% of its torque. The UR5e is strong enough, but too slow. Of the 13 serves that the UR15 misses, about 9 cannot be
reached with one arm posture and a fixed angle of the handle. The others ask for too much.

Not included: collisions with the table or the arm itself, friction, and the inertia of the motors. The racket and
its holder were assumed to weigh 300 g. The best places were beside the end of the table, with the base 60 cm above it.

## Sending joint angles (2026-12-30)

10.5 s of a recorded rally with 6 hits were sent to the simulated arm as one motion. The arm stood on a 1.4 m stand
and held nothing.

| Racket at the hits | Place | Facing | Speed |
|---|---|---|---|
| As it comes | 3.1 to 4.2 cm off | at most 0.1 degrees off | at most 0.14 m/s off |
| Allowing for 18 ms of lag | at most 0.2 cm off | at most 0.1 degrees off | at most 0.09 m/s off |

So the error is almost all **one steady delay of 18 ms**, and sending the motion that much earlier would remove it.
The delay is not a property of the UR15: it follows from the gain of 0.1 with which this simulation follows
positions. A real arm has its own delay, which must be measured.

**When it cannot keep up.** The same motion 1.6 times faster asks for up to 135% of a joint's speed. The simulated
joints stop at exactly 100%, fall behind, and catch up later. Nothing reports an error, because no joint strays more than
the allowed 0.2 rad. The racket is then up to 4.3 cm off at a hit, even after allowing for the delay. So whoever
sends the motion has to notice this itself.

The standard controller refuses a whole motion that does not end at rest.

## Sending the racket's velocity (2026-12-30)

The other way is to send only how fast the racket should move. Everything that knows the arm is then on the arm's side:

```text
our side     /racket_path ──→ path_follower ──→ velocity ──→ MoveIt Servo ──→ joint speeds ──→ UR15    arm's side
                                    ↑                                                            │
                                    └── /racket_state ←── racket_sensor ←── /joint_states ───────┘
```

`path_follower` answers every racket state with

`velocity = the path's velocity when the arm gets to it + correction × (wanted place - measured place)`

Both places belong to the moment of the measurement. Turning works in the same way.

21 s of a recorded rally with 11 hits were replayed: the 287 path messages at their original times, so the path often
changed in the middle of a swing. For the table, the racket was found from the joints with separate formulas.

| Racket at the 11 hits | Place | Facing | Speed | Late |
|---|---|---|---|---|
| Delay not corrected | 0.3 to 0.9 cm off | at most 0.2 degrees off | at most 0.10 m/s off | 1 to 3 ms |
| **Delay of 6 ms corrected** | 0.1 to 0.3 cm off | at most 0.1 degrees off | at most 0.03 m/s off | at most 0.5 ms |
| Delay corrected, but not the place | 2 to 13 cm off, and growing | at most 3 degrees off | at most 0.04 m/s off | up to 5 ms early |
| 1.6 times faster | 0.3 to 7 cm off | at most 1.2 degrees off | at most 0.43 m/s off | 1 to 13 ms |

- **Servo is fast enough.** At the recorded pace, it never slowed the arm down. The joints reached 88% of their speed.
- **The delay is shorter than with joint angles**, because Gazebo applies joint speeds at once. It measured 5.5 to 7 ms in
  different runs. A real arm has its own delay.
- **The correction is needed.** Without it, small errors add up.
- **Beyond the limits, the racket comes late.** Servo then slows all joints together, and its status does not say so.
- **If one of our two nodes dies in the middle of a swing, the arm stops.** It keeps its last velocity for 0.1 s and
  stands still by 0.13 s.

Each row is one run, and the swings come from one recording. Gazebo's joints reach any speed up to their limit at once,
so this does not show that the motors are strong enough. The arm met no table and no ball.
