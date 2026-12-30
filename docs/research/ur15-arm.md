# Can a UR15 play these swings?

The ROS 2 controller moves a free racket that has no limits. The next step is an arm that follows the same
path as closely as it can. We use the **UR15** from Universal Robots, because its maker provides everything for our
versions of ROS 2 and Gazebo: the description with masses and limits, the simulation, and a driver for the
real arm with the same kind of interface.

Start the arm at the table, with a ball and two cameras. It still only watches the ball:

```sh
docker compose --profile robot up --build
```

The first build downloads 517 MB and needs about 2.6 GB. The [demo guide](../demos/ros2-ball-observer.md#the-arm-at-the-table)
says what runs where.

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

## One loop with the planner (2026-12-30)

The arm now gets only how fast its racket should move. Everything that knows the arm is on the arm's side:

```text
/hit ──→ racket path planner ── /racket_path ──→ path_follower ──→ MoveIt Servo ──→ joint speeds ──→ UR15
                  ↑                                                                                   │
                  └───────────── /racket_state ←── racket_sensor ←── /joint_states ───────────────────┘
```

- `path_follower` answers every racket state with the velocity that the newest path asks for 6 ms after the measurement,
  because the simulated arm needs that long to obey. A real arm has its own delay. Nothing is corrected here.
- `racket_sensor` finds the racket from the joints.
- The [planner](racket-path.md#one-loop) starts every new path from that racket. This is the only correction.

The planner and the arm ran together on the recorded hits of 21 s of a rally, 11 in all. The racket was
found from the joints with separate formulas and compared with the hit that was asked for:

| Pace | Off at the hit, median | Largest |
|---|---|---|
| As recorded, two runs | 0.2 cm | 0.8 cm |
| Velocities interrupted for 0.15 s, back 0.25 s before the hit, two runs | 1.5 and 2.0 cm | 4.5 cm |
| 1.3 times faster | 1.1 cm | 2.5 cm |
| 1.6 times faster, more than the arm can do | 6.6 cm | 8.3 cm |

At the recorded pace, the racket faced the right way within 0.1 degrees, and its speed was right within 0.03 m/s.

- **One loop is enough at the recorded pace.**
- **It catches up slowly.** Each new path starts from the speed that the racket really has. So after an interruption, and
  near the limits of the joints, some of the error is left at the hit.
- **Nothing notices a swing that is too fast.** Servo slows all joints together and does not report it.
- **If `path_follower` or `racket_sensor` dies in the middle of a swing, the arm stops.** It keeps its last velocity for
  0.1 s and stands still by 0.13 s.
- **That stop needs a running clock.** When one program was frozen instead, the simulation's clock stood still for all of
  ROS while the arm went on moving. It ended fully stretched, and Servo refused to move it out of that pose. Nothing
  brings the arm back from there yet.

All swings come from one recording. Gazebo's joints reach any speed up to their limit at once, so this does not show
that the motors are strong enough. The arm met no table and no ball.

## At the table (2026-12-30)

Table, ball, two cameras and the arm are now in one Gazebo. It runs in one container and the controller in another, joined
only by ROS. The arm waited at home while 19 balls were served in two runs of 40 s. The ball's true path was only
used afterwards, to check the pictures.

| Measured in the controller's container | |
|---|---|
| Simulated time for each second of real time | 0.98 and 0.99 |
| Lost pictures | 0 of 4,499 |
| Age of a picture on arrival, median | 12 to 26 ms |
| Longest silence of the clock | 55 ms |

This was on a Mac with ten cores, while another rally used about a quarter of them. With Gazebo's own pacing, the simulation ran at
only 0.64 of real time, because that never makes up for a late step. So the add-on that serves the ball also keeps time.

**The arm hides the ball.** Of 159 moments with a picture between the bounce and the hit line:

| Who found the ball | Share |
|---|---|
| Both cameras | 49% |
| One camera | 41% |
| Neither | 10% |

Beyond the net, the cameras found 178 of 182 balls. The worst balls are those on the left, where the arm stands.
The cameras have not been moved yet.

**First try to hit.** With `hit_balls:=true`, the arm moved toward a ball and then stopped for good, with the racket 14 cm above the
table. Servo reported an awkward posture. The cause has not been looked into, and no hit has been made.
