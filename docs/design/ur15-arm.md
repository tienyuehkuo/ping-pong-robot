# Can a UR15 play these swings?

At first, the controller moved a free racket that has no limits. Then an arm had to follow the same
path as closely as it can. We use the **UR15** from Universal Robots, because its maker provides everything for our
versions of ROS 2 and Gazebo: the description with masses and limits, the simulation, and a driver for the
real arm with the same kind of interface.

Let the arm return served balls at the table:

```sh
docker compose up --build
```

The first build downloads 517 MB and needs about 2.6 GB. [How to run it](../running.md)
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
only by ROS. The arm waited at home while 19 balls were served in 80 s. The ball's true path was only
used afterwards, to check the pictures.

| Measured in the controller's container | |
|---|---|
| Simulated time for each second of real time | 1.00 |
| Lost pictures | 0 of 4,690 |
| Age of a picture on arrival, median | 12 and 23 ms |
| Longest silence of the clock | 15 ms |

This was on a Mac with ten cores, while another rally used about a quarter of them. With Gazebo's own pacing, the simulation ran at
only 0.64 of real time, because that never makes up for a late step. So the add-on that serves the ball also keeps time.

**The arm hides the ball.** Of 164 moments with a picture between the bounce and the hit line:

| Who found the ball | Share |
|---|---|
| Both cameras | 51% |
| One camera | 39% |
| Neither | 10% |

Beyond the net, the cameras found 381 of 384 balls. The worst balls are those on the left, where the arm stands.
The cameras have not been moved yet.

## Returning single serves (2026-12-30)

The full controller played 62 different serves in two runs, from pictures to joint speeds. The simulation kept up with real
time (0.998 or better). What happened was read from the simulator's own record, which the controller does not get:

| Result | Serves |
|---|---|
| **Returned to the other half** | **48** |
| Wide to the right, out of reach | 10 |
| Low ball, racket stopped by the table's end | 3 |
| Ball too low, so no swing was planned | 1 |

The returns landed 1.1 and 1.3 cm (median of each run) from the target, and 42 of 48 within 6 cm. The worst was 42 cm off.

**How the arm holds the racket matters more than where it stands.** At first, the racket was held at an angle to the
wrist. The elbow then had to be almost straight for balls in the middle, and only 41 of the 62 serves came back. Now
the handle points straight out of the wrist, and the elbow stays more bent. Other places for the arm were compared on
paper, and the best ones in Gazebo:

| Setup | First 31 serves | Other 31 serves |
|---|---|---|
| Racket at an angle to the wrist | 20 | 21 |
| **Handle straight out of the wrist** | **22** | **26** |
| The same, arm at (-1.3, 1.0, 0.3) | 22 | 26 |
| Handle turned, arm at (-1.4, 1.0, 0.5) | 23 | |
| Handle turned, arm on the right, at (-1.2, -1.0, 0.6) | 23 | |

So the arm stayed where it was. On the right side, its elbow hit its own stand. With the elbow held high instead, it was too slow
on paper. The price of the new angle is torque: on paper, a typical rally swing needs 80% of the limit instead of 63%.
A rally with the new angle is [below](#a-rally-of-two-arms-2026-12-30).

**Why it got stuck before.** A ball on the right stretched the elbow completely. In that pose, Servo refuses every
motion, even the way back. Now a joint limit in `servo.yaml` keeps the elbow bent by about 10 degrees. The arm still
misses such balls, but it always came home.

**The racket touched the table's end** in 8 of the 48 returns, before low balls. A real arm would hit the table with
force. This is not solved.

In this test, the racket's bounce and friction are those of the free rackets, and its radius is 8 cm instead of 12.

## A rally of two arms (2026-12-30)

At first, the simulator served every 4 seconds and took the ball away, also in the middle of a rally. Now it waits until
the rally is over.

In the first try after that, the second serve started a rally of at least 150 racket hits in 100 s of simulated time. It
had not ended when this was counted. The rackets hit in turn, and every ball landed on the other half, mostly near the
target in its middle.

- **It is one rally, always from the same serve.** The serve before it, wide to the right, was missed as before. How
  often a serve leads to a long rally was not measured.
- **It settles into an easy pattern.** Both robots aim at the middle of the other half, so each gets nearly the same ball
  every time. Nobody tries to win.
- **It ran at 0.61 times real time**, so the controllers had more time to think than they would have in reality.

## Legal serves (2026-12-31)

All results above are from balls that started in the air over the far half and bounced only on the robot's half. Now
every serve starts behind the far end and bounces on both halves. The controller was not changed: it already predicted
bounces on both halves, and counts only those on its own.

One arm played 18 of these serves in real time:

| Result | Serves |
|---|---|
| **Returned to the other half** | **13** |
| Hit into the net, landed on its own half | 2 |
| Missed | 3 |

All 18 were legal by the simulator's record. The returns landed 5 cm (median) from the target, the worst 26 cm. The
racket or the arm touched the table in 10 of them.

- **This is a small test.** It should have been 62 serves, but was cut short. The first 16 had the same results in two
  runs.
- **The easier balls are not a fair comparison.** They were slower and came at other places and angles.
- **Crosscourt is the hardest kind.** Two of its three serves were missed. They pass on the robot's right, the side it
  reached badly before. Why the other three serves were lost was not looked into.
- **Two arms:** the first legal serve led to a rally of 23 hits.
