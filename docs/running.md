# Run it

Everything runs in Docker. A simulated UR15 returns served balls, about one every 4 seconds, if it can reach them:

```sh
docker compose up --build
```

The first start downloads 517 MB for the arm, makes an image of about 2.6 GB and builds the controller. Then the
[console](#the-console) is at http://localhost:8778. Ctrl-C stops everything.

There are two containers, split as they would be with real hardware:

| Container | What it runs | What it sends |
|---|---|---|
| `hardware` | One Gazebo with table, ball, two cameras and the arm, and `arm_cable` | Pictures, joints and the time |
| `robot` | The controller, the arm's side and the console | Joint speeds |

- `path_follower` sends the velocity that the newest path asks for, MoveIt Servo turns it into joint speeds, and
  `racket_sensor` reports the racket on `/racket_state`. If the velocities stop for 0.1 s, Servo stops the arm. The
  settings are in `ros2/src/ur15_arm/config`.
- To let the arm only watch, add `hit_balls:=false` after `robot.launch.py` in `compose.yaml`.

## Score the serves

What the ball really did is never sent to the controller. `hardware` writes it to `results/ball_at_table.jsonl`, which
`robot` cannot open. Score the newest run, also while it is still going on:

```sh
docker compose run --rm hardware python3 -m simulated_table.score_serves /results/ball_at_table.jsonl
```

It says for every serve whether the racket hit the ball, where the ball then landed, and whether the racket or the
arm touched the table, and it counts the results at the end. A serve that does not bounce once on each half is a
*fault*. A serve is *returned* if the racket hits it between its
first and second bounce on its half, and it next lands on the other half. Going over by way of the net counts too. With two robots,
it also says how many hits each rally had.

The touches come from Gazebo's own contact reports on the ball and the table. The sensors slow the simulator by
about 10%. [What was measured](design/ur15-arm.md#returning-single-serves-2026-12-30).

## The serves

A robot with one arm cannot serve by the rules, which ask for one hand to throw the ball up and one to hit it. So the
simulator serves in place of a human, in `simulation/simulated_table/serves.py`. Each ball starts behind the far end,
bounces on the server's half, crosses the net and bounces on the robot's half. There are six kinds: down the line, to
the middle, crosscourt, with topspin, with backspin and with sidespin. They vary at random, but are the same in every
run. The controller is not told what comes, or when.

- They start from one corner, because the other robot's arm and racket are behind the rest of the end.
- Nobody is seen throwing or hitting the ball. It waits in the air for a second and then leaves.
- They are friendly: long enough to reach the robot after one bounce, and with little spin compared with a good player.

## Two robots

A second UR15 can stand at the other end, with its own two cameras and its own controller:

```sh
ROBOTS=2 docker compose --profile two-robots up --build
```

`robot_2` starts once `robot` is built and running. Its page is at http://localhost:8779. Both run the same program
with the same settings, and neither is told its side: in both table frames, x points toward the opponent. Stop them
with Ctrl-C.

Both arms are in one Gazebo, whose ROS side is a single network. There, each arm has its own namespace. A small
program in `hardware`, `arm_cable`, connects each arm to its own robot's network, like the cable of a real arm. So
`robot` (network 1) and `robot_2` (network 2) each find one arm, two cameras and the time, and nothing of the other.

- All serves go to `robot`. The next one comes only when the rally is over: when the ball falls below the table, bounces
  twice on one half, lands on the half of whoever hit it, or touches nothing new for 3 s.
- A rally is written to the results file only when it is over. If you stop the simulation before that, its record is lost.
- The score counts the hits of a rally, but does not tell the two rackets apart.
- Two arms are too much for real time on the computer used here (Apple M4, 10 CPUs): the simulation runs at 0.6 to 0.7
  times real time, mostly because the processor draws four cameras. The controllers follow the simulated time, so they
  get more time to think than with real hardware. Do not take two-arm results as proof of real-time play.

## Aim somewhere else

A robot returns balls to the middle of the other half until it gets another target. Click the other half in
the [console](#the-console)'s 3D view to aim there, and set the flight time and the spin with the sliders above it.
The filled white mark is where the robot aims. An empty one is a new target that still waits.

A program can send a target on `/target`. While `robot` is running, let it aim for its opponent's right corner:

```sh
docker compose exec robot bash -c "source install/setup.bash && ros2 topic pub --once -w 1 --keep-alive 3 /target ping_pong_interfaces/msg/Target '{x: 1.0, y: 0.4, flight_time_s: 0.5}'"
```

- The place is in the robot's own table frame: x toward the opponent, from 0 to 1.37 m, and y to the left, up to
  0.76 m to each side. A target off the opponent's half is refused, and the log says why.
- `flight_time_s` is needed, and at most 1 s. Longer means higher. `spin` can be added, and is only a wish.
- A new target waits while a hit is planned, because the arm may be swinging already. It counts from the next ball on.
- Without `--keep-alive 3`, the command ends before its message has left.
- With two robots, each has its own `/target`. Use `robot_2` in the command for the other one.

## Build and test by hand

```sh
docker compose run --rm shell
```

This opens a shell in the folder `/ros2`, which is `ros2/` here. In it:

```sh
colcon build && colcon test && colcon test-result --verbose
```

The simulated table has its own tests. In the same shell:

```sh
python3 -m pytest -p no:cacheprovider /simulation/tests
```

While a robot is running, look at its messages from inside its container, for example at the sight lines of camera 1
that found the ball:

```sh
docker compose exec robot bash -c "source install/setup.bash && ros2 topic echo --filter 'm.camera == \"camera_1\" and m.status == 1' /sight_lines ping_pong_interfaces/msg/SightLine"
```

## Topics

| Topic | Type | Meaning |
|---|---|---|
| `/camera_N/image_raw` | `sensor_msgs/Image` | One `rgb8` picture, stamped when it was taken |
| `/sight_lines` | `ping_pong_interfaces/SightLine` | The answer to each picture of any camera, in the `table` frame, with the camera's name |
| `/flight` | `ping_pong_interfaces/Flight` | What the ball is doing and where it will go, or that this is not known |
| `/hit` | `ping_pong_interfaces/Hit` | When, where, at what angle and how fast the racket should hit the ball, and where it then goes, or why there is no hit |
| `/target` | `ping_pong_interfaces/Target` | Where returned balls should land, after how long and with which spin. The console sends it |
| `/aim` | `ping_pong_interfaces/Target` | The target that the planner uses now. New listeners get it at once |
| `/racket_path` | `trajectory_msgs/MultiDOFJointTrajectory` | Where the racket should be from now until it is home, sent when the goal or the racket's state is updated |
| `/racket_state` | `ping_pong_interfaces/RacketState` | Where the racket really is and how it moves. The arm sends it for every measurement |

A flight describes the ball at the time of its newest sight line, which is its stamp, and not at the
time of sending. Its path has a point every 0.01 s from then on, so a receiver can look up any later
moment.

A racket path has a point at least every 0.01 s, with place, orientation and both velocities. At home,
the racket's axes are those of the table: x points out of the side that hits the ball, and the handle
lies along y. The stamp is the time of the first point. It lies 0.01 s ahead, and until then the older
path still holds. At that moment both agree, so whoever moves the racket can change over without a
jump. Whoever starts listening later still gets the newest path.

Every readable picture gets an answer, also when there is no ball, so silence means that
something has stopped.

If an observer is busy or frozen, pictures wait in line, and none is skipped to catch up. When
its answers are more than 0.2 s late it says so in the log. Waiting pictures cost memory, about
28 MB per camera for each second, so an observer that is always too slow is a fault to fix. In
a test that froze the observer for 3 seconds, all 90 waiting pictures were answered afterwards,
in order.

Calibration comes from `ros2/src/controller/config/cameras.yaml`: each camera's lens, pose and
picture delay, and the ball's color in its pictures. An observer refuses to start if any of it is
missing or impossible.

The color is four limits under `ball`. They depend on the ball, the light and the camera, so a real
camera needs its own. The ones in the file were chosen for Gazebo's pictures. There is no
calibration that measures them yet. To change them, edit the file and start the robot again.

The estimator answers every sight line that found the ball. The planner answers every flight; if it
ever falls behind, it takes only the newest one. Their settings are in `ros2/src/controller/config`,
and they refuse to start without them:

- `physics.yaml`: two numbers for the air and two for the table, measured in earlier experiments with this table.
  Both nodes read this one file, so they cannot disagree.
- `flight_estimator.yaml`: the usual camera error and the floor's height.
- `hit_planner.yaml`: the racket's rubber, the lowest height for a hit, the clearance over the net, and the target
  until one arrives on `/target`.
- `racket_path_planner.yaml`: the racket's home, and how far ahead a new path starts.

How they work: [planning a hit](design/hit-planner.md),
[moving the racket](design/racket-path.md), [flight fit](design/flight-fit.md) and
[flight tracker](design/flight-tracker.md).

## The console

The console shows the newest picture of each camera and what its observer last answered: ball
found, not found or ambiguous. Every sight line shown appears twice in its camera's color: as a
line in the 3D view, and as a circle where the ball was in the picture.

- Both fade with age. Answers come a moment after their picture, so the newest circle can
  trail the ball slightly.
- The orange dot and curve in the 3D view are the estimator's: the ball, and its path ahead,
  through bounces, down to the floor. The green arrow is its velocity, 10 cm long for each metre
  per second. The pink arrow is its spin, along the axis it turns around, 5 cm long for each 10
  radians per second: with the right thumb along the arrow, the fingers curl the way the ball
  turns. Each has a switch, except the dot. All disappear while the flight is not known. When the
  cameras see no ball, the last ones stay, like the old lines, until a new sight line comes.
- The red rectangle is the racket at the planned moment of the hit, tilted as planned, with two edges
  level. Its arrow is its velocity, as long as the ball's would be. The violet curve is where the ball should go from there, and the ring is
  where it should land. Each has a switch. They change with every new plan, and disappear when there
  is no hit planned, also once the ball is past the top of its bounce.
- The blue rectangle is where the arm measured its racket last, from `/racket_state`. The blue curve
  is the plan: the way the racket still has to go to the hit and back home, from `/racket_path`. When
  the arm keeps up, the rectangle stays on the curve. One switch hides both. The tabletop hides the parts below it: there, the racket
  would go through the table. Both appear with the first news after the page is opened.
- The slider sets how many sight lines are shown per camera at most, from 0 to 100. Answers
  without a sight line do not count. Old ones stay until newer ones replace them.
- **Clear** forgets all of them, the flight, the plan, the racket and its path.
- A click on the other half of the table sets the [target](#aim-somewhere-else). The sliders for it follow the target
  that the planner uses. **Clear** does not change it.
- In the 3D view, drag to turn, scroll to zoom and double-click beside the other half to reset. Each line starts at
  its camera's dot and never ends. Seen from behind, endless lines shrink to a vanishing point,
  like railway tracks, so they can seem to stop. The tabletop hides what is below it.
- One camera cannot tell how far away the ball is. It is where lines of both cameras from the
  same moment cross. The estimator works out more: one flight that passes close to all of them.
- If the picture moves but no circles or answers appear, the camera works and its observer
  does not.

The console is made never to hold up the controller:

- It runs in its own process. It only listens, except that it sends the target you choose.
- It takes the newest picture and skips the rest if it is slow. It asks for the last 100
  answers. Nothing lost is sent again for it, so a frozen console does not make the cameras or
  observers hold on to anything.
- It receives pictures only while a page is open.

It has no password. Compose opens it only to this computer (`127.0.0.1`). Whoever can open it can
change the target.

## Shared memory

The ROS image sets `FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA`, which passes pictures between
processes through shared memory. Every process must have the same setting, on a real robot too.
Measured with test pictures from two cameras, 30 per second each:

| | Usual mode | Shared memory |
|---|---|---|
| Pictures that reached the console | 41-48% | all |
| Median time from sending a picture to its sight line | 11-12 ms | 1-3 ms |

With live Gazebo pictures, counted from the moment the picture shows, the median went from 18 ms
to 10 ms. That includes the time Gazebo needs to draw the picture.

In this mode, ROS tools need up to 3 seconds to find the topics, so an immediate
`ros2 topic list` may show nothing.

## What was measured

Most of this was measured before the arm, with rackets that floated and followed every path exactly. For the arm, see
[can a UR15 play these swings?](design/ur15-arm.md)

On an Apple M4, five serves, 450 pictures from both cameras: all 450 were answered, 327 with a
sight line. The true ball path was used only for scoring, after the serves.

| | Median | 95% | Largest |
|---|---|---|---|
| Distance from the line to the true ball centre | 0.34 mm | 1.15 mm | 2.05 mm |
| Time from the camera node to the received line | 11.2 ms | 12.2 ms | 13.1 ms |

These times are from the usual mode; see above for shared memory.

The flight estimator, live for 28 seconds of serves with shared memory: all 449 sight lines were
answered, 407 with a known flight. The others are mostly the first seven lines of each serve. Counted
from the moment the picture shows, the flight arrived after 10.6 ms (median) and 14.1 ms at most.
The sight line alone took 10.3 ms.

The hit planner, live for 45 seconds with a second demo running on the same computer: all 11 serves
got a planned hit, the first one 0.36 to 0.78 s before the hit. Counted from the moment the picture shows,
the plan arrived after 10.9 ms (median) and 17.3 ms at most. How plans settle is in
[planning a hit](design/hit-planner.md).

The racket path planner, live for 40 seconds of serves on 2026-12-30: all 324 paths arrived before they
started, by 6 ms or more. Each began where the one before was at that moment, to within 0.5 mm, which
is about what reading between two points in a straight line costs. All 10 paths went exactly through the
last plan they could still follow. Later plans, which came less than 0.1 s before the hit, moved the
place of the hit by 0.1 to 1.3 cm.

A floating racket without limits followed these paths for 47 serves: 45 balls were hit, and all 45 landed on the other
half. In 10 of them the racket had to pass through the table, which no real racket can. See
[the first hits](design/racket-path.md#the-first-hits-in-gazebo-2026-12-30).

Two controllers with such rackets against each other, 12 games of 10 s: in 11, the ball was still in play at the end, after 13
or 14 returns. In the other, the serve was not hit. Most of these hits are **not possible for a real racket**
either; see [the first rallies](design/racket-path.md#the-first-rallies-2026-12-30).

These are clean, simulated pictures with a perfect lens and exact calibration. Real cameras
have not been tried, and neither has the ball's color in real light.
