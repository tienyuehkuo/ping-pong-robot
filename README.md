# Ping-Pong Robot

A robot arm that plays table tennis from what its own two cameras see. The controller is meant for a **real robot**. For
now, we test it on a simulated one, **without cheating**: it gets the camera pictures and the arm's joint angles, and
nothing else from the simulation. It never learns where the ball really is. [What counts as cheating](docs/goal.md).

![Two robot arms in a rally, in a loop. Left: what one controller thinks, with the ball's path, the planned hit and return, the racket and the target. Right: the pictures of its two cameras, with the other arm across the table.](docs/pictures/rally.gif)

Left is what one robot thinks: the ball's path ahead (orange), the planned hit (red) and return (violet), its racket
(blue) and its target (white). Right is what its two cameras see. The rally is shown at its true speed; simulating it
took about twice as long.

## Try it

You need Docker. The first start downloads 517 MB and builds everything.

```sh
docker compose up --build
```

Then open http://localhost:8778. A UR15 arm returns served balls, about one every 4 seconds. The simulator
serves in place of a human, because the rules ask for two hands: one to throw the ball up and one to hit it.

Two arms, each with its own controller and page (the second is at http://localhost:8779):

```sh
ROBOTS=2 docker compose --profile two-robots up --build
```

[More about running, scoring and testing it](docs/running.md).

## How it works

```mermaid
flowchart LR
    cameras([Two cameras]) -->|pictures| observers
    subgraph controller [Controller, C++]
        observers["Ball observers<br>Where is the ball in the picture?"]
        estimator["Flight estimator<br>How does it fly and spin?"]
        planner["Hit planner<br>Where and how to hit it?"]
        path["Racket path planner<br>How to get there smoothly?"]
        observers -->|sight lines| estimator -->|flight| planner -->|hit| path
    end
    subgraph side [Arm's side]
        follower["Path follower and MoveIt Servo"]
        sensor["Racket sensor"]
    end
    path -->|racket path| follower -->|joint speeds| arm([UR15 arm])
    arm -->|joint angles| sensor -->|where the racket really is| path
```

- Every new picture can change the plan. The racket's path is planned again from where the racket really is.
- The controller does not know which arm it moves. Only the arm's side does.
- The controller and the simulation run in separate containers, joined only by the messages that real cameras and a
  real arm would send.

Each step is a ROS 2 node. The reasoning and tests behind them, in order: [ball physics](docs/design/ball-physics.md),
[fitting a flight](docs/design/flight-fit.md), [noticing hits](docs/design/flight-tracker.md),
[planning a hit](docs/design/hit-planner.md), [moving the racket](docs/design/racket-path.md) and
[the arm](docs/design/ur15-arm.md).

## How well it plays

**One arm returned 131 of 145 legal serves**, at about real time, on 2027-01-01. They start behind the end of the table and
bounce on both halves, as the rules ask. Half of the returns landed within about 2 cm of the target. The other 14 serves
were missed, or went into the net or off the table.

**Harder balls often get past it.** Of 185 random serves and shots, spread evenly over its half and sent back to random
targets, it returned 73. [How this was tested](docs/design/hit-planner.md#why-the-top-of-the-bounce-2027-01-01).

**Two arms kept one rally going for 1,025 hits**, on 2026-12-30. It was still going when we stopped it, after 11 minutes
of simulated time. That was one rally at 0.6 times real time, with an earlier way to choose where to hit, and it started with
an easier ball than today's serves.

What does not work yet:

- **Two arms are too slow to simulate.** They run at 0.6 to 0.7 times real time on our computer, so this does not prove
  that they could play in real time.
- **The racket or arm still touches the table**, in 33 of the 145 legal serves. A real arm must not do that.
- **The arm can lock.** Once in the 185 random balls, it folded so far that it stopped for good.
- **Nothing was tried on real hardware.** The simulated cameras are perfect and their calibration is exact.
  [Where the simulation is kinder than reality](docs/goal.md#where-the-simulation-is-kinder-than-reality).

## Where things are

| Place | What it holds |
|---|---|
| [`ros2/src`](ros2/src) | The controller, its web page, the arm's side, and the launch of the simulated hardware |
| [`simulation`](simulation) | The simulated table, ball and serves, and the scoring |
| [`docs`](docs) | [How to run it](docs/running.md), [the goal](docs/goal.md), [code rules](docs/code.md) and the design notes |
| [`archive`](archive) | The earlier experiments, which this system does not use |

## License

Copyright 2026–2027 Tien-Yueh Kuo (郭典約)

You may read and run this software for **non-commercial purposes**, such as study, research or a hobby. You may not
change it, build on it, pass it on or use it commercially. The [PolyForm Strict License 1.0.0](LICENSE.md) has the exact
terms. For anything else, please ask first.

The [Stäubli TX60 model](archive/src/ping_pong_sim/data/models/staubli_tx60) in the archive is not ours. It keeps its own
[Apache license](archive/src/ping_pong_sim/data/models/staubli_tx60/LICENSE). ROS 2, Gazebo and the other programs
that the Docker build downloads keep their own licenses too.
