# Ping-Pong Robot

A robot arm that plays table tennis from what its own two cameras see. The controller is meant for a **real robot**. For
now, we test it on a simulated one, **without cheating**: it gets the camera pictures and the arm's joint angles, and
nothing else from the simulation. It never learns where the ball really is. [What counts as cheating](docs/goal.md).

![The robot's control page. Left: what the controller thinks, with the ball's path, the planned hit and return, and the racket. Right: the pictures of its two cameras, with the other arm across the table.](docs/pictures/console.jpg)

Left is what the robot thinks: the ball's path ahead (orange), the planned hit (red) and return (violet), and its racket
(blue). Right is what its two cameras see.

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

**One arm returned 13 of 18 legal serves**, in real time, on 2026-12-31. They start behind the end of the table and
bounce on both halves, as the rules ask. Half of the returns landed within 5 cm of the target. Two came back into the
net and three were missed. This is a small test; a longer one is still to be done.

**It returned 48 of 62 easier balls** the day before. Those started above the table and bounced only on the robot's
half. Half of the returns landed within about 1 cm of the target, and 42 of the 48 within 6 cm. The other 14 balls:

- 10 went wide to the right, out of the arm's reach.
- 3 were so low that the table's end stopped the racket.
- 1 was too low to plan a swing.

**Two arms kept one rally going for 1,025 hits**, on 2026-12-30. It was still going when we stopped it, after 11 minutes
of simulated time. That was one rally at 0.6 times real time, and it started with one of the easier balls.

What does not work yet:

- **Two arms are too slow to simulate.** They run at 0.6 to 0.7 times real time on our computer, so this does not prove
  that they could play in real time.
- **The racket often touches the table**, in 10 of the 18 legal serves. A real arm must not do that.
- **Nothing was tried on real hardware.** The simulated cameras are perfect and their calibration is exact.
  [Where the simulation is kinder than reality](docs/goal.md#where-the-simulation-is-kinder-than-reality).

## Where things are

| Place | What it holds |
|---|---|
| [`ros2/src`](ros2/src) | The controller, its web page, the arm's side, and the launch of the simulated hardware |
| [`simulation`](simulation) | The simulated table, ball and serves, and the scoring |
| [`docs`](docs) | [How to run it](docs/running.md), [the goal](docs/goal.md), [code rules](docs/code.md) and the design notes |
| [`archive`](archive) | The earlier experiments, which this system does not use |
