# Project rules

The project is the ROS 2 controller in `ros2/`, tested on the simulated table in `simulation/`. Read
[the goal](docs/goal.md) and [readable code](docs/code.md) first.

`archive/` holds the earlier experiments. Use them for ideas, but do not trust their results without checking, and do
not make anything outside depend on them. Whoever changes something in there follows
[its own rules](archive/AGENTS.md).

## No cheating (Joseph, 2026-12-01)

- The controller never gets the simulator's truth, its contacts, trial runs in it, or the results of earlier shots.
  [The full list](docs/goal.md#what-counts-as-cheating).
- The simulator and the controller run in different containers. Only what real hardware would send goes between them:
  pictures, joint measurements, the time and joint speeds. Truth goes only to a results file, never over ROS.
- Scoring may use the truth, but only afterwards and outside the controller.
- Never change the simulated world to suit the controller. Keep the net. There is one table model, the same for every
  shot, and it is never fitted to a result (Joseph, 2026-12-09).

## The controller

- Few nodes, each with one clear job. Controller nodes are C++. Each robot has its own `table` frame: x toward the
  opponent, y left, z up. No node is told which side it plays on.
- The planner ignores the arm's limits and the table. The arm's side follows the plan as closely as physics allows and
  reports where the racket really is. The controller does not know which arm it is.
- The hit planner clears the net by making the flight longer, never by moving the target (Joseph, 2026-12-29).
- Keep every picture that arrives, with the time it was taken. Newer pictures do not replace older ones. Say so in the
  log when the work falls behind (Joseph, 2026-12-12).
- Flight and contact are separate models. Their numbers come from calibration and never change during play.

## Honest results

- Count a return only if the ball lands on the other half. A touch by the racket is not enough.
- Report failures, skipped checks and untested parts. Keep predicted, simulated and measured results apart, and do not
  call the simulator reality.
- Real time counts: say how fast the simulation ran. If it ran slower than real time, a run is no proof of real-time
  play.
- Tests must not depend on how fast the computer is.
- What the console draws must not affect the controller or the physics. Its lines need no text in the pictures.

## The repository

- `README.md` stays about one page. Guides go to `docs/`, reasons and measurements to `docs/design/`. When a command,
  file or result changes, change the docs with it.
- One `Dockerfile` and one `compose.yaml` in the root, only for this system. `docker compose up --build` starts it.
- Generated files go to `results/` or `reports/`, which Git ignores. Do not delete local runs during a cleanup.
- Before a commit, run the [tests](docs/running.md#build-and-test-by-hand). For changes to nodes, launch files or the
  simulated table, also run the arm.
