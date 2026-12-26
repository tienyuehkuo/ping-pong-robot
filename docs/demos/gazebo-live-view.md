# Watch a Gazebo rally live

Open <http://localhost:8777> after starting a rally:

```sh
docker compose --profile gazebo run --build --rm rally
docker compose stop gazebo-table gazebo-view
```

The page has one view per robot. Each shows only what that robot's controller believes, and
continues from rally to rally. There is no true ball in these views, just as there would be
none with a real robot: when an estimate is wrong, the view is wrong with it.

| Option | What it shows | At start |
|---|---|---|
| Estimated ball position | Where the controller thinks the ball is now | on |
| Estimated ball path | Its latest forecast: faint where passed, bright ahead | on |
| Estimated ball velocity and spin | Solid arrow for velocity, dashed for spin | off |
| Planned racket path, velocity and normal | The racket as commanded and the planned hit; solid arrow for velocity, dashed for the face direction | on |
| Target position | Where it aims the return | on |
| Camera tracking lines | Every direction measured since its last hit; green if the latest estimate used it, blue if not | off |
| Camera pictures | One of the robot's two cameras, live | off |

Colors match the [recorded demo](minimal-rally.md). Some things to know when reading a view:

- One camera cannot tell how far away the ball is. A line ends where the robot's two cameras'
  lines pass closest to each other. Without a matching picture it keeps the last length.
- The estimated ball disappears at the planned hit. The controller then has no estimate until
  it sees the ball coming back.
- The racket is where the controller told it to be. It does not show how well the arm followed.

## How it works

Each controller sends short notes about its own measurements, estimates, target and racket
commands straight to the page's container. They do not pass through the simulator, and
nothing comes back. A missing or stuck page never holds up a controller. The page's container
does the drawing calculations.

Camera pictures are copies of ones the table has already drawn for the robots, sent only
while that option is on. A slow page skips pictures; the robots still receive all of theirs.

The code is in `experiments/gazebo/belief_feed.py`, `demos/controller_minds.py`,
`demos/gazebo_view.py` and `simulation/picture_feed.py`.

## Close the page when measuring

The browser shares the computer with the rally, so watching can slow it down. On an Apple M4
with [TX60 arms](../research/gazebo-arms.md), over the same six serves of up to 6 seconds:

| | Page closed, 2 runs | All options except pictures, 1 run |
|---|---|---|
| Slowest rally | 98% of real speed | 98% |
| Furthest the table fell behind | 169 ms | 268 ms |
| Balls returned | 45 of 56 (80%) | 15 of 21 (71%) |

These are too few balls to tell whether watching changes the return rate. Camera pictures cost
more: in one run with them on, two of six rallies fell to about 90% of real speed. That run
was made before the page was limited to 60 drawings a second.

There is no view of the whole table: a fifth camera would need more drawing, which is already
the slowest part.
