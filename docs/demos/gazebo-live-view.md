# Watch a Gazebo rally live

Open <http://localhost:8777> after starting a rally:

```sh
docker compose --profile gazebo run --build --rm rally
docker compose stop gazebo-table gazebo-view
```

The page shows one camera of each robot, live, and continues from rally to rally. The robot
with the red racket is first. Add `--duration 10` or `--seeds 951 952` to the first command for
longer rallies or other serves.

## How it works

Gazebo already draws these pictures for the robots. The table hands copies to the page's own
container, which packs them for the browser. The page adds no camera, and nothing it sends
reaches the game. A slow page skips pictures; the robots still receive every one of theirs.
Copies are sent only while a page is open.

The code is in `simulation/picture_feed.py` and `demos/gazebo_view.py`.

## Close the page when measuring

The browser shares the computer with the rally, so watching takes some of the table's spare
time. On an Apple M4 it fell from about 1.0 to 0.8 seconds in each 5-second rally with
[TX60 arms](../research/gazebo-arms.md). Most rallies still kept real time. Over six serves of
up to 6 seconds:

| | Page closed, 2 runs | Page open, 3 runs |
|---|---|---|
| Slowest rally | 98% of real speed | 91% |
| Furthest the table fell behind | 119 ms | 562 ms |
| Balls returned | 42 of 53 (79%) | 64 of 80 (80%) |

There is no view of the whole table: a fifth camera would need more drawing, which is already
the slowest part.
