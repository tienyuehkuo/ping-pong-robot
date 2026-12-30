# Can Gazebo run the table in real time?

Before connecting the controller to Gazebo, this test checks whether Gazebo and its
cameras keep up with a real clock. If the simulator slows down, the controller secretly
gets more time to think, so a slow simulator would make any "real-time" result false.

```sh
docker compose --profile gazebo run --build --rm gazebo
```

The optional image has Ubuntu 26.04 and Gazebo Jetty (about 460 MB to download, 2.8 GB
on disk). `docker compose up` does not build or start it.

The scene matches the MuJoCo rally: table, net, ball, two still rackets, and the same four
cameras at 30 pictures per second. There is no controller, swing, arm or air force, and the
bounce settings are placeholders.

## Results (2026-12-26)

Docker on an Apple M4 with 10 CPUs and no graphics card, so the processor draws every
picture. Physics runs in steps of 0.5 ms. Speed 100% means one simulated second takes one
real second.

| Setting, nothing else running | Speed | CPUs used | Picture delay, median / 99% |
|---|---|---|---|
| Shadows and edge smoothing | 67% | 5.5 | keeps growing |
| Neither | 87% | 2.0 | keeps growing |
| Neither, 3 drawing threads | 100% | 1.5 | 14 / 18 ms |
| Same, 480 x 360 pictures | 100% | 1.1 | 10 / 13 ms |
| Same, one robot's two cameras | 100% | 0.9 | 9 / 10 ms |
| No cameras | 100% | 0.5 | none |

The cameras are the limit, not the physics. Letting the drawing use every CPU is slower
than three threads.

With the real-time replay (see [real-time replay](real-time-replay.md)) running beside
it, so that controllers compete for the same computer:

| Setting | Speed | Picture delay, median / 99% | Commands on time |
|---|---|---|---|
| One robot: two cameras, one controller | 99.96% | 14 / 23 ms | 37 of 38 |
| Two robots, 480 x 360 pictures | 99.6% | 31–33 / 61 ms | 92 of 98 (both rows together) |
| Two robots, 640 x 480 pictures | 99.3–99.6% | 34–57 / 75–106 ms | see above |

**One robot runs in real time here. Two robots fall slightly behind**, by 4 to 7 ms every
second, and the pictures arrive later and later. Two robots need a computer with a graphics
card, simpler pictures, or fewer other programs.

These are short measurements on one computer. The controllers here replayed recorded
pictures; they were not connected to Gazebo.
