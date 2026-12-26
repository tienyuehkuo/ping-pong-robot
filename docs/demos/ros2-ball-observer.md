# Watch the ROS 2 ball observers live

The first part of the new controller: each camera has a **ball observer** that turns every
picture into a sight line, a line in space from the camera toward the ball. Gazebo stands in
for the two cameras.

Build, and start the Gazebo table:

```sh
docker compose --profile ros run --rm ros colcon build
docker compose --profile gazebo up --build -d gazebo-table
```

Start the cameras and observers. Serves come one after another until Ctrl-C:

```sh
docker compose --profile ros run --rm ros bash -c "source install/setup.bash && ros2 launch gazebo_cameras watch_ball.launch.py"
```

In a second terminal, watch the lines of camera 1 that found the ball:

```sh
docker compose --profile ros run --rm ros bash -c "source install/setup.bash && ros2 topic echo --filter 'm.status == 1' /camera_1/sight_line"
```

Afterwards, stop the table:

```sh
docker compose stop gazebo-table
```

## Topics

| Topic | Type | Meaning |
|---|---|---|
| `/camera_N/image_raw` | `sensor_msgs/Image` | One `rgb8` picture, stamped when it was taken |
| `/camera_N/sight_line` | `ping_pong_interfaces/SightLine` | The answer to that picture, in the `table` frame |

Every readable picture gets an answer, also when there is no ball, so silence means that
something has stopped. Between serves there are no pictures and so no answers. Up to 30
pictures wait in line if an observer is busy; none is skipped to catch up.

Calibration comes from `ros2/src/gazebo_cameras/config/cameras.yaml`. An observer refuses to
start if any of it is missing.

## What was measured

On an Apple M4, five serves, 450 pictures from both cameras: all 450 were answered, 327 with a
sight line. The true ball path was used only for scoring, after the serves.

| | Median | 95% | Largest |
|---|---|---|---|
| Distance from the line to the true ball centre | 0.34 mm | 1.15 mm | 2.05 mm |
| Time from the camera node to the received line | 11.2 ms | 12.2 ms | 13.1 ms |

Most of the time goes into moving pictures of 0.9 MB between processes: a 64×48 picture took
1.6 ms. A camera node in the same process as its observer should avoid that; this is not built
or measured yet.

These are clean, simulated pictures with a perfect lens and exact calibration. Real cameras
have not been tried.
