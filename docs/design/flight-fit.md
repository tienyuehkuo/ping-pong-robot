# Fitting a flight to sight lines

`ros2/src/flight_estimator` works out the ball's position, velocity and spin from the sight lines of
both cameras. It is only the solver, in plain C++ without ROS. It assumes that all lines it gets
belong to one flight. The [flight tracker](flight-tracker.md) decides which lines do.

## How it works

- **Unknowns:** nine numbers, the ball's position, velocity and spin at the time of the first line.
  The [ball physics](ball-physics.md) turns them into a path, through a table bounce if there is one.
- **Misses** (`misses.hpp`): the direction from the camera to the predicted ball, less the direction
  in which the camera saw it, counted in usual camera errors. Three more misses pull the spin gently
  toward zero, for as long as the lines cannot tell.
- **First guess** (`flight_fit.cpp`): with gravity alone, the first ten lines give position and
  velocity directly. If there is an earlier answer for the same flight, it starts from that instead.
  The guess knows no air, so just before a bounce it sometimes left the fit stuck.
- **Gauss-Newton:** five rounds. Each nudges the nine numbers one at a time, sees how every miss
  responds, and solves nine equations for the best change. If a change makes the misses worse, it
  tries smaller ones.
- **Answer:** the ball, how sure each number is, and the usual size of a miss. Around 1 or less is a
  good fit. A much larger one means that no single flight explains the lines. There is no answer if the
  lines cannot determine a flight, such as when they are all the same.

## Compared with Gazebo (2026-12-27)

24 serves that nobody hit back, seen by two simulated cameras with 30 pictures per second each. The
lines came from the ROS 2 ball observers. The true path was kept apart and only used for scoring.
The physics numbers are the same as in the ball physics comparison and were not fitted to these
serves. The camera error was set to 0.001 radians.

The last column says how well the fit predicts where the ball ends up: 13 cm behind the table's end
or just before a second contact, about 1.0 second after the serve.

| Lines used | Position now, median / largest | Error in spin, median | Position at the end, median / largest |
|---|---|---|---|
| First 0.15 s (8 lines) | 1.4 / 3.5 mm | 22 rad/s | 65 / 299 mm |
| First 0.3 s (18 lines) | 0.6 / 1.8 mm | 8 rad/s | 40 / 112 mm |
| All before the bounce (28 lines) | 0.4 / 1.2 mm | 9 rad/s | 40 / 99 mm |
| Until 0.05 s after it | 1.5 / 5.9 mm | 1 rad/s | 18 / 65 mm |
| Until 0.1 s after it | 1.4 / 6.3 mm | 1 rad/s | 13 / 50 mm |
| Until 0.2 s after it | 2.9 / 4.4 mm | 1 rad/s | 8 / 22 mm |

- **Fitting through the bounce is better than starting again after it.** With 0.1 s of lines after
  the bounce, starting again predicts the end to 47 mm instead of 13 mm, and finds nothing in 4 of
  24 serves. After 0.2 s both are equally good. The bounce also shows the spin.
- **There is a small price.** Gazebo's bounce is not exactly the model's, so the position right after
  it is off by 1 to 3 mm instead of 0.4 mm.
- **Three rounds already give the same answers as twenty**, so five leave some margin.
- **Time:** at most 0.9 ms for 60 lines on an Apple M4. A Raspberry Pi was not tried.

### With worse cameras

Gazebo's cameras are very good: the lines are usually off by 0.2 milliradians, a tenth of a pixel.
The same serves with a random error of 2 milliradians added, about one pixel:

| Lines used | Position now, median / largest | Position at the end, median / largest |
|---|---|---|
| First 0.3 s | 8 / 25 mm | 89 / 310 mm |
| All before the bounce | 7 / 13 mm | 144 / 415 mm |
| Until 0.1 s after it | 6 / 12 mm | 39 / 315 mm |
| Until 0.2 s after it | 5 / 8 mm | 16 / 31 mm |

So the accuracy of the real cameras decides how early the robot can know where to hit.

## Limits

- Only served balls were tried, not balls returned by an opponent, which can be faster.
- Three late lines of camera 1 were off by 5 to 8 milliradians, with the ball 1.0 to 1.4 m away.
  They pass close by the waiting racket, which probably covered a part of the ball. The solver itself has no protection against single bad lines.
- The simulated air has the same formula as the model.
