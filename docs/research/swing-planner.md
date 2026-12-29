# Planning a swing

The swing planner is to decide when, where, at what angle and how fast the racket meets the ball.
Only the first part is built: choosing where to hit. It is a C++ library in
`ros2/src/swing_planner`, not a node yet, so nothing uses it so far.

## Where to hit

The ball is hit where it crosses a fixed line across the table. The planner follows the predicted
path in steps of 0.01 s until the ball is past the line, then halves that step again and again to
find the moment. The answer is the time and the ball's position, velocity and spin, or why there is
no hit:

- it never gets to the line
- it gets there without a bounce on our side
- it bounces on our side a second time before the line
- it is too low at the line

The path ahead does not show whether the ball has already bounced. The estimator knows, as it
follows the flight from its start, and sends the count with every flight. If it wrongly starts a new
flight after a bounce, that count is lost, and the planner sees no hit.

## Where the line is

40 cm before the end of the table, with the ball's middle at least 10 cm above it. This was chosen
to make returning serves work in the demo (2026-12-29). The best line depends on how the ball comes
in. In saved rallies of the earlier controller, this many balls were playable:

| Line | 24 serves | 197 shots of the opponent |
|---|---|---|
| 60 cm before the end | 20 | 26 |
| 40 cm before | 20 | 62 |
| 20 cm before | 18 | 87 |
| At the end | 9 | 133 |
| 20 cm behind | 4 | 134 |

Most serves bounce twice before they get behind the table, and most shots of the opponent have not
bounced yet 40 cm before its end. A rally will need more than one line: 24 and 196 of these balls
were playable somewhere. The 10 cm is an assumption, to leave room for the racket.

## Tested on recorded serves (2026-12-29)

24 serves of the simulated table, seen by the real ball observers. The true ball could be hit in 23
of them; one was too low. The planner, given only the estimated flight, came to the same answer in
all 24. Its hit point compared with where the ball really crossed the line, median and 95%:

| Camera error | 0.2 s before | 0.1 s before |
|---|---|---|
| As recorded | 0.6 and 1.4 cm | 0.6 and 1.2 cm |
| With 2 mrad added | 1.1 and 4.4 cm | 0.7 and 1.3 cm |

One choice takes about 0.006 ms on a laptop. It has not run in the live controller, on a Raspberry
Pi, or with real cameras.
