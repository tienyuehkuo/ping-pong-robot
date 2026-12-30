# Noticing hits and starting new flights

The [flight fit](flight-fit.md) assumes that all its sight lines belong to one flight. The flight
tracker (`ros2/src/flight_estimator`, `flight_tracker.hpp`) decides which lines do. It is plain C++
without ROS, and only sees sight lines.

## How it works

It keeps two lists: the lines of the **current flight**, and **suspects**, which the flight cannot
explain. For each new line:

1. **Does it fit the flight?** Fit again with the line, and see how much the misses grow. An unsure
   flight can bend toward the line, so they grow little; a sure one cannot. Up to 10 usual camera
   errors is fine. The line then joins, and older suspects are dropped as bad lines.
2. **Does the flight still fit its own lines?** If its usual miss is more than 3 camera errors, it
   had a bad start. Its 8 newest lines become suspects.
3. **Otherwise the line becomes a suspect.** Once there are 8, they are fitted by themselves. If one
   flight explains them, it is the new current flight. If not, the oldest is dropped.

With two or more suspects it reports no flight, because the ball was probably hit. It also reports
none while the ball's position is unsure by more than 10 cm. The start needs
no rule of its own: without a flight, every line is a suspect.

## Results (2026-12-29)

True paths were only used for scoring. A flight counts as known when the ball's position is right
within 10 cm and its velocity within 1 m/s. Times are after the hit, median / 95 of 100. The camera
error was set to 0.001 radians, and to 0.002 in the last row.

| Hits | Found | Old flight still reported | New flight known |
|---|---|---|---|
| Own, recorded with the ROS 2 observers | 8 of 8 | 0.03 / 0.04 s | 0.17 / 0.20 s |
| Opponent's, recorded with the observers | 8 of 8 | 0.00 / 0.01 s | 0.12 / 0.14 s |
| Own, in 24 saved Gazebo rallies | 212 of 212 | 0.00 / 0.01 s | 0.12 / 0.15 s |
| Opponent's, in the same rallies | 211 of 212 | 0.02 / 0.14 s | 0.15 / 0.27 s |
| Opponent's, same rallies, 2 mrad camera error | 211 of 212 | 0.05 / 0.23 s | 0.18 / 0.36 s |

- **No false hits on the 24 saved serves**, also not at their bounces, nor with all serves in one
  stream with pauses in between.
- **Ten needless new flights in the 24 rallies**, seen from both sides. Seven came just after a
  bounce, where Gazebo differs a little from our model. The tracker then only starts over.
- **The one hit not found** went into the net 0.31 s later, before the new flight was good enough.
- **Bad lines:** with 3 of 100 lines made wrong by about 4 degrees, it still found all but one of the
  424 hits. For the slowest 5 of 100, the new flight came up to 0.08 s later.
- **The opponent's hits are harder.** They are far away, mostly along the line of sight, and often
  soon after a bounce. The first picture after them usually misses by 8 camera errors, the second
  by 23. Our own hits miss by 100.
- **Our own hits take longer than they should.** The arm or racket often hides the ball from one
  camera for 0.1 to 0.2 s, so it takes longer to collect 8 lines.
- **Time:** about 0.5 ms for each line, 4 ms at most, on an Apple M4 running eight tests at once.

### With only one camera

One camera sees the direction to the ball well, but its distance only through the way the ball falls
and slows down. On the 24 serves with 2 mrad camera error, 8 lines of one camera gave a position
that was off by 23 cm (median) and 1.1 m at most. With both cameras it was 2 and 5 cm. The lines fit
well in both cases, so only the fit's own uncertainty shows the difference: 35 cm or more against 2.4
cm or less.

That is why there is a limit of 10 cm. In the rallies with one camera and 2 mrad error, it held back
2,812 of 5,037 reports. With both cameras it held back 14 of 13,399, and no hit was found later. The
uncertainty trusts that the lines belong together, so with one camera, a report soon after a hit can
still be far off.

### How the limits were chosen

By trying others on the same rallies. A largest miss of 7 or 10 works about equally well; 15 and 20
notice hits later. Saying "not known" from two suspects instead of three gives a third to a half
fewer wrong reports. Six lines instead of eight are 0.03 s faster, but give more needless flights.

### How the hits were tested

- **Recorded hits:** 16 serves, each hit once, with the TX60 arms in view. The swings were planned from
  the true path of the same serve. That is only a way to make hits happen; the tracker did not see it.
- **Saved rallies:** true Gazebo paths from the earlier rally test, with lines made up from them. They
  do not show the arms hiding the ball.

## Limits

- The limits were chosen and tested on the same rallies. The recorded hits were only used to test.
- A hit that hardly changes the ball's path, such as brushing the net, can go unnoticed.
- For up to a few pictures after a hit, the old flight is still reported.
- Real cameras and a Raspberry Pi were not tried.
