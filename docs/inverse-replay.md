> Current scope: **pure flight only**. Collisions are disabled in the inverse
> solver default, visual replay and randomized audit. Any older geometry/contact
> discussion below concerns a legacy opt-in path, not the current task.

# All-objective inverse-shot replay

The default viewer now requests **all six objectives**: airborne 3D ball-center
position, speed, velocity direction, spin rate, oriented spin direction, and
elapsed arrival time. Target values are sampled independently, not obtained by
running a known successful launch backward. They generally conflict: a close
position hit is no longer evidence of satisfying the whole request.

## Run

With dependencies and CPU OSMesa installed:

    MUJOCO_GL=osmesa python -m ping_pong_sim.demos.inverse_replay --port 8080 --seed 7

Open http://localhost:8080. With Docker:

    docker build -f docker/Dockerfile -t ping-pong-demo .
    docker run --rm -p 127.0.0.1:8080:8080 --entrypoint python ping-pong-demo \
      -m ping_pong_sim.demos.inverse_replay --host 0.0.0.0 --port 8080 --seed 7

Docker itself remains unverified on this development host (Docker absent).

## Search latency and budget

The demo and generic solver now default to a **20 ms cooperative wall budget**
and **32 objective evaluations maximum**, whichever stops the search first.
Use --search-budget-ms 5 (or another positive finite value) to change the demo
wall budget. It reaches the spawned worker; it is not just a display setting.
Search includes finer pure-flight numerical replay during evaluations, not
collision or geometry checks. MuJoCo contacts are disabled in inverse mode;
table/net/floor graphics are visual context only.

The viewer separates actual search elapsed time, configured budget, evaluation
count, deadline overrun, physics/render time, and total worker preparation time.
Preparation additionally includes world initialization; worker startup, queueing
and transport are outside that worker-side measurement. A pause before playback
therefore does not measure solver time alone.

**This is not a hard real-time deadline.** The Python solver checks its budget
between evaluations; one in-progress rollout/replay can exceed it, and OS
scheduling can add latency. Overrun is reported, not hidden or clamped. Tight
budgets trade solution quality for speed and may return no verified candidate.
The API does not label a best-effort result as an exact successful shot. A native
optimized/interruptible search is still needed before making a hard-deadline
controller claim. In a ten-seed development-host check, the 20 ms target took
20.18–32.17 ms and 2–3 evaluations, returning a verified best-effort candidate
in all ten cases. Those are observed timings, including overruns—not a bound
or evidence that those candidates met the requested objectives.

## Compare priorities fairly

Preset buttons solve **the same launch position and same six target values**
with different scales. Launch New Ball changes the seed/problem; changing the
preset does not. Replay solution restarts the current clip immediately without
re-solving. Camera changes re-solve and re-render the same seeded problem; under
a time budget, their local-search result can differ slightly, so this is not a
promise of an identical launch viewed from another camera.
Because search is budgeted/local, there is no guarantee of finding a global
optimum or monotonically improving every favored objective on every problem.

Scales, in order position / speed / velocity direction / spin rate / spin
direction / arrival time:

- Balanced: 3 cm / 0.8 m/s / 12 degrees / 25 rad/s / 15 degrees / 35 ms.
- Position first: 0.8 cm / 2 m/s / 30 degrees / 60 rad/s / 40 degrees / 60 ms.
- Velocity first: 12 cm / 0.2 m/s / 3 degrees / 60 rad/s / 40 degrees / 60 ms.
- Spin first: 12 cm / 2 m/s / 30 degrees / 5 rad/s / 3 degrees / 60 ms.
- Time first: 12 cm / 2 m/s / 30 degrees / 60 rad/s / 40 degrees / 5 ms.

The optimizer minimizes sum((error/scale)^2). There are **no extra weights**.
Scales are tradeoff preferences, not success tolerances or measured statistical
uncertainties. This all-objective demo intentionally reports best_effort unless
explicit acceptance tolerances exist; a small combined score is not success.
The old position/time-only experiment is available explicitly:

    MUJOCO_GL=osmesa python -m ping_pong_sim.demos.inverse_replay --objectives position_time

That legacy mode retains its slower live stepping and 0.25x default playback.

## What is visualized

- Green crosshair/sphere: target position; orange: real ball and actual path.
- Blue arrow: desired arrival velocity. Cyan: actual velocity (current during
  flight, frozen at actual arrival afterward).
- Pink arrow: desired arrival angular velocity. Purple: actual angular velocity,
  using the same current/arrival convention. Axes are oriented: reversing them
  reverses the spin. This is an axis/rate overlay, not a painted physical ball.
- Pink sphere: actual arrival position; cyan sphere: launch position.

Arrow length is linearly proportional to magnitude, with fixed conversions:
0.08 m of arrow per m/s velocity and 0.004 m per rad/s spin. They are not
individually normalized to equal lengths. Markers only modify the rendering
scene and never collide with or redirect the ball. Marker size is for
readability, not a success tolerance. Direction arrows are debug information,
not additional observations supplied to a final camera-driven controller.

The objective panel shows target, scale, predicted result, actual MuJoCo result,
actual error and error/scale for every active objective. Direction values are
unit vectors; their errors and scales display in degrees, while computation
uses radians. Position error is Euclidean distance; speed/spin-rate/time errors
are signed scalar differences. The objective is the sum of squares of the
normalized errors, not their signed sum. All results are at **one shared chosen
arrival instant**, not each metric's best instant along the path.

## Graphical error-versus-scale view

The primary results view is now six graphical gauges, one per objective. Each
uses the same fixed linear 0–4x axis for absolute error divided by its scale.
The dashed 1x marker is a preference reference, **not a pass/fail boundary**.
There is no green/red success coloring.

Blue diamonds show predicted arrival error; amber bars/dots show measured MuJoCo
arrival error. Before arrival, a prediction-only label is shown and no actual
bar is invented. Zero actual error remains a measured zero, not missing data.
For errors above 4x, an overflow arrow and exact ratio prevent clipped bars
from concealing the magnitude. Early/late, slower/faster and more/less-spin captions
preserve the meaning lost when plotting absolute magnitudes.

Exact target values, scales, vectors and signed errors remain in a collapsed
expandable details section. Its open/closed state survives status polling. The
layout is two columns on desktop and one column on narrow screens. SVG labels
provide screen-reader descriptions in addition to colors and marker shapes.

The graph is a direct view of existing metrics; no physics, target sampling,
error scales, search budgets or optimizer scoring changed for this UI addition.

Local Chromium desktop/mobile checks exercise normal status-to-chart wiring,
predicted-only and zero values, overflow, signed captions and numeric details.
Browser tests are opt-in with TEST_BROWSER=1 and require an installed Node,
Playwright core and Chromium (PLAYWRIGHT_MODULE/BROWSER_EXECUTABLE can select
them). No new runtime dependency is needed in the Docker application.
The focused UI/HTTP/buffer regression run passed 24 tests, with one unrelated
opt-in MuJoCo rendering test skipped; the actual Chromium desktop/mobile gauge
test ran successfully. Screenshots were visually inspected using recorded
MuJoCo metrics. Physics was unchanged, so the full physics suite was not rerun
for this presentation-only addition.

## Responsive playback versus computation

The default HTTP viewer serves a buffered clip at 30 frames/s. A separate spawned
worker process performs the inverse search, actual 64 kHz MuJoCo integration,
and OSMesa rendering. The HTTP/control loop does not run the solver or physics,
and never waits for an unfinished worker future. Pause/speed controls therefore
remain available while the next clip is being prepared; the prior clip remains
visible. Loading/error state is explicit. Rapid requests are coalesced and stale
results are not installed. First load or a changed preset still takes computation
time; buffering does not make physics/search real-time. New problems are manual,
so the same target can be compared instead of disappearing automatically.

The ball is initialized **once** from searched velocity/spin. Every moving frame
comes from MuJoCo stepping, not prescribed predictor positions. Prefix/suffix
holds repeat real frames deliberately. Heavy preparation and replay throughput
are different measurements; 30 FPS playback is not a 30 FPS physics benchmark.

The world is stepped exactly to the solver's chosen arrival time, using a
fractional final step when needed. It reports contacts before arrival and
predictor-vs-world position difference. Solver and world share the provisional
aerodynamic law, so agreement tests numerical consistency, not real-world
accuracy. Targets remain airborne above the opposite table half, not table
landing/bounce requests. No autonomous robot, racket control, across-bounce
accuracy or final engineering acceptance is claimed.

## Export the tradeoff demonstration

    MUJOCO_GL=osmesa python -m ping_pong_sim.demos.inverse_replay \
      --export-gif results/scale-comparison.gif --seed 7 \
      --compare-scales position_first velocity_first spin_first

Exports the same six-value target under three priority presets, with velocity
and spin arrows, actual-error overlays, and a neighboring JSON report. A single
preset and several randomly generated problems can still be exported with
--export-gif results/replay.gif --preset balanced --balls 2. Search failures are
not replaced by fabricated shots. Budgeted searches may vary with host load.

## Earlier long-budget conflicting-target reference (seed 7)

An earlier development-host run with the previous multi-second/700-evaluation
configuration produced these actual MuJoCo errors. These are **not** 20 ms results:

- Position first: 0.10 mm position, -2.31 m/s speed, 25.18 degrees velocity
  direction, -5.04 rad/s spin rate, 0.93 degrees spin direction, -20.83 ms time.
- Velocity first: 497.62 mm position, -0.141 m/s speed, 10.44 degrees velocity
  direction, +63.52 rad/s spin rate, 83.43 degrees spin direction, -130.63 ms time.
- Spin first: 20.98 mm position, -2.27 m/s speed, 25.03 degrees velocity
  direction, -0.018 rad/s spin rate, 0.0068 degrees spin direction, -20.71 ms time.

All three had no ball contacts before arrival. These show tradeoffs rather than
three successful matches; each was best_effort. They are individual budgeted
local-search outcomes, not global optima or real-world accuracy guarantees.

## Verification

    python -m pytest -q tests/test_inverse_replay.py tests/test_buffered_replay.py
    MUJOCO_GL=osmesa TEST_RENDER=1 python -m pytest -q

Tests cover fixed-target scale changes, six actual/normalized objective errors,
world-frame spin and velocity arrows, marker/physics independence, exact arrival
measurement, no fake flight on search failure, rendered clips, HTTP controls,
buffered-worker failure/stale-result handling, and a real spawned-worker HTTP
integration test with under-one-second control/status response assertions during
computation. Host-side tests are not proof of rendering on a particular remote
viewer device.

Historical position/time-only seed-7 experiment: actual target distances were
0.155 mm and 0.059 mm, with no pre-arrival contacts. Those favorable numbers do
**not** describe the new conflicting six-objective targets. Earlier full suite
before this upgrade passed 127 tests with one pre-existing expected failure.

Current short-budget verification (2026-11-30): the full CPU-rendering-enabled
suite passed **159 tests**, with **1 pre-existing expected failure** (the unresolved
high-slip bounce mismatch), no skips, in 165.65 seconds. The real spawned-worker/HTTP and
buffered-state suite separately passed 19 tests in 23.32 seconds; control/status
requests met the test's under-one-second bound while computation was pending.
Syntax compilation and git diff --check passed. Independent reviews' labeling,
frame-rate validation and legacy-preset findings were addressed. Docker itself
and rendering on a particular remote viewer device remain unverified.
