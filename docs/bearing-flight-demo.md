# Dockerized bearing-only MuJoCo flight demo

## Run

From this source checkout (or extracted demo source bundle), with Docker Desktop
or Docker Engine + Compose installed:

```sh
docker compose -f docker/compose/compose.bearing-flight.yaml up --build
```

Open http://localhost:8772 after the container logs say Ready. First launch
builds a wheel, installs dependencies and runs estimator + native-render tests.
No GPU, X server, Python installation or host graphics drivers are needed.
Stop with Ctrl-C, then docker compose -f docker/compose/compose.bearing-flight.yaml down.

Default is 0.001 rad synthetic tangent-plane noise and 16 observations at 30 FPS
(0..0.5 seconds), with 20 seeded random launches. Change these settings in the
browser without rebuilding. To change startup defaults, edit the environment
values in docker/compose/compose.bearing-flight.yaml, or create a .env file alongside it:

```text
BEARING_NOISE=0
BEARING_OBSERVATIONS=16
```

Restart with docker compose -f docker/compose/compose.bearing-flight.yaml up --build --force-recreate.
Compare noise 0, 0.0001 and 0.001; even zero noise does not guarantee
exact recovery or unique spin. Try 6 observations to expose short-window depth sensitivity. Accepted
observation counts: 4..25 (four samples are retained as an explicit
insufficient-data failure for this nine-state estimator). The seed controls random position, velocity, spin and an
independent measurement-noise stream. Use the multi-case controls below to
compare performance across different flights.

## What is displayed

- Orange: independently stepped MuJoCo trajectory and ball.
- Yellow: estimated trajectory over the observed interval.
- Cyan: estimated held-out future trajectory and translucent predicted ball.
- White cube: fixed observer. Grey rays: supplied noisy bearings.
- Floor: visual-only, non-colliding spatial reference. No table or robot.

Both trajectories appear simultaneously in the SAME native MuJoCo scene.
Controls: play/pause, scrub, replay, playback speed, overview/side camera.
The browser displays pre-rendered native frames using requestAnimationFrame;
it does not simulate the world in a canvas or repeatedly poll an image stream.

This is a BATCH fit from the first N observations, replayed afterwards. It is
not an online estimate available before those observations arrive. The complete
paths remain visible for comparison, even early in replay. Truth arrays in the
JSON endpoint are evaluation/display data; the estimator receives only the
Nx3 angular/time measurements plus known gravity and noise sigma.

## Independence and scope

The world is a separately stepped MuJoCo free sphere using the existing
Aerodynamics.wrench on measured world-frame velocity/spin, implicitfast at
0.1 ms maximum steps. It uses the shared thin-shell mass/radius/inertia.
The estimator numerically integrates the existing forward_flight predictor;
MuJoCo independently integrates the world. Finite integration/model mismatch
means zero-noise paths need not overlap exactly.
World position is never replaced by predicted state during the simulation.
The render pass replays already recorded truth and adds nonphysical scene
markers. The default flight model includes drag, Magnus lift (including its coefficient
cap), and spin decay via the existing Aerodynamics class. The estimator uses
forward_flight.predict_states, exactly the predictor used in return planning.
No bounces, camera imaging or detection is modeled.
MuJoCo is simulated reference truth, not a real-world validation claim.

## Verification

Run tests: python -m pytest tests/test_bearing_flight.py tests/test_bearing_aero.py tests/test_bearing_demo.py.
Native render test requires TEST_NATIVE_RENDER=1 and a supported MuJoCo GL backend.
The Docker build runs it with CPU OSMesa from the installed wheel outside src.
Optional browser acceptance: node tools/validation/verify_bearing_demo.cjs
(after installing tools/validation/package.json dependencies and Playwright Chromium).

Docker runtime itself was unavailable in the development environment; the
Docker build/run must still be verified on a Docker-capable computer. Native
rendering and browser controls are tested separately on the development host.


## Multi-case experiment bench

The browser now starts with 20 different seeded random flights. Set **Cases**
(1–200), **Seed**, angular **Noise** (0–0.1 rad), and **Observations** (4–25),
then press **Generate batch**. **New seeds** advances the seed by the batch
size. Reusing seed/settings reproduces trajectories and measurements (not timings).

All flights are independently stepped in MuJoCo. Initial positions are uniform
in x=[2,9], y=[-3,3], z=[1,5] m; initial velocities in x=[-7,2], y=[-3,3],
z=[-1,6] m/s. These are synthetic test distributions, not real-world accuracy
claims. The observer remains at (0,0,2) m. No collision constraints are added.

The results table retains **every** requested case. It reports solver status,
200-ms future error and final error. Summary includes returned/failed/warned
counts, within-10-cm count over all requested cases, median, p95 and maximum
future error over all returned estimates, including warnings and extreme errors.
No failed or difficult cases are silently resampled. Failed solves have null
predictions/errors and remain selectable with truth-only playback.

Click any row, use Previous/Next, select a case, or jump to the worst returned
estimate. The selected case is rendered in native MuJoCo on demand; rendering
may take several seconds. Only one case's PNG buffer is retained. The full
batch JSON download includes measurements, true and estimated trajectories,
settings, failures and metrics. Truth is evaluation instrumentation, never an
estimator input. The camera frames the truth, so extreme estimates may be
outside the view; their errors remain visible in the table.

Generation replaces the server's batch for all attached browsers. Stale frame
requests are rejected rather than silently mixed with another batch. Reload a
second browser after regeneration. This is a local experiment server, not a
multi-user hosted service.

Docker maps container port 8080 to **http://localhost:8772** on your computer;
0.0.0.0 is the server bind address, not the browser URL.


## Spin-aware estimation (current default)

The gravity-only estimator remains available in bearing_flight.py as a baseline,
but this demo uses bearing_aero.py and fits **nine** initial state components:
3D observer-relative position, velocity and spin. Angles remain theta measured
from downward gravity and phi from +X toward +Y. Internally, all dynamics and
spin use the existing right-handed world frame (+Z up); spin is not incorrectly
reflected as an ordinary vector across a handedness-changing sensor frame.

Random initial spin components are uniform in [-180,180] rad/s. True and
estimated initial spin, their Euclidean error (rad/s), and solver fit time are
shown per case and included in export. Batch median/p95 fit times include all
attempted solves, not MuJoCo generation, native rendering or image transfer.
The former 2–3 ms gravity-only timings do **not** describe this solver.

**Observability is not guaranteed.** Only ball-centre bearings/timestamps are
supplied, not true depth, velocity, spin, object size or image texture. Short
windows, low transverse spin and capped Magnus lift can leave spin components
ambiguous. Good future position predictions and small angular residuals are not
proof of accurate spin. Keep warned/failed cases and inspect spin error as well
as trajectory error. The aerodynamic coefficients remain the project's existing
provisional assumptions, not measured physical validation.

### Measured prototype performance (2026-12-04)

20 cases, seeds 7–26, 16 bearings at 30 Hz (0.5 s observation window),
200 ms held-out prediction; existing default aerodynamics and launch ranges
above. All 20 estimates in each batch are retained, including warnings:

- **Zero measurement noise:** median/p95 fit 346/726 ms; 15/20 within 10 cm;
  median/p95/max future error 0.00024/3.82/4.54 m; five warned estimates;
  median initial-spin error 0.083 rad/s.
- **0.001 rad noise:** median/p95 fit 470/999 ms; only 1/20 within 10 cm;
  median/p95/max future error 0.70/5.05/5.54 m; 19 warned estimates;
  median initial-spin error 310 rad/s. No solver exceptions in either batch.

These are development-host timings, not a Docker/Mac speed guarantee. The
optimizer is a bounded local fit initialized from a gravity-only seed, not a
global identification algorithm. Noisy bearings, short arcs, capped lift and
local minima remain serious limitations: **this is not yet a reliable spin
estimator**, even though it now uses the correct shared flight model. The
no-noise median must not obscure its five large-error cases.

Reproduce the numerical run from an installed package or with PYTHONPATH=src:

```sh
python -c 'from ping_pong_sim.demos.bearing_demo import make_batch; import json; [print(noise,json.dumps(make_batch(noise=noise,count=16,seed=7,size=20)[1]["summary"])) for noise in (0.,.001)]'
```

Raw local runs are retained under ignored reports/bearing-demo/aero-benchmark.json.
The full browser batch export retains per-case trajectories and measurements.
