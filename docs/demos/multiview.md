# Two-camera aerodynamic solver — Docker demo

## Quick start

Install and start Docker Desktop (macOS/Windows) or Docker Engine with Compose
v2 (Linux). Unpack this source bundle and open a terminal in its folder:

    docker compose -f docker/compose/compose.multiview.yaml up --build

When the log says Ready, open **http://localhost:8773**.
The first build downloads Python/MuJoCo/SciPy and Mesa, builds a Python wheel,
and runs solver, server and native CPU-rendering tests. It can take several
minutes. No host Python, GPU, X server or camera hardware is required.

Stop: Ctrl-C, then:

    docker compose -f docker/compose/compose.multiview.yaml down

Equivalent commands without Compose:

    docker build -f docker/Dockerfile.multiview -t ping-pong-two-view .
    docker run --rm --init -p 127.0.0.1:8773:8080 ping-pong-two-view

If port 8773 is occupied, change the host-side port in docker/compose/compose.multiview.yaml
(e.g. 127.0.0.1:8774:8080), then visit that port. Use docker compose logs for
build/server errors. Building needs internet; the running viewer has no CDN
or internet dependency. Linux containers run on both Intel/AMD and Apple
Silicon when the dependency wheels are available; neither architecture is a
hardware-speed certification. On Windows, use Linux containers.

## What you get

- Simultaneous old optimized monocular and new two-view native MuJoCo views,
  same independently simulated incoming free-flight ball and shared time/camera.
- Play/pause, scrub, replay, slow motion, overview/side view, case navigation.
- 30 Hz per observer, different capture phases, timestamp jitter and dropped
  frames. Known clock offsets; no automatic unknown-clock calibration.
- Adjustable observation windows 100/200/300/500 ms, camera baseline 0.05–1.5 m,
  angular noise 0–0.01 rad, repeatable seed and 1–30 cases.
- Fit latency, status, spin error and position error 200 ms beyond window end;
  failure-aware batch summary and full JSON download.
- Orange: independently stepped MuJoCo truth. Cyan: estimator reconstruction
  and forecast. Blue/green cubes: fixed calibrated observer positions.

Start with 200 ms, 1.2 m baseline, 0.001 rad noise. Then compare a 0.12 m baseline,
100 ms window, or noise 0.003 rad. Five or more observations are required by the
old API: short-window failures are deliberately retained, not resampled.

## What this does NOT claim

This is the **flight-estimation bench**, not an arm/racket interception demo or
a two-robot rally. Existing interaction demos remain separate and unchanged.
There are no table/racket contacts; the floor is a non-colliding visual reference.
The nominal table-centred frame is +Z up, observers at (1.7, ±baseline/2, .65) m.
No table or net was removed from an existing robot world to improve results.

MuJoCo actually integrates the world with Aerodynamics.wrench at <=0.1 ms steps.
The estimators integrate their own flight predictors. World positions are never
replaced by fitted predictions during simulation. Truth appears only in sensor
synthesis, scoring, rendering and export, not the estimator inputs. A shared
force law is a numerical model, not experimentally validated physics.

The camera data are noisy synthetic bearing rays, **not image detections**.
Both solvers include aerodynamic drag, Magnus lift and spin decay, and use an
explicit Gaussian spin prior sigma 100 rad/s. Calibration is assumed known.
Good trajectory prediction does not imply accurate spin identification.

The demo computes a batch then replays pre-rendered native frames. Full fitted
paths are shown even before the observation interval ends: this is not an
online controller or an early-estimate availability claim. Buffering/rendering
can take seconds; it is separate from displayed fitting time. Full-window
observation wait, image processing, planning and arm movement are not included
in the fit timer. Rare long solver fits remain possible (see comparison report).
This server is for local use, with one shared mutable batch, not public hosting.
Keep the localhost-only port mapping. Export JSON before regenerating a batch;
regeneration replaces it. Reload other tabs after changing the batch.

## Files and tests

- docker/Dockerfile.multiview, docker/compose/compose.multiview.yaml
- src/ping_pong_sim/demos/multiview_demo.py and data/multiview_demo.html
- docs/multiview-bearing.md — solver coordinates and timing contract
- docs/multiview-comparison.md and docs/reports/multiview-comparison-20261207.md
  — frozen 5,650-fit comparison, limitations and reproducible latency outlier

Optional developer run:

    MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=src \
      python -m ping_pong_sim.demos.multiview_demo --port 8773

This needs the package's Python dependencies and system Mesa OSMesa library.
Native renderer tests:

    TEST_NATIVE_RENDER=1 MUJOCO_GL=osmesa python -m pytest \
      tests/test_multiview_bearing.py tests/test_multiview_demo.py

Browser acceptance uses tools/validation/verify_multiview_demo.cjs and
Playwright Chromium; it is optional for running the demo. Docker's build tests
run against the installed wheel outside the source directory, not source imports.

## Verification status

Docker is not installed on the development host, so actual docker build/run
cannot be certified here. The bundle is provided as runnable source, not a
prebuilt image or a claim of an executed Docker build. Verified locally:

- 20 numerical/server/solver/native-render tests passed from source.
- The same 20 tests passed against a built and installed wheel from outside the
  source checkout, with both overview and side native CPU renders enabled.
- Headless Chromium verified simultaneous paired views, distinct animated
  frames, pause, scrub, replay, speed, shared camera, case navigation, settings
  regeneration, short-window failure retention, new seeds and a real JSON
  file download. No JavaScript page errors were observed.

Docker itself and macOS/Windows/ARM execution remain untested. The Dockerfile
reruns the native tests during your build rather than relying only on these
local results.
