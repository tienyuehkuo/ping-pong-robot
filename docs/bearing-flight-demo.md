# Dockerized bearing-only MuJoCo flight demo

## Run

From this source checkout (or extracted demo source bundle), with Docker Desktop
or Docker Engine + Compose installed:

```sh
docker compose -f compose.bearing-flight.yaml up --build
```

Open http://localhost:8772 after the container logs say Ready. First launch
builds a wheel, installs dependencies and runs estimator + native-render tests.
No GPU, X server, Python installation or host graphics drivers are needed.
Stop with Ctrl-C, then docker compose -f compose.bearing-flight.yaml down.

Default is 0.001 rad synthetic tangent-plane noise and 16 observations at 30 FPS
(0..0.5 seconds). To change settings portably, edit the two environment values in
compose.bearing-flight.yaml, or create a .env file alongside it:

```text
BEARING_NOISE=0
BEARING_OBSERVATIONS=16
```

Restart with docker compose -f compose.bearing-flight.yaml up --build --force-recreate.
Try noise 0 for exact overlap, 0.0001 for small error, and 0.001 for visible
error. Try 6 observations to expose short-window depth sensitivity. Accepted
observation counts: 4..25. The seed controls measurement noise, not the launch.
This demo has one fixed arbitrary launch; it is not an extensive benchmark.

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

The world is a separately stepped MuJoCo free sphere under gravity, RK4 at
0.1 ms maximum steps. The estimator uses its own analytical ballistic equations.
World position is never replaced by predicted state during the simulation.
The render pass replays already recorded truth and adds nonphysical scene
markers. No drag, spin, bounces, camera imaging or detection is modeled.
MuJoCo is simulated reference truth, not a real-world validation claim.

## Verification

Run tests: python -m pytest tests/test_bearing_flight.py tests/test_bearing_demo.py.
Native render test requires TEST_NATIVE_RENDER=1 and a supported MuJoCo GL backend.
The Docker build runs it with CPU OSMesa from the installed wheel outside src.
Optional browser acceptance: node tools/validation/verify_bearing_demo.cjs
(after installing tools/validation/package.json dependencies and Playwright Chromium).

Docker runtime itself was unavailable in the development environment; the
Docker build/run must still be verified on a Docker-capable computer. Native
rendering and browser controls are tested separately on the development host.
