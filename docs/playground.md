# Initial MuJoCo playground

This is an executable foundation, not a completed simulation gate or an autonomous player.

## Run

On Linux with Docker (recipe not yet built on the development host):

```sh
docker build -f docker/Dockerfile -t ping-pong-playground .
mkdir -p results
docker run --rm --entrypoint ping-pong-playground -v "$PWD/results:/app/results" ping-pong-playground
```

Defaults: two seconds, two cameras, 320x240, 30 requested frames/s per camera. The runner advances offline; requested camera rate is simulation-time sampling, not a measured real-time guarantee. The image recipe installs OSMesa and forces software rendering.

For native Python 3.11+ with a functioning venv installation:

```sh
python3 -m venv .venv
.venv/bin/python -m pip install ".[test]"
.venv/bin/python -m pytest -q
.venv/bin/python -m ping_pong_sim.playground --seconds 2 --output results/physics
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 .venv/bin/python -m ping_pong_sim.playground --render --output results/camera
```

The rendering command requires the system OSMesa library (Debian package libosmesa6). A missing graphics backend fails explicitly; it never substitutes ball coordinates for images. Physics tests do not require rendering.

## World and outputs

SI units, z up, x along the table, table center at x=y=0. Table is 2.74 x 1.525 m, top at .76 m; net height .1525 m. Ball radius .02 m, mass .0027 kg. Simulation step is now .015625 ms for the accuracy-first ball-contact baseline; see [ball physics](ball-physics.md). This increases CPU cost and does not establish real-time feasibility. Two deliberately simple two-hinge arms have angular limits in the scene and motors bounded to 3/2 Nm. MuJoCo joint stops are compliant, not exact hard clamps. Speed/acceleration limits and a final arm design are not implemented. Small scripted torques demonstrate joint dynamics, not autonomous or guaranteed racket hits.

Each side has a fixed RGB camera. Orange-pixel detection is only a baseline; the ball is uniformly colored without tracking marks. No tracking, depth reconstruction or spin estimation exists yet.

Outputs: ground_truth.json (debug/evaluation only), observations.json (timestamped camera names and detected pixel centers), summary.json (environment and separate physics/render/detection times), and initial camera PNGs when rendering succeeds. Images are sampled after physics steps; timestamps are simulation capture times. Repeating a seed resets the launch and world. Cross-platform bitwise determinism is not guaranteed.

## Evidence — 2026-11-29

On the current Linux x86-64 host with Python 3.13.5 and MuJoCo 3.3.7:

- 5 tests passed: seeded reset/replay, gravity trajectory/velocity, basic table bounce, actuator torque saturation/arm movement, synthetic pixel detection.
- A two-second physics-only run took approximately .077 s wall time (.073 s inside physics steps). This excludes rendering and controller computation; it is not a smartphone or real-time result.
- After the operator installed libosmesa6, CPU-only OSMesa rendering succeeded. Both initial 320x240 camera views were visually inspected. An opt-in integration test checks actual RGB detections against the projected ball position in both cameras; the full suite passes 6 tests with `MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 TEST_RENDER=1 .venv/bin/python -m pytest -q`. This verifies initial visible-ball detection, not reliable tracking across a rally.
- Full two-camera run: 2.0005 simulated seconds, 7.299 wall seconds, 122 camera images (including initial/end sampling). Physics .109 s, rendering 7.034 s, detection .102 s. Requested sampling was 30 frames/s per camera at 320x240. Rendering dominates; this setup does not achieve real-time throughput. Startup context creation is outside the timed loop; initial image writes are included.
- Docker and Podman are absent here, so the Dockerfile has not been built or tested.

No engineering gate is marked passed. The missing-renderer blocker is resolved; full workload performance is now a measured problem rather than an installation problem. Optimize software graphics settings and benchmark again before committing to a camera/CPU budget. Docker execution remains unverified.

## Updated physics verification

The initial expanded physics suite passed33/33 tests including RGB checks. The subsequent [literature-backed calibration](literature-calibration.md) expands this to63/63, with source-backed optional models and a held-out real-trajectory comparison; the modest gain and unsupported regimes are reported explicitly. The [ball-physics report](ball-physics.md) records 15 drop and 24 isolated-impact audit cases. With the updated aerodynamic/contact model, a separate one-second two-camera run took 13.183 s wall time (6.203 s physics, 6.774 s rendering). The earlier measurements above are historical and are not representative of this accuracy-first configuration. Real-world calibration and real-time feasibility remain unproved.

## Still required

Extend RGB detection checks across trajectories and occlusions; optimize rendering throughput and measure memory; test moving-racket contact and fast impacts across timestep settings; calibrate the implemented drag/Magnus/spin-decay and contact coefficients against reference data; add executable arm speed/acceleration constraints. The table now has 20 mm white boundary lines, a 3 mm center line, visual legs/braces, and a visual grid net with posts/top tape. Decorations are non-colliding. The net physics remains an invisible solid thin box (extended beyond the sidelines), not a deformable mesh; mesh appearance does not establish realistic net-contact behavior. Earlier throughput measurements predate these visual additions and must be repeated. Configurable drag/Magnus/spin-decay forces and explicit ball-contact parameters are implemented, with a `--no-aero` verification mode. Their coefficients remain provisional; numerical checks are not real-world validation. A final controller must receive only permitted observations through a separate interface; current ground truth is explicitly debug-only.
