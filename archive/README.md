# Archive: the earlier experiments

Everything here came before the ROS 2 controller in the [main README](../README.md). It is kept as a record and for
ideas. Nothing outside this folder uses it, and it is no longer developed.

| Folder | What it holds |
|---|---|
| `src/ping_pong_sim` | The first controller in Python, its MuJoCo and Gazebo worlds, and all demos |
| `tests`, `tools`, `examples` | Their tests and tools |
| `docs` | Their guides, studies and reports |
| `ros2/gazebo_cameras` | Stood in for two cameras and a floating racket, before there was an arm |

**Run the last demo.** From this folder, then open http://localhost:8776:

```sh
docker compose up --build
```

**Run its tests.** From this folder, in a Python environment with `pip install -e ".[test]"`: `python -m pytest -q`.

**The rally of two floating rackets** needs the old table and the ROS 2 controller together, so it does not run from
here. It runs from commit `f1fe683`, the last one before this folder was made; its guide there is
`docs/demos/ros2-ball-observer.md`.

Two things to know when reading on: paths such as `src/` or `docs/` mean the ones in this folder, and "current" means
current at that time. The README of that time follows, unchanged.

---

# Ping-Pong Robot (old README)

## Vision

This project designs a table-tennis controller intended for a **real robot**. We aim to prove it by having it control a robot in a simulated environment **without cheating**: the controller never uses information taken directly from the simulator. It may use only what a real robot would have, such as camera images, its own joint sensors and prior calibration. The simulator stands in for the physical world and scores the result.

The controller should also use **as few resources as possible**. Each robot uses two ordinary cameras because one was not accurate enough; see the [camera decision](docs/architecture/requirements.md#6-seeing-the-ball-with-two-ordinary-cameras).

The target demonstration is two robots keeping a rally going, each playing from its own cameras. **Not there yet:** rackets are currently moved directly along commanded paths, not by a motor-driven arm with joint feedback and limits. Success in simulation would not by itself establish readiness for physical hardware. See [what counts as cheating](docs/architecture/requirements.md#what-counts-as-cheating) and the [engineering plan](docs/architecture/engineering-plan.md).

## Status

The current project demo is actively being developed and launched with `docker compose up --build`. The old Ping-Pong Lab is deprecated and preserved.

Camera-based table-tennis estimation and return planning, evaluated in an independent MuJoCo world. The retained deprecated demo executes a single camera-driven return. A [camera-only two-sided rally demo](docs/demos/rally.md) is available at /lab/rally/. Both sides recognize approaching flights independently from continuous camera history, without commanded handoffs. The rally keeps both rackets persistent, smoothly prepositioning from early eligible solver updates and waiting behind the strike before final commitment, then striking, braking and recovering; [two mirrored six-axis arms](docs/demos/rally-arms.md) follow the recorded racket poses with full-pose IK and visible reach/singularity/joint-limit warnings. Arms are offline kinematic playback geometry; actuator dynamics and collision checks are not modeled. Sustained multi-round reliability and 50 mm return accuracy remain unresolved; earlier external-handoff results are historical.

## Current demo

```sh
docker compose up --build
```

Open http://localhost:8776. The page contains **Generate random demo**, a generation progress bar, a viewport, a **Play/Pause** button and a time slider. Below playback, two controller timelines show recorded detection, estimation and planning intervals with a shared playhead. Click once to generate a random camera-driven rally and automatically play its native MuJoCo frames. Nothing runs on page load. While generating, the progress bar streams live stage and frame counts from the server. Use the slider to scrub and pause, then Play to continue from that time. The controller timelines follow playback, pause and scrubbing. There are no settings or lab navigation. Generation can take several minutes. [Minimal demo guide](docs/demos/minimal-rally.md). The existing rally physics and accuracy limitations remain unchanged.

**Show ball path** and **Show target position** independently toggle the yellow flight trail and pink aim marker. Each marker stays until its ball lands, plus up to 0.25 seconds, so two can show at once: where the ball in flight was aimed, and the other robot's next aim.

More options start off: **Show ball velocity and spin** adds arrows for the ball's motion, **Show estimated ball path, velocity and spin** draws what the receiving robot currently believes about the ball, and **Show planned racket path, velocity and normal** draws the motion each racket has been told to follow and how it should meet the ball. These update as new estimates and plans arrive. **Show camera views and detected ball** shows what each robot's two cameras saw, with a circle where it found the ball. **Show directions measured by controller +X** and **−X** draw the directions each robot's cameras measured, which is all its estimator is given; green ones are used by its current estimate. See the [display guide](docs/demos/minimal-rally.md#velocity-spin-estimates-and-plans). Changes apply immediately while playing or paused, without regenerating the rally or changing its physics. The choices stay selected when generating another rally.

## Deprecated demo: unified experiment lab

**Deprecated as of 2026-12-22.** The former default Ping-Pong Lab demo is retained for historical reference and regression/research use. It is no longer the recommended project demo. The default Compose launch opens the current project demo, which is actively being developed. The lab remains available through its explicit launcher; its URLs and experiment implementations are unchanged; no demo code or saved results are removed.

To run the retained lab instead, stop the default demo first so port 8776 is free, then run:

```sh
docker compose build
docker compose run --rm --service-ports --entrypoint ping-pong-lab ping-pong-app --host 0.0.0.0 --port 8080
```

Open http://localhost:8776. One application runs table-contact measurements, RGB camera estimation, timing diagnostics, physical return, and historical simultaneous solver comparison. Switch experiments without losing seed/case/stress/timing/target settings. Each recorded run exports configuration, world-profile hashes and diagnostics. The default pipeline is **RGB observations → delay-aware flight estimate → specified-target return solver → moving racket contact → outgoing RGB observations**.

[Lab instructions and limitations](docs/demos/lab.md) · [All demos](docs/demos/README.md) · [Architecture and layout](docs/architecture/repository-layout.md) · [Documentation index](docs/README.md)

### Current boundaries

- Production modes share an explicit versioned table-contact profile and contact-resolution timestep. Drop, oblique/spinning impact and half-step regressions validate numerical behavior—not real-table material calibration. The Table experiment displays measured rebound and analytical-model disagreement.
- Camera poses and clock offsets are calibrated; real-camera tracking is not established. The monocular baseline remains separate from asynchronous two-camera estimation.
- Actual algorithm wall time and configured delays are charged to virtual time; rendering/simulation overhead is excluded. This is not a hard-real-time guarantee.
- Racket reach, joint, speed and acceleration limits are excluded. A physical simulated hit does not establish actuator feasibility.
- Prediction-led table-hit detection protects pre-impact fits and needs separate post-impact evidence. It does not yet enforce the full legal-return/rally state machine.
- World truth is evaluation instrumentation, never controller input. Production physics are not changed to match controller predictions.
- Docker recipes are provided; actual container execution was not verified on the development host.

## Concurrent scheduling

The default physical-return demo uses independent persistent **processes** for image detection, flight estimation and return planning, each with numerical-library threading limited to one. Linux uses disjoint lane CPU affinities when at least four CPUs are allowed; macOS and smaller hosts remain OS-scheduled. This reduces cross-lane GIL/CPU contention without changing the solvers. See the [measured contention comparison](docs/reports/process-isolation-20261218.md). Every delivered camera frame is retained; estimation continues while planning runs. Each plan owns a private estimate snapshot and takes the newest completed estimate when ready; only redundant requests coalesce. Same-segment estimation refits use warm starts. The opt-in [anytime pipeline prototype](docs/reports/anytime-pipeline-20261212.md) also publishes validated intermediate estimates and feasible return-hit candidates. An experimental, default-off iteration-boundary refresh policy is available in the physical demo; see the [measured comparison](docs/reports/estimator-refresh-20261212.md). [Scheduling and measurement boundaries](docs/reference/concurrent-scheduling.md). Adaptive interception timing is not included.

## Develop and test

```sh
python -m pip install -e ".[test]"
python -m pytest -q
```

Native render tests are opt-in (`TEST_NATIVE_RENDER=1`); headless Linux also needs OSMesa and `MUJOCO_GL=osmesa`. See [verification workflow](docs/architecture/repository-layout.md#verification). Installed wheels include runtime assets; generated reports are not runtime dependencies.

## Where things live

- `src/ping_pong_sim/`: core physics, observation, estimation, planning and timing modules.
- `src/ping_pong_sim/demos/`: canonical browser demos, rendering and scene integration. Use these canonical module paths; former flat demo module paths have been removed.
- `src/ping_pong_sim/experiments/`: offline research commands, invoked with `python -m`.
- `Dockerfile` and `compose.yaml`: the sole container configuration, directly in the repository root; launch with `docker compose up --build`.
- `docs/`: guides, design notes and indexed research evidence.
- `tests/` and `tools/validation/`: numerical, native-render and optional browser checks.
- `reports/`, `results/`: ignored generated artifacts; no historical results were deleted by this cleanup.

## Robot arm design

Open **[/lab/arms/](http://localhost:8776/lab/arms/)** for [ten distinct ping-pong mechanisms with synchronized native movement animations](docs/demos/arms.md). These are kinematic concept designs, not actuator/contact validation.

[Initial arm-design exploration](docs/research/arm-design-exploration.md) compares a five-axis Cartesian baseline with serial and parallel alternatives, using reproducible saved-plan demand measurements. These are candidate designs, not validated hardware.

## Research and older demos

Earlier solvers, comparison viewers and studies remain available, but are not alternative instructions for a recommended project demo. Use the [demo catalog](docs/demos/README.md), [research index](docs/research-index.md), or [historical project overview](docs/research/project-overview.md).
