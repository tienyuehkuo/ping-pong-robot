# Inverse shot: visual MuJoCo replay

Generate a random launch position above one half of the table and an airborne
3D target above the opposite half. Run the inverse solver, then initialize
MuJoCo **once** with its outgoing velocity and spin. All subsequent movement is
actual MuJoCo time-stepping with drag, Magnus lift, spin decay, gravity, and
contacts. No predicted positions are copied into the ball during playback.
The launch side alternates. This is an experiment, not an autonomous robot.

## Run locally

From an environment with project dependencies and CPU OSMesa installed:

    MUJOCO_GL=osmesa python -m ping_pong_sim.inverse_replay --port 8080 --seed 7

Open http://localhost:8080. Existing camera, pause, speed, and launch controls
are reused. Launch New Ball chooses a new random problem and solves it; it is
not simply another heuristic launch. Searches run between shots and can stall
the viewer/controls for their search budget. Playback defaults to 0.25x simulated
time; accuracy-first physics is not a claim of wall-clock real-time throughput.

With the existing Docker recipe:

    docker build -t ping-pong-demo .
    docker run --rm -p 8080:8080 --entrypoint python ping-pong-demo \
      -m ping_pong_sim.inverse_replay --host 0.0.0.0 --port 8080 --seed 7

Docker execution remains unverified on the development host (Docker absent).
The module invocation, rather than a new duplicated server, reuses the existing
browser stream. The original random-launch demo remains available unchanged.

## What the marks mean

- **Cyan:** fixed launch position.
- **Green crosshair / translucent sphere:** requested target ball-center position.
- **Orange:** actual ball and sampled MuJoCo path, not the predicted path.
- **Pink:** actual MuJoCo ball-center position at the solver's arrival instant.

Markers are added only to the rendering scene. They cannot collide, attract,
redirect, or otherwise change the ball physics. Their visible size is for
readability, **not a success tolerance**. The target is airborne at z=1.00–1.15 m,
not a requested table bounce/landing. This deliberately isolates the verified
between-contact predictor rather than claiming the unresolved bounce is solved.

## Quantitative comparison

The viewer and /status endpoint report solver status, predicted position error,
actual target distance, and predictor-vs-MuJoCo position difference. The world
is advanced exactly to the solver's chosen elapsed arrival time (a fractional
last integration step if needed). It is **not** scored at the closest animation
frame, nor at whichever time happens to minimize distance along the trajectory.
Ball contacts before arrival are reported explicitly; a collision means the
free-flight comparison has left its intended scope. No contacts are expected
for the generated airborne targets. Solver success is distinct from world replay
accuracy: a target_met solver status is not itself proof of a successful replay.

Search currently targets position and arrival time; it does not invent speed
or spin requests. It uses the same provisional aerodynamic law as the world,
but separate numerical implementations. Agreement tests model consistency,
not real-world accuracy. No intermediate bounce, racket control, robot return,
legal table-tennis shot, or final engineering-gate acceptance is claimed.

## Export an animation and measurements

    MUJOCO_GL=osmesa python -m ping_pong_sim.inverse_replay \
      --export-gif results/inverse-replay.gif --balls 2 --seed 7

Exports actual rendered MuJoCo frames plus a neighboring JSON measurement report.
The GIF uses 0.25x simulated-time playback and includes an on-frame legend and
actual arrival-error text. Initial positions/targets are seeded; wall-budgeted
search results can still vary with host load. An unsuccessful search is not
replaced with a fabricated flight; export refuses when no valid candidate exists.

## Observed two-shot export (seed 7, 2026-11-30)

Both opposite-direction shots reported no ball contacts before arrival. Actual
target distances at the chosen arrival instant were 0.155 mm and 0.059 mm;
predictor-vs-MuJoCo differences were 0.035 mm and 0.037 mm. Both solver candidates
met the configured 1 cm position and 10 ms time tolerances. Searches used about
2.5–2.8 seconds and exhausted their 350-evaluation budgets. This tiny, favorable
two-case example is not a general accuracy bound or physical-world validation.

Tests:

    python -m pytest -q tests/test_inverse_replay.py
    MUJOCO_GL=osmesa TEST_RENDER=1 python -m pytest -q tests/test_inverse_replay.py

Tests check both launch sides, one-step physical movement, exact arrival-time
measurement, state/marker independence, JSON metrics, no fabricated flight after
a failed search, GIF export, and inverse HTTP JPEG/status/camera controls.

Final development-host verification (2026-11-30):

    MUJOCO_GL=osmesa TEST_RENDER=1 python -m pytest -q
    # 127 passed, 1 expected failure, no skips (123.04 seconds)

The expected failure is the pre-existing unresolved high-slip bounce mismatch.
All CPU rendering/viewer tests ran. Syntax compilation and git diff --check
also passed. An independent read-only review found no correctness blocker for
the default demo. HTTP tests verify the host-side endpoint, not rendering on a
particular remote viewer device. Docker itself remains unverified.
