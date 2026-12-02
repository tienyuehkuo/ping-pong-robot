# Full incoming-ball solver comparison

Run from the repository root:

```sh
docker compose -f compose.interception-comparison.yaml up --build
```

Open http://localhost:8770. Stop any other demo using port 8770 first.
For a source checkout:

```sh
PYTHONPATH=src python -m ping_pong_sim.interception_demo --compare-solvers --port 8770
```

The familiar incoming-ball demo scene, camera presets, full paths, pause,
scrub, replay, slow motion and error-scale controls are retained. Select
**Finite difference** or **Backpropagation** to view the two solutions. Switching
keeps the current playback time and camera; when paused, this compares the same
instant. Both independently executed cases are retained, not re-solved on toggle.
New shot and Re-solve same shot compute both methods and preserve the selection.

## What is compared

Both use exactly the same incoming position/velocity/spin, requested target,
interception time, reaction-delay assumption, flight-search limits, contact-solver
configuration and world physics. Only inverse-flight SearchConfig.gradient_mode
changes. This is the existing interception scenario family, **not playback of
the 1,000 saved pure-flight benchmark cases**. Flight search remains offline;
reported planning time is not real-time controller latency.

Each branch predicts interception, solves inverse flight and inverse contact,
then independently steps the original incoming ball and prescribed moving disk
in MuJoCo. The ball receives ONLY its common initial state. No planned outgoing
velocity, spin or trajectory is injected at contact. The same unmodified table,
net and floor remain active, including collisions. No world rollout is fed back
into the solver. The finite free racket is idealized; this is not an arm controller.

The comparison cards separate flight-plan loss/time/evaluations from **actual
MuJoCo target-position error, contact count, net hit and observed landing**.
Lower flight-model loss is not a guarantee of a better physical hit. Detailed
reports retain all target errors, contact mismatch and solver termination data.
No landing observed means unknown, not success. Both clips share a fixed scheduled
interception clock and 0.8-second post-interception horizon; there is no contact
alignment that conceals timing errors. Camera is identical across methods.

## Verification

```sh
PYTHONPATH=src python -m pytest -q tests/test_interception_comparison.py tests/test_interception.py
NODE_PATH=/app/node_modules CHROMIUM_PATH=/path/to/chrome node tools/validation/verify_interception_comparison.cjs http://127.0.0.1:8770
```

Verified on 2026-12-02: focused numerical/integration suites **47 passed, 2 native-only tests skipped**. Separate native Chromium acceptance passed with 121 buffered frames, 46 distinct frame advances in 1.8 seconds, actual racket contact for both methods, same-time paused switching, camera changes, reweighting, replay and new random targets, with no page errors. Both selected-solver screenshots were visually inspected.

Native rendering needs a working graphics backend. Local verification uses
GLFW under Xvfb; Docker selects CPU OSMesa. Docker image build/run requires a
Docker-enabled host and is not verified here. A local Chromium acceptance test
is not proof of delivery to a remote requesting viewer.
