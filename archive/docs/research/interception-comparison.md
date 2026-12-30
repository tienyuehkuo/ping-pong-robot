# Full incoming-ball solver comparison

Use the [unified Lab](../demos/lab.md) and select **Historical simultaneous solver comparison**. The old standalone launch below is retained for regression compatibility only; its error-scale controls are not part of the unified app.

For the supported app, run:

```sh
docker compose up --build
```

Open http://localhost:8776/lab/comparison/. Dedicated standalone container packaging was removed. The research-only Python entrypoint remains:

```sh
python -m ping_pong_sim.demos.interception_demo --compare-solvers --port 8770
```

The familiar incoming-ball demo scene, camera presets, full paths, pause,
scrub, replay, slow motion and error-scale controls are retained. **Both full
interactions are visible simultaneously, side by side:** finite difference on
the left and backpropagation on the right. One clock, scrubber, pause/replay,
playback rate and camera control operate both views together. Full trajectories
remain visible while paused. The report-focus selector only chooses the detailed
report; it never hides or replaces a video. Each view uses its own independently
executed native MuJoCo clip. New shot and Re-solve same shot compute both methods.

## What is compared

Both use exactly the same incoming position/velocity/spin, requested target,
interception time, reaction-delay assumption, flight-search limits, contact-solver
configuration and world physics. Only inverse-flight SearchConfig.gradient_mode
changes. Both branches now load the same frozen `data/models/calibrated-contact.json`
partial-slip contact law (restitution, friction, slip removal). The contact search
uses that law for every objective and final replay; the baseline-only analytical
inverse shortcut is disabled for it. The world collision model is unchanged and
there is no per-shot refitting. The existing target generator is unchanged: its
analytical witness uses the original baseline law, so 'reachable' is not a
guarantee of reachability under the calibrated law. Single-solver legacy mode
retains its baseline default; `--compare-solvers` uses calibration for both.
This is the existing interception scenario family, **not playback of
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
PYTHONPATH=src python -m pytest -q tests/integration/demos/test_interception_comparison.py tests/integration/demos/test_interception.py tests/unit/planning/test_contact_search.py tests/integration/simulation/test_calibrated_contact.py
NODE_PATH=/app/node_modules CHROMIUM_PATH=/path/to/chrome node tools/validation/browser/verify_interception_comparison.cjs http://127.0.0.1:8770
```

Verified on 2026-12-02: calibrated contact/search and interception numerical/integration suites **49 passed, 1 native-only test skipped**. Separate native Chromium acceptance verified that both reports identify the same calibrated law, the UI labels it calibrated, and two simultaneously visible native views run with 121 frames per clip, 46 distinct frame advances in 1.8 seconds, matching frame indices/times, independent clips and actual racket contact for both methods. Shared scrubbing, replay and camera changes passed; changing report focus preserved both paused videos. No page errors occurred. The full-page side-by-side screenshot was visually inspected. These checks cover the default paired case, not every possible generated shot.

Native rendering needs a working graphics backend. Local verification uses
GLFW under Xvfb; Docker selects CPU OSMesa. Docker image build/run requires a
Docker-enabled host and is not verified here. A local Chromium acceptance test
is not proof of delivery to a remote requesting viewer.
