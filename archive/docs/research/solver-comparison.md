# Side-by-side ball-return demo

Run:

    PYTHONPATH=src .venv/bin/python -m ping_pong_sim.demos.solver_comparison --port 8767

Open http://127.0.0.1:8767/ on the host, or use its configured OpenClaw Portal. PORT is supported. Default bind is loopback; --host 0.0.0.0 is an explicit wider bind. A working native graphics backend/display is required. On this host use an existing Xvfb display with DISPLAY and MUJOCO_GL=glfw; xvfb-run currently cannot start because xauth is absent. Do not assume OSMesa/Docker is available. Docker remains unverified.

## Comparison

Left: original two-stage controller (inverse launch-state search, then inverse contact search).
Right: direct racket orientation/velocity against original final-state target.

Both receive the SAME generated incoming state, original full-state target, six final-objective scales, material/aerodynamic laws, contact instant, reaction assumption and arrival-time bounds. The generating witness is never disclosed to either solver; the direct solver is not warm-started from the two-stage answer.

Both controllers finish planning before either external world execution starts. Each action then executes independently with the original initial ball state and unchanged MuJoCo table, net, floor and dynamics. No planned outgoing state is assigned to the ball. No world output feeds back into the current search. The harness uses known initial state as development instrumentation, not a camera-only robot controller.

Budgets: 700 flight + 700 contact evaluation slots versus 1400 direct contact+flight rollout slots; wall cap 60 seconds per stage. These are NOT equivalent compute budgets. The direct objective includes flight on every rollout; old contact evaluations are cheaper. Timings and evaluations are shown, with separate old flight/contact statuses in diagnostics. This is a paired visual diagnostic, not an equal-latency benchmark or proof that one solver always wins.

## Controls and display

- One synchronized clock for both native 900×600 views, combined into a native 1800×600 frame. Shared cameras: oblique, side, top.
- 121 buffered paired native frames, played with requestAnimationFrame. Pause/resume, shared scrub, replay both, playback speed.
- Full incoming/outgoing trajectories remain visible while paused. Cyan/orange means actual MuJoCo motion, green dashed means predicted contact+free flight, magenta left-only means the intermediate inverse-flight plan; yellow cross is the same original target.
- New shot and explicit seed loading support model-generated reachable targets and independent arbitrary full-state targets. Reachable means feasible in the controller model, not guaranteed accurate world execution.
- Six scales: position (m), speed (m/s), velocity direction (rad), spin magnitude (rad/s), spin direction (rad), arrival time (s).
- Re-solve same shot changes both controllers' scales without changing seed, incoming state or original target. It deliberately retains the shot's existing generation mode even if the mode selector has been changed; use New shot/Load seed to change mode.
- Primary metrics are errors at the ORIGINAL requested time for both actual simulations, not best-fit trajectory time. Predicted final errors use each candidate's own planned duration and include its time error. These are final-state errors, NOT first-landing accuracy. Environment collisions can occur before that requested instant.
- Left status is its contact-stage status, not a claim that the original final state is satisfied. Missing solver candidates leave the racket parked and remain explicit failures rather than fabricated hits.

No net-avoidance objective is added and the net is not removed. No arm feasibility, camera estimation, real-time throughput, experimental accuracy or full-rally legality claim. The server maintains one shared demo scenario and cached camera clips; multiple viewers can alter that shared shot.

## Verification

Numerical/native tests:

    DISPLAY=:91 TEST_NATIVE_RENDER=1 MUJOCO_GL=glfw PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python -m pytest -q tests/integration/demos/test_solver_comparison.py

Browser acceptance (requires running server, Playwright and Chromium):

    NODE_PATH=/app/node_modules CHROMIUM_PATH=/path/to/chrome node tools/validation/browser/solver_comparison_browser_check.cjs http://127.0.0.1:8767/

Checks: shared target/state/scales, both controllers planned before either world execution, independent actual impacts, different actual outputs, finite serialized diagnostics, exact common clock, native frame changes on BOTH halves, sustained distinct-frame progression, pause/scrub/replay, side/top cameras, same-target reweighting across position/speed/time scales, arbitrary targets, invalid-input refusal without losing current state and no page errors. Screenshots and reports go to reports/solver-comparison-2026-12-01/.

Local native/browser acceptance does NOT establish that a remote requesting device can render the Portal. Open Control UI → Portals → Ping-pong solver comparison and verify from that device. Report viewer delivery separately from local testing.
