# Saved flight-solver comparison

## Historical study packaging

> Historical standalone study: its dedicated Docker packaging was removed. Use [Ping-Pong Lab](../demos/lab.md) for the supported application; this study remains available through native Python with project dependencies and a working MuJoCo graphics backend.

The bundled 2,000 saved candidates remain available without a benchmark rerun or external data mount. Startup and new-case preparation can take tens of seconds. This is not the integrated app’s incoming-ball interaction comparison.

## Direct Python launch

Run from the existing checkout:

    DISPLAY=:99 MUJOCO_GL=glfw PYTHONPATH=src PORT=8770 .venv/bin/python -m ping_pong_sim.demos.solver_flight_demo --host 127.0.0.1

A working native graphics backend is required. On this host, GLFW on a local Xvfb display works; OSMesa/EGL are unavailable. A headless display can be started with:

    Xvfb :99 -screen 0 1920x1080x24 -nolisten tcp

The default dataset is the bundled ping_pong_sim.data/replay/solver-flight-candidates.jsonl.gz (about 355 KiB). It contains the exact retained incumbent and original metrics for each solver/case, not the full convergence histories. The 34 MB raw benchmark remains preserved locally under reports/convergence-1000/traces.jsonl.gz and can be supplied with --trace. Runtime HTML and compact data are included in the installed wheel.

To regenerate the compact dataset without rerunning search:

    PYTHONPATH=src .venv/bin/python -m ping_pong_sim.experiments.flight.solver_flight_replay --trace reports/convergence-1000/traces.jsonl.gz --export src/ping_pong_sim/data/replay/solver-flight-candidates.jsonl.gz

## Controls and scope

Select one of the five study seeds and a case index 0–199: all 1,000 original paired cases are selectable. Loading later records scans the compressed artifact. Each load independently integrates both launches with the original accuracy-first MuJoCo world; preparation can take tens of seconds. The recorded search timings exclude this preparation.

Left: finite differences. Right: backpropagation. Shared play/pause, replay, physical-time scrub, speed and camera. Each ball freezes at its own chosen arrival time, not at normalized phase. Full predicted and execution paths remain visible while paused. A yellow cross marks the original target position.

The two playback modes are explicitly different:

- **Predicted free-flight visual replay:** native rendered presentation of the predictor states, not stepped physical execution.
- **Independent MuJoCo execution:** initialized once from each recovered launch, then stepped without predictor feedback; all original world geometry, forces and contacts remain active. Recorded states are copied to a separate render-only world for native frame buffering.

Green is the collision-free prediction; orange is independent execution. Targets may be below the floor/table or outside the playing area because the benchmark tests pure flight, not collision-aware planning. Hidden/occluded parts of those paths are not removed from the data. Contact divergences do not measure gradient quality. No new racket/contact/arm controller is implied. Shared provisional aerodynamic assumptions are not experimental validation.

## Reconstruction and verification

The loader decodes the first evaluation attaining the final incumbent loss, undoing decision normalization and canonical yaw rotation. It rejects candidates whose recomputed fine-replay cost does not match the recorded final loss. Neither solver is rerun. Independent world metrics and finer free-flight errors are evaluated at each candidate's chosen arrival time, with arrival-time error retained in the objective.

Focused tests cover exact-cost reconstruction, input validation, independent world integration without predictor calls, and intact table contact. Browser acceptance tools/validation/browser/verify_solver_flight_demo.cjs verifies distinct native pixels in both panels in both modes, synchronized clocks, pause, scrub, replay, camera and case changes, with no JavaScript errors. Evidence lives in ignored reports/solver-flight-demo/. Worker-browser verification does not prove requesting-viewer rendering.
