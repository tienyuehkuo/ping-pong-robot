# Repository layout

## Current architecture

- `src/ping_pong_sim/`: reusable core modules. Physics: `ball_physics`, `surface_contact`, `contact_models`, `forward_flight`; perception: `ball_observation`, `camera_bearing`; estimation: `bearing_*`, `multiview_bearing`, `table_hit_detection`; planning: `direct_contact`, `contact_search`, inverse solvers; timing/execution: `virtual_time`, `timing_return`, dynamics modules. This cleanup does not alter their algorithms.
- `src/ping_pong_sim/demos/`: canonical HTTP/browser orchestration, renderers and scene integration. These are not controller algorithms. Intra-demo imports use canonical siblings.
- Flat former demo paths (`ping_pong_sim.closed_loop_demo`, etc.) are compatibility shims that alias the canonical module object. Existing imports and monkeypatches continue to target the same object; existing `python -m` commands still forward to the demo. New code should import `ping_pong_sim.demos`.
- `src/ping_pong_sim/experiments/`: offline acquisition/evaluation/report commands. Original module names are retained; use `python -m`.
- `src/ping_pong_sim/data/`: wheel-bundled runtime assets and frozen models. Never move these into generated report directories.
- `docker/Dockerfile*`: canonical recipes. Root Dockerfiles are symlink aliases for direct existing build commands. Keep build context at repository root.
- `docker/compose/`: canonical Compose definitions, with build context resolved back to the repository root. Root `compose.*.yaml` files include these definitions, preserving old launch commands; Docker Compose v2.20+ is required. Service names, ports and entrypoint behavior are unchanged.
- `docs/demos/`: maintained launch guides. Former root `README.<demo>.md` paths are small redirect guides. [README](../README.md) is the single project entrypoint; [demo catalog](demos/README.md) distinguishes diagnostic baselines from the recommended physical return.
- `tests/fixtures/`: versioned reproducibility inputs, including contact calibration/validation data.
- `tools/validation/`: optional browser acceptance and report export, not runtime dependencies.
- `docs/reports/`, `docs/audits/`: retained curated evidence, indexed by the [research guide](research-index.md).
- Root `reports/`, `results/`: ignored local generated runs, trajectories, logs and screenshots. Cleanup does not delete them or make them runtime dependencies.

## Canonical demo entrypoints

For example, `python -m ping_pong_sim.demos.closed_loop_demo --port 8776`. The previous `python -m ping_pong_sim.closed_loop_demo` remains supported. The same compatibility policy covers bearing, multiview, RGB, timing, contact, comparison, interception, inverse and server demos. Existing console commands `ping-pong-demo` and `ping-pong-playground` remain valid.

## Verification

Install `python -m pip install -e ".[test]"`, then run `python -m pytest -q`. For Linux CPU rendering, install OSMesa, set `MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 TEST_NATIVE_RENDER=1`, and run pytest again. Skipped tests are not successful render checks.

To verify wheel isolation, build a wheel with a standard build frontend, install it in a clean environment, and run tests outside source import paths (`--override-ini=pythonpath=`). `tests/test_package_compatibility.py` checks module identity and both old/canonical CLI help entrypoints. `tests/test_cleanup_layout.py` checks Docker aliases, Compose paths and maintained documentation links; `tests/test_repository_layout.py` retains runtime-asset and experiment-import checks.

Start the installed closed-loop server and run `node tools/validation/verify_closed_loop_demo.cjs` for animation, pause/scrub/replay, target editing, physical execution, outgoing evidence, timeline and trace export. See the validator header for URL and Chromium environment variables. Docker configuration validation is separate from actual container build/run; report both honestly.

## Reproduce calibration

From the repository root, install with `python -m pip install -e ".[test]"`, then:

```sh
python -m ping_pong_sim.experiments.calibrate_contact_study
python -m ping_pong_sim.experiments.analyze_calibration_robustness
python -m ping_pong_sim.experiments.run_calibrated_controller
python -m ping_pong_sim.experiments.report_calibrated_contact
python -m pytest -q
```

These commands generate new files in ignored `reports/`. Controller evaluation reads that run’s frozen model; the interactive demo uses the separately versioned package model. Recalibration never silently replaces the demo model. Review independent validation before explicitly promoting a new frozen model into package data.

The other experiment modules preserve their original names; e.g. `python -m ping_pong_sim.experiments.contact_study --help`. Measurement procedure and limitations: [calibration protocol](contact-calibration-protocol.md).

## Optional browser validation

Install tools with `npm --prefix tools/validation install` and `npx --prefix tools/validation playwright install chromium`. Start the demo, then run `node tools/validation/verify_calibrated_demo.cjs`. PDF export after report generation: `node tools/validation/export_contact_report.cjs reports/calibrated-contact-2026-12-01 calibrated-contact-report.pdf`.

## Artifact policy

The cleanup removes generated runs from the Git index, not from local storage. Full original datasets remain locally and in the previously delivered code/data archive. Historical source hashes describe the original experiment layout; do not rewrite them as if new experiments had been run. Reproduction regenerates hashes under the current layout. Raw results and large replay traces belong in release/download artifacts rather than source commits.

## Cleanup verification (2026-12-01)

Full regression with native GLFW rendering enabled: 416 passed, 8 skipped, 1 xfailed. An isolated copy of the Python package, with no repository-root experiment scripts or generated reports, reproduced shot 0: baseline landing error 0.117175 m, calibrated 0.016995 m. The frozen model is byte-identical to the original experiment. Browser tooling syntax and the portable npm dependency lock were checked. Actual Docker image build/run and wheel build remain unverified on this host (Docker and Python packaging tools unavailable).
