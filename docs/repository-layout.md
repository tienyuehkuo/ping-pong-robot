# Repository layout

## Current architecture

- `src/ping_pong_sim/`: reusable core modules. Physics: `ball_physics`, `surface_contact`, `contact_models`, `forward_flight`; perception: `ball_observation`, `camera_bearing`; estimation: `bearing_*`, `multiview_bearing`, `table_hit_detection`; planning: `direct_contact`, `contact_search`, inverse solvers; timing/execution: `virtual_time`, `timing_return`, dynamics modules. This cleanup does not alter their algorithms.
- `src/ping_pong_sim/demos/`: canonical HTTP/browser orchestration, renderers and scene integration. These are not controller algorithms. Intra-demo imports use canonical siblings.
- Former flat demo modules have been removed. Source, tests, console scripts and container entrypoints import `ping_pong_sim.demos` directly; there are no forwarding modules or import aliases.
- `src/ping_pong_sim/experiments/`: offline acquisition/evaluation/report commands. Original module names are retained; use `python -m`.
- `src/ping_pong_sim/data/`: wheel-bundled runtime assets and frozen models. Never move these into generated report directories.
- `docker/Dockerfile.lab`: the single supported image recipe. For example, `docker build -f docker/Dockerfile.lab -t ping-pong-lab .`. Keep build context at repository root; no root Dockerfile symlinks remain.
- `docker/compose/compose.lab.yaml`: the single Compose definition, with build context resolved back to repository root. Launch directly: `docker compose -f docker/compose/compose.lab.yaml up --build`. Root include wrappers were removed, so no Compose `include` feature is needed. The unified Lab is the primary application; standalone component recipes have been removed (recoverable in Git history); their Python study modules remain.
- `docs/demos/`: maintained launch guides. Former root demo READMEs have been removed rather than retained as redirects. [README](../README.md) is the single project entrypoint; [demo catalog](demos/README.md) distinguishes diagnostic baselines from the recommended physical return.
- `tests/fixtures/`: versioned reproducibility inputs, including contact calibration/validation data.
- `tools/validation/`: optional browser acceptance and report export, not runtime dependencies.
- `docs/reports/`, `docs/audits/`: retained curated evidence, indexed by the [research guide](research-index.md).
- Root `reports/`, `results/`: ignored local generated runs, trajectories, logs and screenshots. Cleanup does not delete them or make them runtime dependencies.

## Canonical demo entrypoints

Use `ping-pong-lab --port 8776` or `python -m ping_pong_sim.demos.lab_app --port 8776`; see [Lab architecture and run recording](demos/lab.md). All demo modules follow this `ping_pong_sim.demos.<module>` form. Old flat demo paths intentionally no longer resolve. Historical console commands `ping-pong-demo` and `ping-pong-playground` remain valid; their installed targets point directly to canonical modules.

## Verification

Install `python -m pip install -e ".[test]"`, then run `python -m pytest -q`. For Linux CPU rendering, install OSMesa, set `MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 TEST_NATIVE_RENDER=1`, and run pytest again. Skipped tests are not successful render checks.

To verify wheel isolation, build a wheel with a standard build frontend, install it in a clean environment, and run tests outside source import paths (`--override-ini=pythonpath=`). `tests/test_demo_package.py` checks canonical imports/CLI entrypoints, asset lookup and absence of legacy demo modules. `tests/test_cleanup_layout.py` checks absence of root wrappers, canonical Compose paths and maintained documentation links; `tests/test_repository_layout.py` retains runtime-asset and experiment-import checks.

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
