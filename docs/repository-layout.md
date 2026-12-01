# Repository layout

- `src/ping_pong_sim/`: reusable prediction, world evaluation and demo code.
- `src/ping_pong_sim/data/`: versioned runtime assets, including the frozen calibration; included in installed wheels.
- `src/ping_pong_sim/experiments/`: offline acquisition, evaluation and report commands. Run as modules, not standalone scripts.
- `tests/fixtures/contact-calibration/`: the 36 calibration and 12 validation observations and preregistered targets.
- `docs/reports/calibrated-contact/`: curated PDF and compact machine-readable evaluation/robustness summaries.
- `tools/validation/`: optional browser verification and PDF export.
- `reports/`, `results/`: ignored generated runs, trajectories, logs, screenshots and deliverables. Not runtime dependencies.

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
