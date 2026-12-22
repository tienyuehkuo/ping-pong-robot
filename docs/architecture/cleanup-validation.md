# Canonical-only repository cleanup — 2026-12-08

> Historical 2026-12-08 verification. Superseded packaging: the eight standalone image/Compose recipes were removed on 2026-12-09. The sole supported root-level pair is now `Dockerfile` and `compose.yaml` (not aliases or include wrappers). The sole supported application is [Ping-Pong Lab](../demos/lab.md); counts below describe the older revision, not the cleanup.

## Final layout and migration

The repository has one implementation and one maintained location per demo/configuration/guide. The initial cleanup retained compatibility entrypoints; Joseph explicitly requested their removal. That revision is superseded.

Removed: 18 flat Python forwarding modules, eight root Dockerfile symlinks, eight root Compose include wrappers, and four root README redirects. Canonical code lives under `ping_pong_sim.demos`, recipes under `docker/`, Compose files under `docker/compose/`, and detailed guides under `docs/demos/`. All source imports, test imports, console script targets, container module entrypoints and maintained instructions now use those paths directly. No import aliases or replacement wrapper mechanism were introduced.

Old flat Python demo paths and old root file paths intentionally no longer work. Run the recommended demo from the repository root:

```sh
docker compose up --build
```

Or, from an installed Python package:

```sh
python -m ping_pong_sim.demos.closed_loop_demo --port 8776
```

Core algorithm behavior and production physics are unchanged. Core modules and offline experiments receive import-path updates only. Runtime assets, numerical research records, calibration fixtures and local generated runs are preserved. Retained report links now point to maintained guides directly; historical evidence is not relabeled as a new experiment.

## Verification contract

- `tests/integration/packaging/test_demo_package.py` checks canonical imports, absence of every removed legacy module, canonical CLI help, the packaged calibration asset and installed console targets.
- `tests/integration/packaging/test_cleanup_layout.py` checks absence of root aliases/redirects and canonical Compose/documentation paths.
- A fresh wheel build must not reuse the pre-removal setuptools build tree; the old generated build tree was moved into ignored reports rather than deleted. A fresh target installation is used for regression.
- Compose definitions must preserve the prior resolved service behavior, except canonical Python entrypoint paths. Root `include` wrappers no longer exist, so the previous Compose v2.20+ `include` requirement is removed.

## Canonical Compose verification

Official Docker Compose v5.8.1 validates all eight canonical configurations. Their resolved service definitions match the tested baseline after normalizing only the canonical Python entrypoint prefix. No include wrappers, root aliases or duplicated recipes are needed.

## Canonical-only installed-wheel regression

A rebuilt wheel installed into a fresh target passed **927 tests, with 8 skipped and 1 expected failure**, in 623.04 seconds. Native rendering was enabled (`TEST_NATIVE_RENDER=1`, software OSMesa); pytest source-path injection was disabled. The tests verify that removed flat demo modules are absent from the installed wheel. Logs: `reports/canonical-final-build.log` and `reports/canonical-final-tests.log` (local generated evidence).

## Canonical-only browser verification

All **23 browser checks passed**, with no page errors, against the fresh installed wheel using its canonical module entrypoint. Animation, pause/scrub synchronization, target editing, camera-derived return evidence and export were exercised. The screenshot was inspected for the rendered table, processing timeline and camera panels. Local evidence: `reports/canonical-browser/verification.json`, `viewer.png` and `export.json`.

`git diff --check` passed. The temporary verification server was stopped after the run.

## Earlier verification (superseded layout)

The compatibility-preserving revision passed 938 tests (8 skipped, 1 xfailed) and 23 browser checks. That run caught and corrected the calibrated comparison model-path relocation before publication. Those counts are baseline evidence only, not verification of the subsequent alias-removal revision.

## Execution limits

Docker configuration validation is not an image build/run. No Docker daemon is available on this development host. Installed-wheel and local-browser verification do not establish rendering or performance on another computer.
