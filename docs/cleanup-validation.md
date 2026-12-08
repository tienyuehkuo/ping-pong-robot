# Repository organization cleanup — 2026-12-08

## Scope

This is a structural cleanup, not a new solver, physics change, perception change, legal-return state machine, or actuator implementation. Eighteen demo/server/render/scene modules moved to `ping_pong_sim.demos`. Their old paths remain import-identity aliases and CLI forwarders. Core algorithm files, experiment implementations, fixtures, runtime assets and curated research evidence are unchanged. Relocation diffs were inspected: implementation changes are relative import depths and the calibrated comparison model path.

Dockerfiles moved to `docker/` with root symlink aliases. Compose definitions moved to `docker/compose/`; root include entrypoints preserve existing commands and require Docker Compose v2.20+. Direct recipe builds still use repository-root context. Detailed demo guides moved to `docs/demos/`; old root guide names redirect there. The old README was preserved as an explicitly historical overview, not silently discarded or treated as current verification.

## Configuration and compatibility verification

- Official Docker Compose v5.8.1 parsed all eight root entrypoints successfully.
- All eight root and canonical Compose configurations are byte-identical after resolving with the same project name.
- All eight resolved service definitions match the pre-cleanup baseline after normalizing only the relocated Dockerfile path. Ports, commands, environment, service names and build context are unchanged.
- Targeted installed-package import/CLI compatibility and source layout/navigation checks: 71 passed before the additional calibration-asset guard.
- Independent read-only compatibility review found no concrete issues.
- `git diff --check` passed. Research/data/experiment paths have no cleanup diff.

## Regression finding corrected

The first full native regression completed with 893 passed, 8 skipped, 1 xfailed, one failed test and four setup errors. All failures traced to the calibrated comparison demo resolving `data/` relative to its new demo directory. The lookup now resolves the original core package data directory; assets and model contents were not moved or changed. A direct installed-package asset guard was added. These initial failures are not counted as passing verification.

## Corrected installed-wheel regression

Fresh rebuilt wheel, native CPU rendering enabled: **938 passed, 8 skipped, 1 xfailed in 565.18 seconds**. No failures or setup errors remain. The source path override was disabled for pytest; CLI compatibility subprocesses inherited the installed-wheel target. Existing source-layout tests deliberately inspect source fixtures as before. Skips and the expected failure are not counted as passing tests.

## Browser regression

The canonical `ping_pong_sim.demos.closed_loop_demo` was started from the rebuilt installed wheel. All **23 browser checks passed** with no page errors, including continuous animation, pause/scrub/replay/speed, target editing, measured processing timeline, causal table-hit state, JSON export, physical target tolerance, outgoing RGB evidence and late-command rejection. The full-page screenshot was inspected. The test server was stopped after verification.

## Execution limits

Configuration validation is not a container build or run. This host has no Docker daemon; actual image build/run remains unverified. Root symlink aliases are intended for normal Linux/macOS Git checkouts; checkouts that disable symlinks must use canonical Dockerfile paths. Local browser verification does not establish rendering or runtime performance on another computer.
