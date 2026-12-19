# Clean-room reproduction trial report

- Start: 2026-12-19 UTC (work began; exact clock timestamp recorded by environment logs, not retained here).
- End / elapsed: pending verification.
- Assistance/interventions: no human intervention. Independent implementation from task specification only. No other branches, worktrees, project history, prior project source, project memory/wiki, old implementation or prior test outputs were inspected. The assigned directory began empty except Git metadata. No accidental exposure known.
- Branch: `experiment/ai-core-rebuild`.

## Delivered

Installable Python package and Compose/browser launch scaffolding: `pyproject.toml`, `Dockerfile`, `compose.yaml`, `pingpong_core/`, `README.md`, `tests/test_core.py`. Simulation output path is `runs/latest/`; run outputs include rendered JPEG frames, `animation.gif`, and `result.json`.

## Verification ledger

Pending actual install, test and simulation execution. Do not treat unrun checks as passing. Claims to record after execution: MuJoCo native render/step, pytest results, endpoint/browser availability, output frame count and measured wall time. Physical rally success and any requirements not directly verified are unverified.

## Deviations and limitations

This is a scoped prototype and does **not** meet the full task specification. In particular: no live browser camera streaming; four rendered views are presently passed into shared lanes rather than genuinely independent side-specific stereo calibration; bearing projection/triangulation is a rough approximation; flight fitting is short-window linearized (not a drag/Magnus nonlinear fit); no solver-lane concurrency/snapshot causality or computed command delays; no executable bounce/contact return planner; racket motion is a prescribed smooth ready oscillation, not controller-driven C2 hit/preparation/recovery scheduling; no successful autonomous rally is established; no attached arm meshes in rendered playback (IK is separate illustrative helper, without equivalent wrist/base alternatives, singularity-aware IK guarantees or dynamic limit histories); browser overlays and arm diagnostics are not implemented; tests are only narrow utility tests, not the required end-to-end acceptance suite. Estimated spin is explicitly zero/weakly observable. This does not claim physical accuracy, reliable scoring, or real-time throughput.

## Results

Pending.
