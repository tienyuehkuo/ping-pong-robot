# Forward flight predictor (`forward_flight.py`)

`src/ping_pong_sim/forward_flight.py` provides a standalone, simulator-independent forward ball-flight predictor for Step 2 (inverse shot search) and Step 5 (state estimation). It has **zero MuJoCo or Gazebo imports** and shares only the pure-Python physical parameters and aerodynamic force laws (`Aerodynamics`, `PublishedAerodynamics`).

## What is implemented

- **State & geometry contracts:**
  - `BallState(position, velocity, spin, time=0.0)` — immutable SI world-frame state (`m`, `m/s`, `rad/s`, `s`).
  - `TableGeometry` — regulation ITTF table (`2.74 × 1.525 m`, `z = 0.76 m`) and net (`height = 0.1525 m`, `half_width = 0.90 m`) matching `playground.py`.
- **General 3D table bounce (`TableBounceModel`):**
  - Thin-shell rigid-body impulse rebound supporting arbitrary 3D spin (topspin, backspin, sidespin, axial spin), Coulomb friction clamping, and energy passivity. Default parameters (`e ≈ 0.8545`, `mu = 0.3`) match the nominal contact reference; custom bounce models (such as `InabaTableContact`) can be passed via `bounce_model`.
- **Single-shot RK4 integration with exact event localization (`simulate_flight`, `predict_states`):**
  - 4th-order Runge-Kutta integration for gravity-only (`aerodynamics=None`), `Aerodynamics`, or `PublishedAerodynamics`.
  - Chronological bisection refinement (`24` iterations) on net plane (`x = 0`), table contact plane (`z = surface_z + R`), optional target plane (`stop_at_x`), and floor contact (`z = floor_z + R`).
  - Supports both pre-bounce landing targets (`stop_on_bounce=True`) and multi-bounce rollouts (`stop_on_bounce=False`, `max_bounces >= 1`).
  - Returns clean `status="unsupported_regime"` when a bounded aerodynamic or contact model rejects an out-of-domain state.
- **Vectorized CPU batch rollout (`simulate_flight_batch`):**
  - Evaluates `N` candidate launches in parallel using vectorized NumPy RK4 with a single deferred vectorized bisection pass for net crossings and table landings.

## Verification (`tests/test_forward_flight.py`)

All 17 tests pass locally (54 passed, 2 opt-in render tests skipped across the fast suite):

1. **Analytical closed-form benchmarks & invariants:**
   - Gravity-only parabolic flight matches exact landing time/position/velocity to `< 1e-8`.
   - Pure quadratic drag matches exact straight-line closed form to `< 1e-7 m`.
   - Pure uncapped Magnus matches exact circular orbit to `< 1e-6 m`; exponential spin decay matches to `< 1e-9 rad/s`.
   - Fast RK4 derivative matches `Aerodynamics.wrench()` to `< 1e-13`; axial spin produces zero lift; 3D `TableBounceModel` passes 100 randomized energy-passivity checks.
2. **Timestep convergence (`dt = 1 ms` and `2 ms` vs `0.1 ms` reference):**
   - Across flat drive, heavy topspin loop (`600 rad/s`), backspin chop (`-500 rad/s`), high lob, and fast smash (`16 m/s`, `400 rad/s`): `dt = 1 ms` achieves `< 0.1 mm` landing position error, `< 1e-3 m/s` velocity error, and `< 0.1 rad/s` spin error; `dt = 2 ms` stays `< 0.5 mm`.
3. **Matched-model cross-check against 64 kHz MuJoCo (`playground.World`):**
   - Free-flight landings match 64 kHz MuJoCo within `< 2 mm` position, `< 0.03 m/s` velocity, `< 1 rad/s` spin, and `< 1 ms` flight time (observed `< 0.1 mm` on flat drive).
   - Post-bounce flight chaining agrees with 64 kHz MuJoCo within `< 10 mm` for near-rolling bounces.
   - *Observed model difference:* for high-slip oblique bounces, MuJoCo's compliant contact (`impratio=1`) produces lower effective tangential grip than a rigid-body Coulomb impulse at `mu = 0.3`. Keeping the bounce model parameterized allows either matching MuJoCo or testing deliberate model mismatch later.
4. **Literature model & legacy compatibility:**
   - `predict_states` with `PublishedAerodynamics(boundary_policy="published")` matches `empirical_calibration.predict()` to `< 1e-12 m`.
   - Out-of-domain inputs under `boundary_policy="strict"` cleanly return `status="unsupported_regime"`.
5. **CPU speed & edge cases (2026-11-30 on Linux x64 dev container):**
   - Single rollout (`dt = 1 ms`): **~3.0 ms/rollout**; (`dt = 2 ms`): **~1.7 ms/rollout**.
   - Vectorized batch of **1,000 rollouts** (`dt = 2 ms`, `max_time = 1.2 s`): **~280 ms total (~0.28 ms/rollout, ~3,575 rollouts/s)** on CPU, matching single-shot rollouts to `< 2e-5 m`.
   - Edge cases verified: net hits, out-of-bounds floor hits, upward launch from table surface, and invalid/NaN input rejection.
