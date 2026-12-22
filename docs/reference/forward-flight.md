# Forward flight predictor (`forward_flight.py`)

`src/ping_pong_sim/physics/forward_flight.py` provides a standalone, simulator-independent forward ball-flight predictor for Step 2 (inverse shot search) and Step 5 (state estimation). It has **zero MuJoCo or Gazebo imports** and shares only the pure-Python physical parameters and aerodynamic force laws (`Aerodynamics`, `PublishedAerodynamics`).

## What is implemented

- **State & geometry contracts:**
  - `BallState(position, velocity, spin, time=0.0)` — immutable SI world-frame state (`m`, `m/s`, `rad/s`, `s`).
  - `TableGeometry` — regulation ITTF table (`2.74 × 1.525 m`, `z = 0.76 m`) and net (`height = 0.1525 m`, `half_width = 0.90 m`) matching `playground.py`.
- **General 3D table bounce (`TableBounceModel`):**
  - Thin-shell rigid-body impulse rebound supporting arbitrary 3D spin (topspin, backspin, sidespin, axial spin), Coulomb friction clamping, and energy passivity. Default parameters (`e ≈ 0.8545`, `mu = 0.3`) approximate the nominal normal-contact reference, not the full MuJoCo tangential contact response; custom bounce models (such as `InabaTableContact`) can be passed via `bounce_model`.
- **Single-shot RK4 integration with numerically refined event localization (`simulate_flight`, `predict_states`):**
  - 4th-order Runge-Kutta integration for gravity-only (`aerodynamics=None`), `Aerodynamics`, or `PublishedAerodynamics`.
  - Numerical chronological bisection refinement (`24` iterations) on net plane (`x = 0`), table contact plane (`z = surface_z + R`), optional target plane (`stop_at_x`), and floor contact (`z = floor_z + R`).
  - Supports both pre-bounce landing targets (`stop_on_bounce=True`) and multi-bounce rollouts (`stop_on_bounce=False`, `max_bounces >= 1`).
  - Returns clean `status="unsupported_regime"` when a bounded aerodynamic or contact model rejects an out-of-domain state.
- **Vectorized CPU batch rollout (`simulate_flight_batch`):**
  - Evaluates `N` candidate launches in parallel using vectorized NumPy RK4 with a single deferred vectorized bisection pass for net crossings and table landings.

## Verification (`tests/integration/simulation/test_forward_flight.py`)

The original 17-test suite is supplemented by boundary regressions and an explicit expected failure for high-slip bounce mismatch. See the latest test command rather than treating historical counts as an acceptance gate:

1. **Analytical closed-form benchmarks & invariants:**
   - Gravity-only parabolic flight matches exact landing time/position/velocity to `< 1e-8`.
   - Pure quadratic drag matches exact straight-line closed form to `< 1e-7 m`.
   - Pure uncapped Magnus matches analytical circular orbit to `< 1e-6 m`; exponential spin decay matches to `< 1e-9 rad/s`.
   - Fast RK4 derivative matches `Aerodynamics.wrench()` to `< 1e-13`; axial spin produces zero lift; 3D `TableBounceModel` passes 100 randomized energy-passivity checks.
2. **Timestep convergence (`dt = 1 ms` and `2 ms` vs `0.1 ms` reference):**
   - Across flat drive, heavy topspin loop (`600 rad/s`), backspin chop (`-500 rad/s`), high lob, and fast smash (`16 m/s`, `400 rad/s`): `dt = 1 ms` achieves `< 0.1 mm` landing position error, `< 1e-3 m/s` velocity error, and `< 0.1 rad/s` spin error; `dt = 2 ms` stays `< 0.5 mm`.
3. **Matched-model cross-check against 64 kHz MuJoCo (`playground.World`):**
   - Free-flight landings match 64 kHz MuJoCo within `< 2 mm` position, `< 0.03 m/s` velocity, `< 1 rad/s` spin, and `< 1 ms` flight time (observed `< 0.1 mm` on flat drive).
   - Post-bounce flight chaining agrees with 64 kHz MuJoCo within `< 10 mm` for near-rolling bounces.
   - *Observed model difference:* for high-slip oblique bounces, The current MuJoCo compliant-contact configuration produces lower effective tangential grip than a rigid-body Coulomb impulse at `mu = 0.3`. Keeping the bounce model parameterized allows either matching MuJoCo or testing deliberate model mismatch later.
4. **Literature model & legacy compatibility:**
   - `predict_states` with `PublishedAerodynamics(boundary_policy="published")` matches `empirical_calibration.predict()` to `< 1e-12 m`.
   - Out-of-domain inputs under `boundary_policy="strict"` cleanly return `status="unsupported_regime"`.
5. **CPU speed & edge cases (2026-11-30 on Linux x64 dev container):**
   - Single rollout (`dt = 1 ms`): **~3.0 ms/rollout**; (`dt = 2 ms`): **~1.7 ms/rollout**.
   - Vectorized batch of **1,000 rollouts** (`dt = 2 ms`, `max_time = 1.2 s`): **~280 ms total (~0.28 ms/rollout, ~3,575 rollouts/s)** on CPU, matching single-shot rollouts to `< 2e-5 m`.
   - Edge cases verified: net hits, out-of-bounds floor hits, upward launch from table surface, and invalid/NaN input rejection.


## Acceptance status and limitations

**Provisional use: isolated free-flight prediction only.** The numerical tests
support developing between-contact state prediction and collision-free inverse
shot search, not declaring the complete engineering gate passed. Numerical
limits in tests are regression thresholds, not user-approved shot accuracy or
real-time requirements. Only the declared cases and horizons were checked.

**Across-bounce matching is not accepted.** The original high-slip case
(position [-.85,.30,1.05], velocity [5.5,0,1.2], spin [0,120,0], target x=1.2)
is retained as a strict expected-failure regression. The observed outgoing
velocity difference was approximately 0.56 m/s. A near-rolling case passing
does not resolve that mismatch. Its solver-level cause has not been established;
no claim that a particular MuJoCo parameter alone explains it is warranted.

**Geometry is approximate.** Net classification evaluates clearance at x=0;
it ignores finite net thickness and detailed sphere/edge contacts. Batch rollouts
flag net hits but continue hypothetical flight without a net response. They stop
at the table-height plane even outside the table footprint; inspect on_table.
These functions do not certify legal shots. Event times are numerical roots,
not mathematically exact physical events. Grazing/tangential crossings and
multiple crossings hidden within one integration step are not generally resolved.

**Independence:** the predictor imports no MuJoCo, but the distribution's
pyproject.toml still requires it. The audit imports MuJoCo only for comparisons.
Shared force-law agreement cannot prove physical realism; the legacy predictor
comparison is numerical consistency, not a new held-out empirical validation.

**Known remaining boundary limitations:** event cooldown and simultaneous-event
semantics need broader coverage; complete arbitrary-geometry collisions and
settling/rolling contact are outside the verified scope. Do not treat the
current bounce or net model as a trusted downstream prerequisite.

## Reproduce the audit

From the repository root:

    PYTHONPATH=src .venv/bin/python -m ping_pong_sim.experiments.flight.forward_flight_audit --output results/forward-flight-audit.json
    .venv/bin/python -m pytest -q tests/integration/simulation/test_forward_flight.py

The audit uses a fixed seed, 48 varied free-flight states at 2.5–30 m/s and
0–1000 rad/s (not a claim about typical empirical distributions), a 100 ms
horizon, 2 ms vs 0.1 ms steps, and the existing generic RK4/wrench implementation.
It compares 12 states with the 64 kHz MuJoCo world while rejecting unexpected
contacts. It records raw errors, source SHA256, Git revision, environment, and
three batch timing samples after warmup. The checked-in JSON is an evidence
snapshot, not a universal acceptance certificate. Shared-host timings may vary
or be affected by concurrent work; rerun in isolation on target hardware before
choosing a latency budget. No simulator settings are modified by this audit.

### Recorded audit snapshot (2026-11-30)

- 48 isolated free-flight cases, 100 ms horizon: maximum 2 ms vs 0.1 ms
  position difference 1.10e-7 m; velocity difference 1.14e-6 m/s.
- 12 contact-free 64 kHz MuJoCo comparisons: maximum position difference
  6.34e-5 m (0.064 mm); velocity difference 1.97e-4 m/s.
- 1,000-candidate batch wall times after warmup: 0.268, 0.274, 0.290 s.
- Regression command covering forward flight, playground, literature,
  contacts, empirical calibration, and demo server: 62 passed, 2 skipped
  (opt-in render), 1 expected failure (the unresolved high-slip bounce).

These are observed results on this development host, not general error bounds.
The snapshot includes source hashes because the audit was run against uncommitted
hardening changes; its Git revision identifies the parent revision, not those
changes by itself. No claim about physical-world validation follows from it.
