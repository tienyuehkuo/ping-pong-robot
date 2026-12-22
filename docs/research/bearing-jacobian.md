# Explicit bearing-estimator Jacobian experiment

The opt-in backend is selected with `estimate(observations, jacobian="sensitivity")`.
The default remains `jacobian="finite_difference"`. No initialization, bounds,
losses, solver budgets, flight model, or sensor information were changed.

## Implementation

`flight_sensitivities.predict_position_sensitivities` propagates the 9-by-9
initial-state sensitivity through the same discrete RK4 steps as the forward
predictor. It uses the shared scalar forward kernel's recorded stage states;
there is no second or surrogate world model. All observation timestamps,
including partial integration steps, are differentiated on their fixed schedule.
The bearing residual Jacobian applies the derivative of position normalization.
An optional correlated Gaussian position prior adds its Cholesky-whitened
position Jacobian. SciPy retains ownership of robust-loss weighting.

At the Magnus cap, the derivative uses the unsaturated side; there is no unique
two-sided derivative at the kink. At zero/axial spin the sensitivity uses the
smooth unsaturated physical limit, not the literal derivative of the tiny
cross-norm numerical dead zone. Near the 1e-12 guards, exact finite-difference
agreement across branch transitions is not promised. Disabled lift has zero
spin-to-position sensitivity. Only the exact built-in Aerodynamics type is
supported by the new backend. The existing reverse-mode return-hit solver was
not changed; the new path needs a full multi-observation residual Jacobian.

Function and Jacobian calls use separate rollouts (no hidden claim of one
integration for both). Diagnostics use the selected geometric Jacobian. Reported
rollout counters exclude the cheap gravity-only seed and count sensitivity
rollouts separately: one sensitivity rollout is substantially more expensive
than one ordinary rollout. Runtime includes initialization and diagnostics but
excludes future prediction and import startup.

## Reproduce

From an installed package, or the repository's src directory:

    python -m ping_pong_sim.experiments.bearing.bearing_jacobian --cases 20 --output ../reports/bearing-jacobian-20261207-20.json

From the repository root:

    python -m pytest tests/unit/estimation/test_flight_sensitivities.py tests/unit/estimation/test_bearing_aero.py tests/unit/estimation/test_bearing_flight.py tests/unit/planning/test_flight_gradients.py tests/integration/demos/test_bearing_demo.py -q

Each seeded initial state is tested with 100 ms / 7 observations and 500 ms /
16 observations, with zero or 0.001-radian tangent noise. Both Jacobian methods
receive identical observations, no position prior, the same seed procedure and
100 evaluations per optimization stage. Execution order alternates by case.
Prediction error is evaluated 200 ms after the last observation. All warnings
and failures remain in raw rows. Accuracy percentiles are conditional on a
returned estimate; within-10-cm counts use all requested cases. These conditions
are not the same flight distribution as the older independent-MuJoCo demo.

The synthetic generator shares the flight model with the estimator. This
isolates inversion and derivative behavior; it is not physical, independent
MuJoCo, image-detector, or real-camera validation. No browser/Docker changes or
real-time claim are made. Raw generated reports stay in ignored reports/.

## Measured result (2026-12-07)

Final isolated run: seed 20261207, 20 flights per condition, 160 fits total.
Small host-specific experiment, not a statistical or real-time guarantee.
The initial 3-case matrix-heavy implementation was slower than finite differences;
scalar coefficient assembly reduced the Python/NumPy overhead before this run.

| Window / noise | Median fit ms, FD → sensitivity | P95 fit ms, FD → sensitivity | Within 10 cm, FD → sensitivity |
|---|---|---|---|
| 100 ms / exact | 212.6 → 135.4 | 281.7 → 218.4 | 3/20 → 4/20 |
| 100 ms / 0.001 rad | 385.7 → 233.9 | 513.5 → 310.0 | 0/20 → 0/20 |
| 500 ms / exact | 314.4 → 267.9 | 630.1 → 527.6 | 20/20 → 20/20 |
| 500 ms / 0.001 rad | 463.8 → 354.6 | 1052.4 → 842.5 | 11/20 → 11/20 |

The noisy long-window median future error is effectively unchanged: 7.7566 cm
versus 7.7561 cm (p95 about 36 cm for both). For noisy short windows,
finite differences returned 20/20 estimates, but sensitivities returned 18/20:
cases 0 and 13 were rejected by the existing positive-range ray check. Their
candidate trajectories included observations behind the observer. Conditional
median errors of 3.43 m versus 3.12 m therefore do NOT establish an accuracy gain.
The failed runs remain included in timing statistics; their early rejection can
also influence runtime comparisons. Median rollout counts for this condition
were 1571 versus 344.5 (the latter conditional on returned fits).

**Conclusion:** after kernel optimization, explicit derivatives reduce median
runtime in these conditions, but do not fix reliability; the short noisy case
also has a rejection regression. Keep the new backend opt-in. Next isolate
initialization/local minima and weak depth/spin constraints, not just derivatives.

The focused regression suite passed 117 tests with one optional rendering test
skipped. Derivative tests cover zero/axial spin, unsaturated and saturated lift,
both sides of the cap, the selected one-sided derivative at the cap, partial
steps and shifted epochs, projection, correlated position priors and disabled
lift. No full project suite, Docker or browser acceptance run was performed.

Curated numeric summary: [bearing-jacobian-summary.json](../reports/bearing-jacobian-summary.json).
Raw pilot, initial and isolated runs are retained locally at
reports/bearing-jacobian-pilot-20261207.json,
reports/bearing-jacobian-20261207-20.json and
reports/bearing-jacobian-20261207-20-serial.json respectively.
