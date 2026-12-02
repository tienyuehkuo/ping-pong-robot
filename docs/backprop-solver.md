# Reverse-mode inverse-flight solver

The existing finite-difference SLSQP implementation remains the default.
Select the experimental backend explicitly:

```python
config = SearchConfig(gradient_mode="backprop")
result = search_shot(launch_position, target, config=config)
```

## What changes

Only derivative calculation: SLSQP receives an explicit loss gradient and exact
Jacobians for the launch-speed/spin constraints. Bounds, normalization, seeds,
loss scales, coarse flight and finer acceptance replay stay unchanged. There is
no neural network, learning phase, new dependency or MuJoCo call in the search.

`flight_gradients.flight_loss_gradient` records RK4 intermediate states and then
applies analytical vector-Jacobian products in reverse. It returns derivatives
with respect to the three launch velocities, three launch spin components and
flight duration. The optimizer wrapper applies the existing input scaling.
The recording pass duplicates the coarse objective flight; this is included in
measured solver time, not hidden as free work.

For state step s_next = F(s,h), the backward pass propagates
`lambda_s = (dF/ds).T @ lambda_next` and accumulates `dL/dh`. Drag, capped/uncapped
Magnus lift, spin decay, all four RK4 stages and all existing goal types are
differentiated. No dense 9-by-9 step Jacobian is needed.

## Numerical scope and limitations

- Only the built-in provisional `Aerodynamics` and gravity-only (`None`) are
  supported. Other/literature aerodynamic backends raise ValueError before
  search; the finite-difference backend remains available for them.
- Step sizes match the existing predictor: full dt steps and one partial final
  step. Duration derivatives follow that local schedule, using its left
  derivative at an exact step boundary. This does not replace the flight model
  with a fixed-N approximation.
- Lift caps and near-zero guards use active-branch derivatives. Exactly zero
  transverse spin has zero local lift derivative inside the guard, so a search
  seeded at zero spin can be less responsive than a finite-difference probe
  that crosses the guard. No smoothing is applied to change the model.
- Squared direction error is nonsmooth at exact antiparallelism; magnitude
  error with a positive magnitude target is nonsmooth at zero magnitude.
  Deterministic zero gradient conventions are used there. They are not claims
  of differentiability or global convergence.
- Memory is proportional to trajectory length. No hard realtime guarantee:
  budgets are cooperative and an in-progress replay or backward pass can
  overrun a wall budget. Gradient calls are separately counted in
  `SearchResult.gradient_evaluations`; objective evaluation counts alone are
  not a fair cost comparison.
- This is a pure-flight controller benchmark, not arm/racket feasibility,
  collision planning or independent physical validation. Optional legacy
  geometry handling is untouched; no net objectives were added.

## Reproduce the comparison

From an environment with the package installed (in a source-only checkout,
set `PYTHONPATH=src` for the full pytest suite too, since one architecture test
spawns a fresh interpreter):

```sh
python -m pytest -q tests/test_flight_gradients.py tests/test_inverse_shot.py
python -m ping_pong_sim.experiments.benchmark_backprop --output reports/backprop.json
```

For a source checkout without installation, prefix the benchmark command with
`PYTHONPATH=src`. The benchmark uses seed 20261202, twelve cases (four placement,
four full-state, four conflicting targets), alternating backend order, three
repeats at 20 ms and 200 ms, plus one relaxed 2 s run per case/backend. Both
backends have one identical generated start, 60 maximum iterations and an
otherwise nonbinding 4000-objective-evaluation cap. This isolates equal wall
budgets rather than giving reverse mode uncharged derivative work. It does not
claim to reproduce the production default 32-evaluation/five-start setup.

Targets come from 0.25 ms flight integration. Accepted candidates are checked
again at 0.25 ms outside the timed search, using the original predictor rather
than the adjoint implementation. This checks numerical consistency, not an
independent physical model. Goal tolerances: 5 mm position, 0.05 m/s speed,
0.01 rad direction, 1 rad/s spin magnitude, 5 ms duration. Conflicting targets
request 30 m/s arrival speed and should not be pooled with feasible targets
when interpreting success. JSON includes per-run costs, errors, timings,
termination, objective/gradient counts, environment versions and aggregate
results. Raw runs are ignored artifacts in reports/.

Gradient correctness is tested against central differences and a gravity
closed-form oracle, including capped/uncapped lift and duration at/away from
step boundaries. Near-zero tests check finiteness and forward parity, not
finite-difference agreement across nonsmooth guards.

## Measured comparison (2026-12-02)

See [curated machine-readable results](reports/backprop-benchmark.json). This
is a small, seeded synthetic benchmark, not a broad performance guarantee.

At the **200 ms budget**, both implementations met all feasible targets in
24/24 runs (eight unique feasible cases, three repeats). Median solve times:

| Target category | Finite differences | Backprop | Ratio |
| --- | ---: | ---: | ---: |
| Placement + time | 179.1 ms | 57.4 ms | 3.12x |
| Full state + time | 159.5 ms | 99.5 ms | 1.60x |

At the **20 ms cooperative budget**, feasible target acceptance was 12/24
for finite differences and 16/24 for backprop. Both overran the nominal budget
in every run; backprop is not a hard-realtime solution. These repeats are not
24 independent targets. Neither solver met the conflicting targets.

With a relaxed **2 s budget**, both met all eight feasible targets. Placement
median runtime was 229.8 vs 50.8 ms; full-state median runtime was 158.3 vs
98.0 ms. Smaller terminal errors from the adjoint are numerical model-fitting
results, not evidence of micrometer physical placement accuracy.

A gradient-only microbenchmark was **4.76 ms finite differences vs 5.51 ms
backprop** (36 samples each): reverse mode is still slightly slower for one
gradient in this Python implementation. The end-to-end win comes from fewer
objective/replay evaluations and different, more accurate derivative-guided
steps, not from a demonstrated cheaper individual gradient. A more accurate
finite-difference configuration could change the comparison; the baseline
intentionally retains its existing eps=1e-5 setting.

Maximum scaled central-difference disagreement over the twelve benchmark
points was 5.96e-8, using max(abs(g-fd)/(1+abs(fd))). Separate unit tests use
nonzero residuals, analytical gravity checks and directional RHS derivatives.

Keep reverse mode opt-in pending larger, workload-specific testing.

## Verification

Full source-checkout regression command: `PYTHONPATH=src .venv/bin/python -m pytest -q`.
Result: **428 passed, 13 skipped, 1 expected failure** (194.80 s).
Skipped tests are not claimed as verified. Wheel/Docker execution was not tested;
the local virtual environment lacks pip/setuptools for a wheel build.
