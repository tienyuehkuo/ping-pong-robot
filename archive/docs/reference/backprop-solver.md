# Reverse-mode inverse-flight solver

The existing finite-difference SLSQP implementation remains the default.
Select the experimental backend explicitly:

```python
config = SearchConfig(gradient_mode="backprop")
result = search_shot(launch_position, target, config=config)
```

For the opt-in fixed-rate projected gradient-descent optimizer and a paired
learning-rate experiment, see [gradient-descent.md](gradient-descent.md).
SLSQP remains the default optimizer.

## What changes

Only derivative calculation: SLSQP receives an explicit loss gradient and exact
Jacobians for the launch-speed/spin constraints. Bounds, normalization, seeds,
loss scales, coarse flight and finer acceptance replay stay unchanged. There is
no neural network, learning phase, new dependency or MuJoCo call in the search.

`flight_gradients.flight_loss_gradient` records RK4 intermediate states and then
applies analytical vector-Jacobian products in reverse. It returns derivatives
with respect to the three launch velocities, three launch spin components and
flight duration. The optimizer wrapper applies the existing input scaling.
The slow standalone `_step_tape` implementation has been removed.
`predict_states(..., record=tapes)` now optionally retains working inside the
existing scalar `_rk4_step` kernel, without re-evaluating the RK4 stages or
changing the forward result. With recording omitted, no tape is allocated.
The gravity-only fast path retains a compact analytical-step record.
`record_flight` is only a wrapper around that same predictor, not a separate
integrator. The coarse objective uses it, retaining RK4 working for
`recorded_loss_gradient` instead of integrating the same flight again. Recording
is selected automatically by `gradient_mode="backprop"`; finite differences
continue to use the non-recording predictor. An exact-input, search-local LRU
shares forward records, objective scores/verification decisions and lazily
computed gradients for the eight most recent parameter vectors. Repeated
requests reuse both the derivative and completed objective evaluation. The
cache is discarded between searches, so targets, dynamics and integration
settings cannot leak across solves. Evicted points must be recomputed if revisited.
Memory is bounded by eight coarse-flight recordings, not the total evaluation
budget. Finer verification remains separate because it uses a different step
size; optional geometry replays and seed corrections are unchanged.

Historical timing studies below predate this reuse optimization and must not
be treated as measurements of the updated execution path. A source-version
comparison (backprop before versus backprop after, not finite differences) is
available with:

```sh
PYTHONPATH=src .venv/bin/python -m ping_pong_sim.experiments.flight.benchmark_forward_reuse --baseline-ref 3d24bbde6b4e0584c4244d68ba60aa1dd57701cf --per-seed 200 --output reports/forward-reuse-fast-1000-20261203
```

This reads the original solver, gradient and forward-kernel source from Git
without modifying the working checkout. Physical parameters and case generation
stay identical. The baseline retains its original non-recording kernel. Both
versions use the same seven variables, goals, initial guesses and SLSQP settings.
The five-seed study uses 1000 distinct targets, one alternating-order pair per
target, warmup, a generous 10 s cooperative ceiling, no full convergence traces,
and independent 0.25 ms numerical replay outside the timed solve. Protocol,
source hashes, raw per-run metrics and category summaries are saved in the
output directory. Timing percentiles describe variation across targets on one
host, not repeated-run confidence intervals or physical validation.

### Corrected optional fast-kernel recording: measurement (2026-12-03)

The replacement completed 1000 paired targets (2000 solves), with no exceptions
or time/evaluation-budget hits. This fresh comparison loads the original forward
kernel, gradient and solver from the pinned baseline, not the discarded recorder.
Median solve times (original → corrected):

- Placement (400): 89.73 → 82.76 ms.
- Full state (400): 168.02 → 167.66 ms.
- Edge cases (100): 193.85 → 180.46 ms.
- All 900 feasible targets: 130.91 → 127.27 ms; p90 320.65 → 297.50 ms.

The median per-target original/corrected speed ratio was 1.0511x across feasible
targets (4.86% less time for the median paired ratio), with 591/900 faster after
the change. This differs from the ratio of category medians: the full-state
median is nearly unchanged, despite a median paired speed ratio of 1.0373x.
Do not describe the change as a large or universal speedup. Single paired runs
per target on one host do not establish timing confidence intervals.

Both versions met all 900 feasible targets under the finer 0.25 ms numerical
check; neither met the 100 deliberately conflicting targets. All feasible pairs
had identical objective-evaluation counts; 898/900 had identical major-iteration
counts. Numerical outputs are close, not bit-identical across versions.
Conflicting runs remain best effort and may follow different optimizer paths.

Verification: full regression suite 470 passed, 14 skipped, 1 expected failure.
Tests assert bitwise forward-result equality with recording on/off, preservation
of the fast scalar kernel, gradient correctness, and reuse of forward records,
gradients and completed objective verifications. Old predictor fails all six
new optional-recording regression cases.

Evidence: `reports/forward-reuse-fast-1000-20261203/{protocol,summary}.json`,
`metrics.jsonl`, and `reports/fast-recording-tests-20261203.log`.

### Discarded slow implementation: historical measurement (2026-12-03)

The 1000-target paired run completed 2000 solves with zero exceptions or time/
evaluation-budget hits. Contrary to the intended speed improvement, the reuse
implementation regressed end-to-end latency. Median solve times (before → after):

- Placement (400 targets): 85.17 → 108.26 ms.
- Full state (400 targets): 162.06 → 208.41 ms.
- Edge cases (100 targets): 182.49 → 227.55 ms.
- All 900 feasible targets: 126.00 → 157.07 ms; p90 299.64 → 362.67 ms.

The median paired after/before time ratio on feasible targets is 1.256
(25.6% slower); only 28/900 feasible cases ran faster after the change.
Both versions met all 900 feasible targets on the independent finer numerical
replay. Neither met the 100 conflicting targets. Every feasible pair used
identical objective-evaluation and major-iteration counts. Numerical outputs
are close, not bit-identical. Conflicting cases can follow different optimizer
paths; line-search failures were 61 before versus 66 after.

Source inspection suggests why: the original objective uses the specialized
scalar `_rk4_step`, while recording uses `_step_tape` with small NumPy arrays.
The update records every coarse trial, including line-search trials that never
need a gradient. Eliminating the duplicate integration did not offset this
extra cost. This is a source-based explanation, not a measured profile of cost
shares. This implementation has been discarded and replaced by optional recording in
the original fast forward kernel. Its historical measurements above are retained
for provenance; they do not measure the replacement.

Evidence: `reports/forward-reuse-1000-20261203/summary.json` and `metrics.jsonl`,
with pinned baseline commit, both source hashes, configuration and raw results.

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
python -m pytest -q tests/unit/planning/test_flight_gradients.py tests/integration/simulation/test_inverse_shot.py
python -m ping_pong_sim.experiments.flight.benchmark_backprop --output reports/backprop.json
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

See [curated machine-readable results](../reports/backprop-benchmark.json). This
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

## Convergence trajectories (not endpoint summaries)

Run `PYTHONPATH=src .venv/bin/python -m ping_pong_sim.experiments.flight.convergence_backprop --output reports/convergence`.
This records all objective evaluations and SLSQP major-iteration callbacks on
all twelve benchmark cases, one run per backend, with a relaxed 5 s ceiling,
60 iterations and 4000 objective evaluations. Identical first guesses and
initial losses are asserted. No historical curves are inferred from endpoint
statistics. This new tracing experiment is separate from the repeated timing
benchmark above.

The optional `trace=[]` keyword on `search_shot` and `search_relative_flight`
records elapsed milliseconds, objective/gradient counts, major iteration,
current coarse loss, best retained fine-replay loss/errors and normalized
parameters. Iteration callbacks only look up already evaluated losses; they
never run new predictions. Tests confirm traced/untraced searches have identical
objective counts, gradient counts and outputs under generous budgets.

Outputs: `traces.json`, `convergence-overview.png` (loss vs iteration, evaluation
and time for cases 0/1/2), and `convergence-all-cases.png` (every case vs time).
Pillow is already a project dependency. Plotted curves are stepwise best-so-far
retained fine-replay loss, not the nonmonotone current SLSQP iterate loss. The
latter is also retained in raw traces. Dots are final recorded points; no
continuation beyond optimizer termination is invented. Log axes adapt per row
in the overview and per case in the appendix; loss below 1e-14 is clipped to
the display floor. Tracing overhead is included in elapsed time.

[Convergence summary](../reports/backprop-convergence.json) records actual solver
termination messages and first crossing of loss <= 1e-8, an illustrative
convergence threshold, not physical accuracy or a target acceptance criterion.
All eight feasible backprop cases crossed it; none of the finite-difference
cases did within these settings. This threshold is descriptive, chosen after
observing the traces, not a preregistered success metric. In case 6, old SLSQP
hit its 60-iteration limit at 4.14e-5 loss, while backprop finished in 6
iterations at 3.67e-12. In case 1 both used 11 iterations, but old used 112
objective evaluations vs 34 new and plateaued near 1.11e-6 vs 1.36e-11.
Backprop does not always use fewer major iterations: case 4 used 10 vs 7,
while achieving a much smaller residual. Conflicting cases generally stalled
with line-search failures, not successful target convergence.

Focused verification after adding passive traces: 56 tests passed. The earlier
428-test full-suite result predates this tracing-only change.

## Expanded convergence-study protocol

The twelve-case comparison is preliminary. The expanded study entry point is
`python -m ping_pong_sim.experiments.flight.convergence_study --per-seed 200 --output reports/convergence-1000`.
It generates **1000 distinct targets**: 400 placement, 400 full-state, 100
conflicting and 100 edge cases, split evenly across seeds 20261203 through
20261207. Each case gets exactly one paired run; repetitions are not counted
as new cases. Case generation uses an independent SeedSequence([seed,index]).

The source velocity magnitude is 2–15 m/s normally, spin magnitude 5–400 rad/s,
flight duration 0.08–0.75 s, arbitrary yaw and varied elevations and launch
positions. Five edge regimes contribute 20 targets each: zero spin, axial
spin, 800 rad/s transverse spin (capped lift), 19 m/s launch speed and
0.08 m/s initial speed. Source states respect the solver bounds and generate
feasible targets under the predictor. Conflicting targets instead request
30 m/s arrival speed. This is stratified synthetic coverage, not a measured
physical deployment distribution or external validation dataset.

Both solvers use identical initial guesses (asserted), one start, 80 major
iterations, 2000 objective evaluations and a cooperative 2 s ceiling. Order
alternates. A 50-case pilot and explicit runs of all five edge regimes precede
the expanded run. Solver exceptions are retained as failures and cause a
nonzero study exit rather than silently disappearing. Time, evaluation and
iteration limits and line-search failures are counted separately. No old
benchmark timing statistics should be pooled with this new protocol.

Before running, relative-loss thresholds were fixed at 1e-2, 1e-4 and 1e-6
of the initial retained loss. The protocol is saved to protocol.json before
measurements begin. Reference targets and final independent numerical replay
use dt=0.25 ms. Normalization uses initial retained fine-replay loss, or the
first coarse loss if no initial candidate passes verification. Loss is still
the sum of squared scaled goal errors, not a physical accuracy measure.

Raw event traces are checkpointed in traces.jsonl.gz and compact per-case
metrics in metrics.jsonl. progress.json counts completed pairs. summary.json
contains category-specific 10th/50th/90th-percentile convergence arrays versus
iterations, objective calls and time. Stopped solutions are held constant in
these arrays; unsuccessful cases are not dropped. Bands show case variation,
not confidence intervals, and do not imply that stopped solvers keep computing.

After collection, run `python -m ping_pong_sim.experiments.flight.convergence_study_report --input reports/convergence-1000`
for cumulative threshold-attainment plots. Unreached thresholds and exceptions
stay in each denominator. Conflicting targets remain a separate stratum.
Timing includes trace overhead; this single-host experiment is not a timing
confidence study. Aggregate image output is ensemble-convergence.png, and
threshold-attainment.png shows fractions reaching each reduction by budget.

## Expanded study results (1000 distinct targets / 2000 solves)

The expanded run completed all pairs with zero solver exceptions.
[Curated results and source/raw-trace hashes](../reports/backprop-convergence-1000.json)
retain category-specific counts, thresholds and termination details.

Among 900 feasible targets, independent finer numerical replay accepted
889 old-solver solutions and 900 backprop solutions. Neither solver met any
of the 100 conflicting targets. Relative loss reduction of 1e-2 was reached
by 796/900 old vs 894/900 new; 1e-4 by 532/900 vs 871/900; 1e-6 by
76/900 vs 841/900. Relative-loss convergence and target acceptance are
different criteria: an already-accurate seed can meet target tolerances
without achieving a large relative reduction.

| Category | n | Old median iterations | New median iterations | Old median evaluations | New median evaluations |
| --- | ---: | ---: | ---: | ---: | ---: |
| Placement | 400 | 51.5 | 7 | 825 | 16 |
| Full state | 400 | 10.5 | 11 | 113 | 33 |
| Edge | 100 | 11 | 10 | 118.5 | 32 |
| Conflicting | 100 | 31 | 31 | 308.5 | 81 |

The old solver hit time budgets in 107 feasible cases and iteration limits
in 112 feasible cases; backprop had neither type of limit on feasible cases.
Those stop conditions do not automatically mean target tolerances were missed.
On conflicting cases, 61 line-search failures occurred with each solver,
and iteration limits occurred in 5 old vs 1 new. Final losses on conflicting
cases were not uniformly better with backprop: 5 new wins, 18 old wins and
77 within 1%, using a descriptive 1% final-loss difference criterion.
On feasible cases the new loss was over 1% lower in 899/900; the old loss was
lower in one full-state case. This is not a claim of universal dominance.

The ensemble plot shows median and 10th–90th percentile bands over cases,
with stopped results held constant. The attainment plot keeps unreached
thresholds in the denominator. Iteration threshold crossings are derived
from actual SLSQP callbacks, not the previous iteration counter recorded
during objective evaluations. The derived metrics were recomputed from
unchanged raw traces to enforce this convention; original raw run records
are preserved, and time/evaluation threshold crossings are unchanged.

Verification after this reporting change: **61 focused tests passed**, covering
generator/accounting, gradients and inverse-solver behavior. The earlier full-suite
result predates the experiment-only additions. All results remain limited
to the provisional aerodynamic predictor, one start and this synthetic
sampling protocol, not physical validation or other aerodynamic backends.
