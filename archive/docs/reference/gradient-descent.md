# Experimental fixed-rate projected gradient descent

SLSQP remains the default. Select the experiment explicitly:

~~~python
from ping_pong_sim.planning.inverse_shot import SearchConfig, search_shot

config = SearchConfig(
    optimizer="projected_gradient",
    gradient_mode="backprop",
    learning_rate=1e-4,
    starts=1,
    max_iterations=80,
    max_evaluations=200,
    wall_time_s=2.0,
)
result = search_shot(launch_position, target, config=config)
~~~

The example learning rate is an exploratory value, not a tuned recommendation.
The production default 20 ms wall budget is unchanged; the example deliberately
uses a relaxed budget for experimentation.

Each update subtracts learning_rate times the gradient in normalized coordinates:
velocity divided by max_speed, spin divided by max_spin, and flight time mapped
to [0, 1]. Velocity and spin are projected onto separate unit balls; time is
clipped to [0, 1]. This is ordinary fixed-rate projected gradient descent, not
Adam, momentum, line search, gradient normalization or an adaptive learning rate.
The projection is Euclidean in normalized coordinates, not in mixed physical
units. The loss scales therefore strongly affect suitable learning rates.

The current point's forward record supplies its backward pass. With a distinct
nonstationary update there is one new coarse forward evaluation; the next
iteration reuses that record. Initial seed corrections, finer verification of
promising candidates, and optional legacy geometry checks are extra forward
calculations. This does not promise one total trajectory per iteration.

Simulation resolution remains fixed throughout a solve. No gradual-resolution
schedule is included yet, so optimizer effects can be measured separately.
SLSQP and PGD share target scoring, seeds, physics, best-candidate selection,
verification, evaluation and cooperative wall-time budgets. PGD requires the
backprop backend and inherits its supported dynamics and nonsmooth-point limits.

A small projected gradient mapping (norm of the proposed displacement divided
by learning_rate, at most gradient_tolerance) ends a start as stationary. This
is not a target-success criterion: only verified errors within the requested
tolerances produce target_met. Both optimizers now stop the entire search at
the first valid, finer-replayed candidate meeting every active goal tolerance,
including a successful initial or warm-start seed. The termination reason is
`target_met`; remaining iterations and starts are skipped. Every active goal
must have an explicit tolerance; a missing tolerance retains best-effort
optimization. Success takes priority over a lower-loss candidate that misses
an individual tolerance. Verification uses only the internal flight predictor,
never MuJoCo. The iteration limit counts proposed updates; wall and evaluation
limits may interrupt a start. Fixed steps can increase loss or
oscillate; the returned shot is still the best verified candidate, not blindly
the final iterate. Unmet targets remain best_effort, not proof of infeasibility.

## Paired pilot experiment

~~~sh
PYTHONPATH=src .venv/bin/python -m ping_pong_sim.experiments.flight.benchmark_gradient_descent \
  --output reports/pgd-pilot --cases 20 --iterations 80 \
  --rates 1e-6 1e-5 1e-4
~~~

Uses identical generated starts/targets and common budgets for backprop SLSQP
and three fixed-rate PGD runs. Order rotates across targets after warmup.
Saves protocol/source hashes, raw iteration traces and summary JSON. Verification
uses 1 ms steps; an additional 0.25 ms numerical check happens outside timing.
This is synthetic pure flight, not independent physical or contact validation.
The learning-rate sweep is exploratory on these cases, not held-out tuning.
Single-run timing is not a confidence interval. Time-to-first-verified-hit
summaries exclude failures; always read them alongside success counts. The
0.25 ms final check and configured verification are separate reported outcomes.

### Historical pilot results (2026-12-03, before target early stopping)

These measurements used the previous continue-after-success policy, not the
current early-stop policy. They must not be presented as current solve timings.

Final implementation, seed 20261203, 20 targets (18 feasible, 2 conflicting),
80 maximum iterations per start, 2 s cooperative wall budget, no simultaneous
regression-test run. All methods used the same initial shots. Final 0.25 ms
numerical acceptance and median full solve times across the 18 feasible cases:

- SLSQP: 18/18; 107.35 ms.
- PGD, rate 1e-6: 15/18; 822.78 ms.
- PGD, rate 1e-5: 16/18; 586.47 ms.
- PGD, rate 1e-4: 7/18; 319.83 ms.

None accepted either conflicting target; no wall budgets were hit. PGD used
80 gradients and 81 objective evaluations per feasible case (medians), compared
with SLSQP's 9 gradients and 25.5 evaluations. Fewer candidate probes per
iteration did not translate to fewer calculations across the complete solve.

At rate 1e-5, median time to first configured-verification hit among successful
hits was 18.67 ms (16 hits), versus SLSQP's 31.25 ms (18 hits). These are different
success subsets and not evidence of a general speedup. Neither backend stopped
early at its first hit in this historical run. At rate 1e-6, configured
verification accepted 16 cases but the finer independent numerical check
accepted only 15, illustrating why
configured and independent acceptance are reported separately.

This small exploratory rate sweep does not establish the best optimizer or
learning rate. SLSQP remains the default; PGD remains available for experiments.
Raw protocol, hashes, traces and summary: reports/pgd-final-20261203/.
Full regression suite: 484 passed, 14 skipped, 1 expected failure; log:
reports/pgd-tests-20261203.log. Independent code review's large-finite-vector
projection issue was fixed with scaled norms and a regression test.
