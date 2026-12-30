# Paired stopping-policy study

Compare the exact pre-early-stop implementation with the updated solver on
5,000 distinct deterministic targets, using both backprop SLSQP and fixed-rate
projected gradient descent (learning rate 1e-5). The four variants share targets,
initial guesses, constraints, physics, resolutions, and limits. This is a
synthetic collision-free numerical experiment; it does not use MuJoCo.

## Scope fixed before execution

- Seeds: 20261203 through 20261207, 1,000 indices per seed (not repetitions of
  the same 20 targets). Each target receives four solves: 20,000 total runs.
- Cohorts: 2,000 placement, 2,000 full-state, 500 edge, 500 deliberately
  conflicting targets. Feasible-target rates use 4,500 as denominator;
  conflicting acceptance is reported separately, not mixed into success rates.
- Reuse `convergence_study.make_case`. Reference launch witnesses generate the
  requests, but are not disclosed as warm starts or solver inputs.
- 80 iterations/start, 2,000 objective calls, one start, 2 s cooperative limit.
  This deliberately preserves the preceding exploratory benchmark protocol;
  it is not a test of the production 20 ms configuration.
- Search integration 4 ms, internal candidate verification 1 ms. A separate
  0.25 ms internal-predictor replay after each solve determines numerical
  acceptance, and is outside the timed solve. It never feeds back into search.
- Keep PGD rate fixed; do not tune on the 5,000 results.
- Four independent shard processes; variants are sequential within a target,
  with rotating order within each shard. BLAS threads are limited to one.
  Host contention still affects absolute latency and cooperative timeouts.

## Reproduction

Keep the existing Git checkout and use a shared detached worktree for the old
revision, rather than replacing files in the current checkout:

~~~sh
git worktree add --detach ../ping-pong-robot-before-stop 71d63c6
~~~

The study runner is `python -m ping_pong_sim.experiments.flight.benchmark_stop_policy`;
consult `--help` for sharding, checkpoint-resume and baseline-source arguments.
Each shard writes raw per-variant rows, protocol/source hashes, progress and
completion receipts in its own output directory. Existing rows must never be
overwritten or silently resumed under a different protocol.

Analyze only when all 20,000 rows exist and pairing/uniqueness checks pass:

~~~sh
PYTHONPATH=src .venv/bin/python -m ping_pong_sim.experiments.flight.analyze_stop_policy \
  --input reports/stop-policy-5000 --expected-targets 5000
~~~

Outputs: `analysis.json`, `report.md`, `runs.csv`, `overview.png` and
`failure-analysis.png`, alongside raw `shard-*/metrics.jsonl`. The optional
`--partial` analyzer mode is for explicitly incomplete progress inspection;
it is never proof the requested 5,000-target study is complete.

## Analysis rules

Report success counts alongside latency median, p90/p95/p99, evaluations,
termination reasons, and success returned within deadlines. A fast failed solve
is not a successful fast solve; failure cases remain in denominators. For each
optimizer, report paired before-only / after-only / both / neither successes,
plus median per-target speedup and target-bootstrap intervals. Separate
configured acceptance from finer-replay acceptance; report boundary mismatches
rather than concealing them. Inspect target-type, edge-subtype and missed-goal
patterns. Multiple missed-goal counts can overlap for one failed target.

Wilson intervals summarize synthetic-target proportions. Bootstrap intervals
resample targets, not repeated timings. This single-run-per-variant design
cannot establish timing repeatability, physical accuracy, feasibility of robot
contacts, or global optimizer convergence. Preserve raw errors and exceptions.

All output artifacts remain in ignored reports/; only the reusable experiment,
tests and documentation belong in Git. The study never changes solver behavior.
