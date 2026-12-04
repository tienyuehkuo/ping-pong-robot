# Extensive fixed integration-step comparison

Predeclared held-out study: 5000 distinct targets, 15000 SLSQP/backprop solves. Search timesteps4/8/16ms only; no progressive schedule. No default solver change.

## Sampling
Four seeds20261220–20261223,1250 targets each. Standard generator includes2000placement,2000full-state,500edge and500deliberately conflicting targets. Every index40–49 modulo50 uses acceptance tolerances ten times tighter, without changing objective scales:1000tight targets including100conflicting;4000nominal including400conflicting. Feasible denominators3600nominal and900tight. Targets derive from0.25ms predictor trajectories; known witness velocity/spin is never supplied to search. Shared target-only ballistic warm start and requested spin, then at most one normal generated start. Initial decision vectors must match bit-for-bit per triple.

## Controls
Search cap2seconds,80iterations per start,2000objective evaluations. Acceptance verification1ms, separate independent0.25ms replay outside timing. Same tolerances and dynamics across variants; only search timestep differs. All runs retain failed targets in denominators. Four concurrent shard processes, each one BLAS thread; variant order rotates per target. This measures shared-host latency and cooperative deadline behavior, not isolated-hardware throughput or hard real-time guarantees. Numerical agreement with the same flight model is not physical validation. No MuJoCo access.

## Execution
Invoke `ping_pong_sim.experiments.progressive_study` with `--fixed-only --tight-stress --count 1250 --seed SEED --output ROOT/shard-N`, once per seed. Each worker flushes every solve toJSONL and refuses to overwrite existing runs. Interrupted output is preserved; automatic resume is not supported in this runner. Use a fresh path for a rerun. Collect all worker exit codes before analyzing.

```sh
PYTHONPATH=src .venv/bin/python -m ping_pong_sim.experiments.analyze_fixed_steps --root reports/fixed-step-5000-20261204
```

Analyzer refuses missing/partial triples, wrong total counts, duplicate seeds, mismatched source hashes or differing initial guesses. Reports success by tolerance profile, latency p50/p95/p99, paired speedup with target bootstrap interval, successful return within33.3ms, discordant successes, termination reasons, normalized goal-error quantiles, and discrepancy between fine and independently replayed goal errors (not vector-state distance). Preserve raw traces and every failed feasible result. Error scales remain unchanged: stress only tightens acceptance. Generated reports and raw data stay ignored; curate findings here after completion.
