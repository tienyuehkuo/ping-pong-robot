# Extensive fixed integration-step comparison

Predeclared held-out study: 5000 distinct targets, 15000 SLSQP/backprop solves. Search timesteps4/8/16ms only; no progressive schedule. No default solver change.

## Sampling
Four seeds20261220–20261223,1250 targets each. Standard generator includes2000placement,2000full-state,500edge and500deliberately conflicting targets. Every index40–49 modulo50 uses acceptance tolerances ten times tighter, without changing objective scales:1000tight targets including100conflicting;4000nominal including400conflicting. Feasible denominators3600nominal and900tight. Targets derive from0.25ms predictor trajectories; known witness velocity/spin is never supplied to search. Shared target-only ballistic warm start and requested spin, then at most one normal generated start. Initial decision vectors must match bit-for-bit per triple.

## Controls
Search cap2seconds,80iterations per start,2000objective evaluations. Acceptance verification1ms, separate independent0.25ms replay outside timing. Same tolerances and dynamics across variants; only search timestep differs. All runs retain failed targets in denominators. Four concurrent shard processes, each one BLAS thread; variant order rotates per target. This measures shared-host latency and cooperative deadline behavior, not isolated-hardware throughput or hard real-time guarantees. Numerical agreement with the same flight model is not physical validation. No MuJoCo access.

## Execution
Invoke `ping_pong_sim.experiments.flight.progressive_study` with `--fixed-only --tight-stress --count 1250 --seed SEED --output ROOT/shard-N`, once per seed. Each worker flushes every solve toJSONL and refuses to overwrite existing runs. Interrupted output is preserved; automatic resume is not supported in this runner. Use a fresh path for a rerun. Collect all worker exit codes before analyzing.

```sh
PYTHONPATH=src .venv/bin/python -m ping_pong_sim.experiments.flight.analyze_fixed_steps --root reports/fixed-step-5000-20261204
```

Analyzer refuses missing/partial triples, wrong total counts, duplicate seeds, mismatched source hashes or differing initial guesses. Reports success by tolerance profile, latency p50/p95/p99, paired speedup with target bootstrap interval, successful return within33.3ms, discordant successes, termination reasons, normalized goal-error quantiles, and discrepancy between fine and independently replayed goal errors (not vector-state distance). Preserve raw traces and every failed feasible result. Error scales remain unchanged: stress only tightens acceptance. Generated reports and raw data stay ignored.

## Outcome
All 15000 solves completed and all 5000 paired triples passed exact-start integrity checks. At16ms:4500/4500 feasible successes, including3600/3600 nominal and900/900 tenfold-tighter goals. At8ms:4500/4500. At4ms:4499/4500, with the sole miss terminating at its cooperative2s wall budget. This case (seed20261222,index56) passed all three isolated4ms reruns in696–709ms; all8ms/16ms diagnostic reruns also passed. Diagnostic results remain separate from the original dataset and do not replace its failure. All variants accepted0/500 conflicting goals; no configured-verification success failed independent replay.

Median/p95/p99 latency (shared-host,ms):4ms160.1/491.7/713.4;8ms103.9/320.8/530.9;16ms77.6/242.6/377.9. Median paired speedup16ms2.0349x (target bootstrap95%2.0267–2.0438), faster4440/4500;8ms1.5104x (1.5056–1.5154), faster4272/4500. Median objective evaluations27 for all methods: the gain comes without reducing the typical evaluation count.

Tenfold-tighter feasible cases retained the gain:16ms median83.6ms vs4ms175.2ms, paired2.0305x, all900passed. These include0.5mm position tolerance and0.5ms arrival-time tolerance. Fine-vs-independent discrepancies in individual goal-error values remained below0.000167 of tolerance across all methods; this is not a bound on full vector-state error.

Successful returns within33.3ms:4ms243/4500(5.4%),8ms408/4500(9.1%),16ms685/4500(15.2%). Faster search still does not provide reliable30FPS per-frame planning. Source and runner hashes are pinned in the four shard protocols; raw result root reports/fixed-step-5000-20261204.

Conclusion: the larger held-out test supports fixed16ms search with1ms verification for this synthetic model and tested tolerance range. It does not establish every target/tolerance, real hardware latency, contact accuracy or physical validity. Keep verification unchanged; defaults were not changed by this test request.
