# Progressive flight-integration experiment

Opt-in only; default fixed-step search is unchanged. No MuJoCo is imported or called.

```python
config = SearchConfig(gradient_mode="backprop",
    timestep_schedule=(.016, .008, .004, .002),
    refinement_tolerance_multiplier=4.0)
```

An empty tuple uses the existing `dt`. Nonempty schedules must strictly decrease, with every step larger than `verify_dt`. A feasible coarse candidate within four times EVERY explicit goal tolerance triggers a restart from that candidate at the next finer timestep. Missing tolerances disable proximity-triggered refinement. If an optimizer finishes without success, refine from the best verified candidate (or its final iterate if no verified candidate exists). Recordings, gradients and coarse loss caches are cleared on every stage transition. Later generated starts retain the achieved fine stage.

Fine verification still uses `verify_dt` and existing replay-consistency/direction/feasibility checks. Meeting all actual tolerances exits immediately at ANY stage; forcing extra refinement after success would contradict the requested stopping policy. The wall/evaluation budgets cover all stages and starts, and progressive mode additionally shares its iteration budget across them. Fixed mode preserves historical per-start iteration behavior. Budgets are cooperative, not hard deadlines.

## Reproducible exploratory pilot

```sh
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m ping_pong_sim.experiments.progressive_study --output reports/progressive-pilot-20261204 --count 200
```

Three SLSQP/backprop variants: fixed 4ms, 16→8→4→2ms, and 8→4→2ms; all verify at 1ms. New seed 20261214; same target-only ballistic warm start and requested spin for all variants, followed by the normal single generated start if needed. No witness launch velocity/spin supplied. Variant ordering rotates per target, single process, one BLAS thread. Search cap 2 seconds, 2000 evaluations, 80 iterations. Success independently recomputed at 0.25ms outside timed solve. Conflicting cases excluded from feasible denominator but explicitly counted; failed feasible cases remain in latency and deadline denominators.

## Pilot outcome (200 distinct targets / 600 solves)

All three variants passed independent tolerances on all 180 feasible targets and accepted none of the 20 conflicting targets. No configured-verification success failed smaller-step replay. Initial decision vectors matched exactly in every triple.

- Fixed 4ms: median 161.1ms, p95 446.7ms, median 27 evaluations; 10/180 successful returns within 33.3ms.
- 16→8→4→2ms: median 195.2ms, p95 505.9ms, median 39 evaluations; 9/180 within 33.3ms. Median paired baseline/new speed ratio 0.771 (target bootstrap 95% interval 0.720–0.811).
- 8→4→2ms: median 216.1ms, p95 566.9ms, median 39 evaluations; 8/180 within 33.3ms. Median paired ratio 0.697 (0.664–0.723).

This implementation did not improve performance. The 16ms schedule was faster in only 43/180 pairs; the 8ms schedule in 36/180. Near-tolerance triggers produced 471 and 318 stage transitions, respectively, with most solves proceeding to 2ms. Identical proximity thresholds at every stage can cause immediate successive refinement without intermediate optimization. Fine replay overhead and discarded optimizer history are plausible contributors; this is not a causal profiling result. A fair next experiment should isolate fixed-coarse-only controls and stage-specific proximity thresholds before attributing speed changes to progressive refinement itself. No tuning or default change was made using these pilot outcomes.

This is a pilot, not the previous 5000-case experiment. Different seed, starting strategy and host contention mean absolute latencies must not be compared directly to that older study. One measurement per variant/target is not repeated-run latency evidence. Raw traces, protocol, summary and overview image are preserved in ignored reports/.
