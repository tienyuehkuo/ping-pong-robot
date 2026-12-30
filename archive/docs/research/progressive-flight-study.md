# Progressive flight-integration experiment

Opt-in only; default fixed-step search is unchanged. No MuJoCo is imported or called.

```python
config = SearchConfig(gradient_mode="backprop",
    timestep_schedule=(.016, .008, .004, .002),
    refinement_tolerance_multiplier=4.0)
```

An empty tuple uses the existing `dt`. Nonempty schedules must strictly decrease, with every step larger than `verify_dt`. A feasible coarse candidate within four times EVERY explicit goal tolerance triggers a restart from that candidate at the next finer timestep. Missing tolerances disable proximity-triggered refinement. If an optimizer finishes without success, refine from the best verified candidate (or its final iterate if no verified candidate exists). Recordings, gradients and coarse loss caches are cleared on every stage transition. Later generated starts retain the achieved fine stage.

Fine verification still uses `verify_dt` and existing replay-consistency/direction/feasibility checks. Meeting all actual tolerances exits immediately at ANY stage; forcing extra refinement after success would contradict the requested stopping policy. The wall/evaluation budgets cover all stages and starts, and progressive mode additionally shares its iteration budget across them. Fixed mode preserves historical per-start iteration behavior. Budgets are cooperative, not hard deadlines.

## Reproducible exploratory pilot (commit 6aa782f)

```sh
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m ping_pong_sim.experiments.flight.progressive_study --output reports/progressive-pilot-20261204 --count 200
```

Three SLSQP/backprop variants: fixed 4ms, 16→8→4→2ms, and 8→4→2ms; all verify at 1ms. New seed 20261214; same target-only ballistic warm start and requested spin for all variants, followed by the normal single generated start if needed. No witness launch velocity/spin supplied. Variant ordering rotates per target, single process, one BLAS thread. Search cap 2 seconds, 2000 evaluations, 80 iterations. Success independently recomputed at 0.25ms outside timed solve. Conflicting cases excluded from feasible denominator but explicitly counted; failed feasible cases remain in latency and deadline denominators.

## Pilot outcome (200 distinct targets / 600 solves)

All three variants passed independent tolerances on all 180 feasible targets and accepted none of the 20 conflicting targets. No configured-verification success failed smaller-step replay. Initial decision vectors matched exactly in every triple.

- Fixed 4ms: median 161.1ms, p95 446.7ms, median 27 evaluations; 10/180 successful returns within 33.3ms.
- 16→8→4→2ms: median 195.2ms, p95 505.9ms, median 39 evaluations; 9/180 within 33.3ms. Median paired baseline/new speed ratio 0.771 (target bootstrap 95% interval 0.720–0.811).
- 8→4→2ms: median 216.1ms, p95 566.9ms, median 39 evaluations; 8/180 within 33.3ms. Median paired ratio 0.697 (0.664–0.723).

This implementation did not improve performance. The 16ms schedule was faster in only 43/180 pairs; the 8ms schedule in 36/180. Near-tolerance triggers produced 471 and 318 stage transitions, respectively, with most solves proceeding to 2ms. Identical proximity thresholds at every stage can cause immediate successive refinement without intermediate optimization. Fine replay overhead and discarded optimizer history are plausible contributors; this is not a causal profiling result. A fair next experiment should isolate fixed-coarse-only controls and stage-specific proximity thresholds before attributing speed changes to progressive refinement itself. No tuning or default change was made using these pilot outcomes.

This is a pilot, not the previous 5000-case experiment. Different seed, starting strategy and host contention mean absolute latencies must not be compared directly to that older study. One measurement per variant/target is not repeated-run latency evidence. Raw traces, protocol, summary and overview image are preserved in ignored reports/.

## Follow-up: fixed coarse controls and stage-specific thresholds

Current runner uses five variants on fresh seed 20261215, 200 targets / 1000 solves:
- Fixed search steps 4ms, 8ms and 16ms (each retains 1ms verification).
- 16→8→4→2ms, refining at respectively 16x, 4x and 1.5x all target tolerances.
- 8→4→2ms, refining at 4x then 1.5x tolerances.

The new `refinement_tolerance_multipliers` tuple specifies one multiplier per stage transition; it must be nonincreasing, finite and at least one. Empty preserves the earlier constant-multiplier policy. Defaults are unchanged. Verification and independent replay remain at 1ms and 0.25ms. Thresholds were chosen before running the new seed, not tuned on its outcomes. Other budgets, target-only warm starts, variant-order rotation, single process and one-BLAS-thread protocol match the original pilot.

```sh
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv/bin/python -m ping_pong_sim.experiments.flight.progressive_study --output reports/progressive-followup-20261204 --count 200
```

### Follow-up outcome

All 1000 runs completed; 200 quintets and identical initial decisions verified. All five variants met independently checked tolerances on all 180 feasible cases, accepted none of the 20 conflicting targets, and had no configured-only successes.

- Fixed4ms: median150.7ms, p95419.4ms, 27 median evaluations, 7/180 successful returns within33.3ms.
- Fixed8ms: median103.1ms, p95254.3ms, 27 evaluations, 21/180 within33.3ms. Median paired speedup1.517x (target bootstrap95%1.485–1.538); faster178/180.
- Fixed16ms: median72.6ms, p95183.5ms, 27 evaluations, 34/180 within33.3ms. Median paired speedup2.055x (2.044–2.106); faster180/180.
- Staged16ms: median205.0ms, p95574.1ms, 51.5 evaluations, 9/180 within33.3ms. Paired ratio0.791 (0.735–0.828).
- Staged8ms: median189.8ms, p95499.1ms, 42 evaluations, 7/180 within33.3ms. Paired ratio0.838 (0.777–0.884).

Tighter thresholds changed the refinement behavior: staged16 ended at4ms for72cases,2ms98cases,8ms8cases,16ms2cases; staged8 ended at4ms64cases,2ms92cases,8ms24cases. Thus stages no longer invariably cascade to2ms, but this policy still incurs more objective evaluations. Fixed16 needed one generated-start fallback; all others solved feasible cases from their common warm-start searches. No feasible run reached80iterations, so the fixed-versus-staged iteration-budget convention did not bind in this cohort.

Conclusion: coarser fixed search with unchanged fine verification is promising; progressive refinement is not supported by this pilot. Fixed16 successful returns within one30FPS interval improved to18.9%, still far from reliable per-frame planning. This is synthetic numerical evidence, not hardware or MuJoCo validation. Keep defaults unchanged pending a broader held-out comparison.

Compare paired variants within this new sample rather than absolute timings across pilots. Fixed controls isolate coarser search steps, but staged variants also have finer final steps and restart overhead: this is not a complete factorial attribution of each mechanism.
