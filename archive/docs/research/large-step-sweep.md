# Large fixed-flight timestep sweep (2026-12-04)

## Protocol

1,000 fresh targets, eight paired variants: 4, 8, 16, 32, 64, 128, 256, 512 ms.
Four shards of 250 targets, seeds 20261231–20261234. 900 feasible targets
(720 nominal, 180 with every acceptance tolerance reduced tenfold) and 100
intentionally conflicting targets. SLSQP/backprop; identical target-only initial
decisions, rotated variant ordering; unchanged 1 ms verification and independent
0.25 ms same-model replay. No MuJoCo. Defaults were not changed.

Each solve has a cooperative 2 s budget and normal generated fallback starts;
fallback seed shooting can depend on search dt. Four workers shared the host;
absolute times are not production hardware or hard real-time measurements.
Failed solves remain in latency statistics. Search dt is an integration interval,
not solve runtime; the last integration interval is clipped to the requested time.

## Results

| Search step | Replay hits / 900 | Median ms | p95 ms | Median paired speedup vs 4 ms | Median paired latency reduction vs previous |
|---|---:|---:|---:|---:|---:|
| 4 ms | 900 | 171.56 | 528.84 | 1.00x | — |
| 8 ms | 900 | 113.18 | 338.22 | 1.52x | 34.1% |
| 16 ms | 900 | 84.50 | 257.72 | 2.03x | 25.8% |
| 32 ms | 900 | 66.94 | 214.61 | 2.47x | 16.9% |
| 64 ms | 900 | 59.46 | 188.34 | 2.76x | 10.8% |
| 128 ms | 892 | 56.13 | 181.08 | 2.99x | 7.1% |
| 256 ms | 655 | 64.40 | 288.12 | 2.76x | -4.1% |
| 512 ms | 385 | 109.38 | 425.06 | 1.72x | -33.9% |

All eight 128 ms failures were tight-tolerance cases (172/180 hits, versus
720/720 nominal). Seven violated position tolerance and one arrival-time
tolerance on independent replay. All were reported as finished, not time-budget
exhaustion; generic optimizer convergence did not constitute target success.
256 ms achieved 568/720 nominal and 87/180 tight; 512 ms achieved 343/720
nominal and 42/180 tight. Every conflicting target was rejected by every variant.
No configured target-success claim failed the independent replay.

64 ms is the largest tested step without an observed accuracy loss in this
sample; it is not a universal guarantee. The practical knee appears around
32–64 ms. 128 ms has only another 7.1% paired latency reduction but already
loses tight-tolerance cases. 256/512 ms worsen both latency and success.
At 64 ms, only 182/900 solves were successful within one 30 FPS frame
(33.33 ms); this does not establish a one-solve-per-frame guarantee.

## Reproduction and artifacts

Run each shard with a fresh output folder:

```sh
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 .venv/bin/python -m ping_pong_sim.experiments.flight.progressive_study --output reports/large-step-1000-20261204/shard-0 --count 250 --seed 20261231 --tight-stress --steps-ms 4 8 16 32 64 128 256 512
```

Repeat for shards 1–3 and seeds 20261232–20261234. Aggregate:

```sh
PYTHONPATH=src .venv/bin/python -m ping_pong_sim.experiments.flight.analyze_step_sweep reports/large-step-1000-20261204 --expected 1000
```

Raw JSONL, per-shard protocols/source hashes, failures, bootstrap CIs, chart
and report are preserved under ignored reports/large-step-1000-20261204/.

Tooling checks: 27 focused tests passed. No solver implementation change.
