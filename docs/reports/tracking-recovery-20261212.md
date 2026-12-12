# Fix stale bounce gating in iteration loops — 2026-12-12

## Failure and correction

Four supplied exports (seed 20261213, cases 110/124/126/130) had early return-hit candidates, then canceled every candidate before the 410 ms commitment. No physical racket swing occurred. All delivered frames were processed; no table/net contact preceded the holds.

The detector retained its original completed eight- or nine-observation bootstrap while the return-hit solver received improved intermediate estimates. New rays exceeded the unchanged 0.006 rad gate against that stale bootstrap. With no predicted impact window, the old implementation froze permanently.

```text
denser observations → validated live fit → bounce checks use current fit
                                     ↘ return-hit solver
completed pre/post segment owners remain separate
```

- Maintain a separate validated live tracking fit. Intermediate fits still do not replace completed pre/post segment owners; checkpoints remain keyed to completed-owner identity.
- Keep all measurements. A published live pre-flight fit must pass fit-quality checks, every retained ray, and possible-impact overlap checks.
- With no predicted impact window, model disagreement or a numerical failure blocks old hit plans while refitting, rather than permanently freezing. A validated replacement may resume planning. Corrupt measurements remain retained and must not be silently ignored to recover.
- A real predicted-window hold takes priority over numerical slicing. A revised earlier impact boundary also blocks planning immediately and does not transfer completed ownership.
- No thresholds, physics, deadline, camera calibration, frame retention policy, or optimizer convergence requirements were relaxed. Independently validated nonconverged iterates remain useful; optimizer completion alone is not the trust criterion.

## Reproduction

The compact fixture tests/fixtures/loop-tracking-cases.json contains only calibration, measured bearings and exact consumed-frame snapshots from the supplied exports. No launch state, simulation trajectory, contact truth or return target enters detector replay.

Run:

    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python -m pytest tests/test_loop_tracking.py tests/test_table_hit_detection.py tests/test_rail_loops.py

Fresh physical audit (native rendering configured):

    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python -m ping_pong_sim.experiments.tracking_recovery_audit --output results/tracking-recovery/native.json

This uses the production protected detector and concurrent loops, measures actual computation, keeps fixed command/reaction delays and independently steps physical execution. It does not reuse old hit plans or replay old runtimes as if they measured the changed code.

## Verification

Exact-snapshot regressions pass for all four exports: no permanent freeze and validated live estimates remain available. Added tests cover an unvalidated disagreement slice issuing a hold, validated recovery without replacing the completed owner, revised earlier-window blocking, and recovery after a numerical failure. Real-bounce confirmation and corrupt-frame isolation run in both loop and non-loop modes.

Final focused integrated regressions: **99 passed, 2 rendering skips in 43.43 s** (before adding the second native-render parameter). Separate final-patch native production RGB bounce confirmation: **2 passed in 34.97 s**, covering loop and non-loop modes. Syntax and git diff whitespace checks passed. Exact-snapshot detector replay exercises the final implementation. No full-suite, installed-wheel, Docker or browser acceptance claim is made for this correction.

## Fresh physical observations

One sequential run per case on this shared host, with real measured computation, seed 20261213, protected detection and rail loops. The audit began with the live-tracking/recovery correction; additional bounce-boundary and callback-validation defensive checks were added while rendering proceeded. These physical observations therefore concern the initial correction, not an exact rerun of every final defensive change. All four recorded-snapshot tests run against the final patch. Some regression tests ran concurrently on the host; this is not a controlled timing/speedup comparison.

| Case | First return-hit candidate | Committed swing | Ball contact | Physical target error |
|---|---:|---|---|---:|
| 110 | 254 ms | yes | no | not a return |
| 124 | 204 ms | yes | yes | 152 mm |
| 126 | 294 ms | yes | no | not a return |
| 130 | 308 ms | yes | yes | 86 mm |

All four avoided the permanent frozen state and committed before the fixed 410 ms cutoff. Cases 110/124/126/130 processed all 15/17/16/16 delivered frames, with no queue/stale drops or solve errors. Neither contacted return met the 50 mm target tolerance. The missed-ball trajectories have no meaningful successful-return accuracy score. This fixes a cancellation mechanism, not the remaining flight-estimation/interception accuracy or deadline limitations.

Raw evidence remains in ignored results/tracking-recovery-20261212/native.json.
