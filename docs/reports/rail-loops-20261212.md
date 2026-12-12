# Simple iteration-loop rails — 2026-12-12

## Experiment

Default-off `TimingConfig(rail_loops=True)` / `rail_loops=true`, physical-return Lab selector **Simple rail loops → Experimental one-iteration work units**. Mutually exclusive with callback-anytime and restart-only refresh; those experiments and default finish-then-refit remain available.

```text
frames → FIFO detect → retained full history
                         ↓ latest history between steps
flight:  [one iteration → validate → publish best] ↺
                         ↓ latest fit between steps
return:  [one iteration → fine replay → publish best] ↺
                         ↓ command/reaction → fixed commitment
```

The scheduler owns immutable snapshots, clocks and publication. Same-segment flight checkpoints retain the numerical state; return steps retain the best current-source feasible surface. On a different flight fit, the surface is re-evaluated rather than copying stale launch/arrival predictions. Late outputs from superseded fit revisions are rejected. Frames are never coalesced or discarded.

## Important limits

- Public SciPy calls warm-start **x only**. Trust-region and SLSQP internal state are not retained. A step is bounded in iterations/evaluations, not guaranteed wall time. This is not a resumable optimizer implementation.
- Trusted bootstrap and first post-bounce fits still complete normally. Provisional steps cannot take completed segment ownership or bypass quarantine.
- One flight iteration / up to 12 evaluations; one SLSQP iteration / up to 32 evaluations, including replay reserves. At most 16 steps per input and 128 per numerical lane.
- No new step starts when command+reaction cannot complete by hit time. The earlier 40 ms commitment buffer remains, so some work is still too late for commitment. All frames continue to drain, but numerical refits may stop before consuming the final retained history.
- Rapid estimate replacement can still starve return publication. `rejected_candidate` and source revisions expose this rather than pretending an obsolete result is current.
- Fine validation and visualization-path generation still cost measured controller time.

## Initial native comparison

Same seed 20261207, case 0, one sequential run per policy (finish → callback-anytime → loops), not controlled hit-rate statistics. Native MuJoCo rendered under Xvfb. No simultaneous test suite. Every run processed all 17 frames, with zero drops or solve errors. Cutoff 410 ms.

| Policy | First usable flight | First published return | Effective return | Eligible at commitment | Physical contact | Physical target error |
|---|---:|---:|---:|---:|---|---:|
| Finish | 144 ms | 240 ms | 255 ms | 1 | yes | 46 mm |
| Callback-anytime | 147 ms | 290 ms | 305 ms | 2 | yes | 187 mm |
| Step loops | 149 ms | 197 ms | 212 ms | 2 | yes | 97 mm |

Tolerance is 50 mm: only finish met it in this comparison. Loops published earlier but did **not** improve accuracy over the baseline. All committed plans used the same latest capture timestamp (107 ms), hence their capture age at commitment was approximately 303 ms. Faster publication is not evidence of fresher observations. Loops rejected two superseded outputs; callback-anytime rejected 35. Total lane occupancy is not elapsed wall time, and loop-mode deadline stopping makes whole-batch occupancy incomparable to policies which continue refitting after the deadline.

Earlier callback-anytime browser recording (a different shared-host load) had first usable flight at 151 ms, first return at 447 ms, and zero eligible solutions at commitment. This explains that miss but is not a matched timing comparison.

## Verification

- Final focused integrated suite: **94 passed, 1 skipped in 36.47 s** (loop/audit/anytime/refresh/segmentation/return/direct-contact/scheduler tests). Compilation, browser-validator syntax and diff checks passed.
- Real unified Lab browser acceptance passed with `RAIL_LOOPS=1`: actual rail overlap, per-lane serialization, latest completed immutable observation histories at step boundaries, all 17 frames processed without drops/errors, selector/query/export, animation/pause/scrub/playhead/download. Screenshot inspected. This separate browser run made physical contact with 97 mm target error, still outside tolerance.
- No full-suite, installed-wheel or Docker build/run verification claimed.

## Reproduce

```bash
python -m ping_pong_sim.experiments.rail_loop_audit --cases 0 22 --repeats 3 --output results/rail-loops/comparison.json
python -m ping_pong_sim.experiments.rail_loop_audit --summarize results/run/export.json --output results/run/deadline-summary.json
```

Configure a supported native rendering display. The audit rotates policy order across repeated cases, saves completed runs incrementally, distinguishes publication from effective command/commit eligibility, and reports physical outcomes separately from predictor errors. Raw initial evidence: ignored `results/rail-loops-20261212/native-case0.json`. Initial evidence here is only one case/repetition; no general speedup or improved hit rate is established.
