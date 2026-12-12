# Protecting detection from numerical contention — 2026-12-12

## What changed

Default-off `TimingConfig(rail_loops=True, protect_detection=True)` / physical Lab **Simple rail loops** + **Protect detection**. Existing thread/finish/anytime modes remain unchanged.

- One persistent spawn-process RGB detector, owning only calibration and each delivered image; no world-state input. Spawn and callable-import prewarming happen before the scheduler epoch, with measured startup exported separately.
- Lossless frame FIFO and capture-time-sorted complete history remain. Parent scheduler assigns availability and commands. Per-frame dispatch includes deep copy, serialization, process service, result return and parent observation time. Worker wall/CPU are separate observations, not substitutes for end-to-end latency.
- On supported hosts with multiple allowed CPUs, detector affinity uses the first CPU, numerical worker threads use the others and restore their prior affinity after each job. This is application separation, not exclusive host-core ownership. Main thread affinity is unchanged.
- The worker limits its own loaded native libraries via the declared `threadpoolctl` dependency. Numerical-library thread limits are set **at startup**, not by mutating process-global limits during a run. Docker already sets OPENBLAS_NUM_THREADS/OMP_NUM_THREADS/MKL_NUM_THREADS to 1. Native launch should do so too. Missing startup settings are exported as null rather than claimed enforced.
- While the detector FIFO has queued frames, new numerical steps defer, retaining pending newest immutable inputs. Each numerical rail has an initial allowance and another after four completed detections to avoid total starvation. Busy detection alone does not block useful overlap. In-flight work is not killed; all frames still drain. Existing quality, segment and source-revision checks remain.

## Final measured comparison

Seed 20261207, case0, two repetitions of each condition, sequential shared-host native rendering. All numerical-library startup settings 1 in **both** protected and unprotected conditions. 17 frames per run; zero frame drops. No simultaneous regression suite. Each table range spans the two per-run measurements, not pooled confidence bounds. Nearest-rank p95 with only17 frames equals the per-run maximum.

| Condition | Worker median wall | Worker p95 wall | Arrival→completion median | Arrival→completion p95 |
|---|---:|---:|---:|---:|
| Thread, no numerical load | 3.5–3.6 ms | 5.0–5.3 ms | 4.7–5.0 ms | 7.4–8.5 ms |
| Thread, real numerical load | 4.2–7.5 ms | 75.2–131.7 ms | 65.4–73.0 ms | 256.3–334.0 ms |
| Protected, no numerical load | 3.9–4.4 ms | 8.6–9.8 ms | 8.5–14.2 ms | 20.0–25.7 ms |
| Protected, real numerical load | 3.9–4.5 ms | 8.6–11.6 ms | 57.6–65.0 ms | 116.6–193.9 ms |

Protected worker median CPU was3.9–4.5ms under load, close to its wall time. Detection-worker GIL isolation worked in these runs, but **end-to-end detection did not stay near unloaded latency**: the remaining delays are consistent with parent scheduler/result handling and transport contention, but their individual contributions have not been profiled. Process transfer also makes unloaded latency worse. This is a partial fix, not a complete protected real-time perception pipeline. The remaining bottleneck needs profiling; moving numerical rails to their own persistent processes may be the next experiment, but is not implemented here.

Cold worker prewarming took596–863ms across the four protected runs and is excluded only from steady-state scheduler timing. A deployment must start workers before frames arrive; this is not a cold-start latency guarantee. Affinity observed detectorCPU0, numericalCPU1–3; shared host and quotas may still contend.

### Return-hit outcomes

- Unprotected loaded runs: one had no published solution/no physical contact; the other first published at178ms and contacted with97mm error.
- Protected loaded runs: first publication195/219ms, both before410ms commitment; both contacted, with53/137mm physical errors. Predicted errors31/125mm remain distinct from independent physical errors. Neither met50mm tolerance.
- Protected backlog counters:30/40 deferral decisions and6 numerical allowances per run. These count dispatch decisions, not duration or unique tasks. All17frames completed in every condition, with no loaded solve errors.

Only one seeded case and two repetitions were evaluated; no general speedup or hit-rate/accuracy improvement is established. Preliminary no-startup-cap measurements in `native.json` are not the final comparison. Final raw evidence is ignored `results/detection-priority-20261212/native-final.json`.

## Verification

Final focused integrated regressions: **102 passed,1 skipped in38.44s**. Syntax/diff checks passed. Real Lab browser acceptance passed: distinct detector process and limits metadata, all17frames/no drops/errors, immutable causal step snapshots, actual rail overlap, per-lane serialization, UI/query/export, animation/pause/scrub/playhead/download. Screenshot inspected. This separate run **missed commitment and made no contact**; functional browser acceptance does not establish successful returns. No full-suite, installed-wheel or Docker build/run claim.

## Reproduce

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python -m ping_pong_sim.experiments.detection_priority_audit --case 0 --repeats 2 --output results/detection-priority/native.json
```

Configure native rendering first. Audit uses the same production RGB detector for unloaded and loaded runs; only explicitly unloaded conditions use no-op numerical callbacks. It rotates condition order and preserves completed records incrementally.
