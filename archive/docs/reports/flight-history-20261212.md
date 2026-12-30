# Preserve camera flight history — 2026-12-12

## Requirement and correction

Newer frames must not replace older flight measurements. Both scheduling backends now process every unique delivered capture in arrival FIFO order, retaining original capture timestamps. Reordered timestamps are not dropped. Completed history is capture-time sorted and each concurrent solve receives a private causal snapshot. Only solver requests coalesce.

`TimingConfig.queue_policy` defaults to `fifo`; legacy `latest` is normalized to `fifo`. Timing/physical-return controls expose only history-preserving FIFO, and the unified Lab migrates previously saved queue settings. Queue backlog remains visible; the finite batch drains after capture stops and after the hit deadline. This does not establish an indefinite-stream memory bound or real-time throughput.

## Native reproduction

Actual MuJoCo-rendered physical-return pipeline, seed `20261207`, case `0`, clean images, concurrent scheduler, 80 ms extra image processing cost. The fixed run deliberately passed legacy `queue_policy="latest"` to verify safe normalization. Actual calls to `timing_return.plan_return` were counted by a wrapper that delegated unchanged inputs to the original function; no controller/world data or physics was changed.

- Before correction: 17 delivered, 6 processed (camera 0: 5; camera 1: 1), 11 queue drops, **0 actual return-planner calls**.
- After correction: **17 delivered and 17 processed** (camera 0: 9; camera 1: 8), **0 queue/stale drops**, **10 actual return-planner calls**. Final solver snapshot contains all 17 capture IDs; peak recorded backlog is 13.
- Fixed run: 14 nonempty solve results, 13 expired updates, no committed racket plan and no racket contact. This deliberately overloaded case preserves history but still misses the fixed 410 ms commit cutoff. It is not reported as a successful return.
- No solve exceptions. Four early results were `table_hit_waiting`; ten later results were `weak_spin`.

Original exports: ignored `results/return-hit-reproduction-20261212/`. Corrected native export and diagnostics: ignored `results/flight-history-fix-20261212/slow-perception*.json`. Counts and runtimes are recorded outcomes, not cross-host guarantees.

## Verification

- Parent rerun of scheduler, timing, closed-loop, Lab and table-hit tests: **39 passed, 5 skipped**, 2.01 s. This includes the actual-threaded reordered-arrival/backlog regression. `git diff --check` and both browser-validator JavaScript syntax checks also passed. Native opt-in tests in this invocation were skipped; the native physical-return reproduction above ran separately.
- Worker reports 19 scheduler tests and 52 scheduler-consumer tests passed (4 skipped); these overlap with the parent subset and are not additive.
- Native unified Lab Chromium acceptance passed (exit 0): actual callback overlap, serialized individual lanes, complete delivered history, chronological causal snapshots, increasing versions, animation/pause/scrub/playhead/export, and no page errors. Legacy saved queue settings were migrated to FIFO. Screenshot `results/flight-history-fix-20261212/browser/concurrent-timeline.png` was inspected. The normal-speed browser run processed 17/17 frames with zero drops and recorded a physical target hit (41.61 mm error within 50 mm tolerance); this is distinct from the overloaded reproduction above.
- Full-suite attempt was interrupted by its execution limit; no full-suite pass is claimed.
- Wheel packaging could not be rerun: the available project interpreter lacks both `pip` and `setuptools`. Docker build/run remains unverified.
- Physics, calibration, warm-start behavior, fixed hit/commit policy and actuator assumptions are unchanged.
