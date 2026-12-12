# Bounded estimator refresh experiment — 2026-12-12

## Decision

Implemented and tested, but **keep finish-then-refit as the default**. Restarting can reduce work or publish a fit based on newer observations, but it also suppresses accepted updates and increases gaps between them. The small recorded/native comparisons do not show a reliable overall freshness, throughput or hit-rate improvement. An explicit experimental selector allows inspection without silently changing the normal demo policy.

## Implementation and safety

The physical demo's Flight estimator selector chooses Finish then refit (default) or Experimental refresh on new observations. It maps to TimingConfig(estimator_refresh=True) / query estimator_refresh=true; shared Lab configuration and exports record it. Timing-only/camera experiments and the serial baseline do not cooperatively interrupt.

A newly completed detection requests refresh of a busy estimator. The request contains no observations: the running snapshot stays private and immutable. At a native SciPy least_squares trust-region iteration boundary, after at least two iterations, a same-segment refit may raise EstimationInterrupted. Its current accepted trust-region iterate becomes an **unaccepted OptimizationCheckpoint**, not an estimate for the planner. A new solve takes the full completed observation history and uses the checkpoint only as a starting guess. It must pass the same convergence, quality and segment/impact checks before publication.

At most two consecutive interruptions are allowed before a full attempt is forced. A completed attempt resets this chain. The whole first bootstrap update is protected, including a possible immediate same-snapshot refit; the first post-bounce fit is cold and uninterrupted. Checkpoints are tied to the identity of the preceding accepted owner and are discarded across owner/segment/rally changes. Changed epoch/model also discards them. No approximate time rebasing or bounce propagation is introduced.

Interrupted fits do not create holds, replace the latest accepted estimate, or reach return-hit planning. Their elapsed work and optimizer counts are exported, with estimation time blocks even when no result was published. All unique delivered frames remain in history; no observations are sampled/dropped. Physics, calibration, net, targets, objectives, quality gates and hit/commit deadlines remain unchanged.

Requires SciPy >=1.16 for the built-in iteration callback; tested here with 1.18.1. This is cooperative interruption, not termination of a native call or a hard-real-time bound. An iteration may itself be expensive.

## Recorded-bearing comparisons

Five alternating-order repetitions per condition, actual threaded replay with the same fixed bearing records, calibration and capture/delivery schedule in both modes. No world trajectory or simulator state enters either estimator. A no-op planner isolates estimator behavior; these are not end-to-end return-search timing comparisons. Host timing changes the snapshots/coalescing naturally; do not compare objectives computed from different observation sets as if they were identical.

Numbers below are medians. Optimizer evaluations and rollouts include interrupted and completed fits. Fit wall time covers fit calls, not detection, all detector bookkeeping or return planning; complete estimator lane occupancy is retained in raw metrics. Existing numerical retry counter limitations still apply; no warm numerical/quality retries were recorded in these comparisons. Wall time charges any such retries regardless.

| Condition / metric | Finish then refit | Refresh |
| --- | ---: | ---: |
| Case 22 accepted updates before 410 ms | 8 | 7 |
| Case 22 longest accepted-update gap | 25.93 ms | 33.38 ms |
| Case 22 mean age at publication | 49.59 ms | 45.64 ms |
| Case 22 mean age over available 0–450 ms samples | 76.84 ms | 75.97 ms |
| Case 22 summed fit wall time | 76.97 ms | 79.81 ms |
| Case 22 optimizer evaluations / rollouts | 40 / 41 | 43 / 44 |
| Case 0 accepted updates before 410 ms | 10 | 6 |
| Case 0 longest accepted-update gap | 36.72 ms | 48.61 ms |
| Case 0 mean age at publication | 49.17 ms | 43.12 ms |
| Case 0 mean age over available 0–450 ms samples | 81.43 ms | 82.13 ms |
| Case 0 summed fit wall time | 86.05 ms | 83.98 ms |
| Case 0 optimizer evaluations / rollouts | 48 / 49 | 42 / 42 |

All runs retain 17 observations. Case 22 refresh interrupted 2–3 fits per run; case 0 interrupted 3–4. Final predicted point differences were below 3.3e-9 m. Mean age at publication alone makes refresh look favorable, but omits the longer intervals without a new accepted update. The time-sampled metric excludes samples before the first estimate; time without an estimate is separately recorded (case22 median210 ms in both modes; case0 142 vs146 ms). These first-publication differences are host/replay variation, not evidence that interrupting bootstrap is useful.

### Explicit artificial stress

With an identical 10 ms sleep per optimizer iteration in both modes (not native speed), case22 medians: accepted updates before commit 3 vs1; longest gap81.76 vs164.80 ms; mean time-sampled age127.73 vs179.59 ms; summed fitting wall165.83 vs201.15 ms. Evaluation counts20 vs18. Refresh was worse despite fewer optimizer evaluations. Some runs finish the protected initial update with all observations already present, so no later interruption is requested. This demonstrates why a restart cap is necessary but not sufficient to improve publication cadence.

Reproduce:

    python -m ping_pong_sim.experiments.estimator_refresh_audit --input tests/fixtures/bootstrap-case22.json --output results/estimator-refresh/case22.json --repeats 5
    python -m ping_pong_sim.experiments.estimator_refresh_audit --input tests/fixtures/refresh-case0.json --output results/estimator-refresh/case0.json --repeats 5

Add --iteration-delay-ms 10 only for the explicitly artificial stress condition. Raw final repetitions are retained in ignored results/estimator-refresh-20261212/final-*.json.

## Native physical and browser evidence

- Separate native case22 runs, finish then refresh: 17/17 frames, zero drops/errors, full final retained counts8/9 in both modes. Finish made5 planner calls; refresh made3 calls and interrupted3 fits (16 interrupted evaluations/rollouts). **Both missed the unchanged commitment cutoff and made no contact.** This single sequential pair is not a controlled host-throughput benchmark and does not establish a hit-rate benefit. These runs preceded the final whole-bootstrap-update safeguard; final-code tests and browser acceptance cover that safeguard.
- Final-code unified Lab Chromium run with refresh selected:4 interrupted fits (13 interrupted evaluations/rollouts),17/17frames, zero drops, independent estimation/planning overlap and per-lane serialization. Interrupted jobs remain visible in timing but are absent from accepted-estimate history and planner sources. Selector, configuration/export, causal history, playback, pause, scrub, playhead and download checks passed; no page errors. Screenshot inspected. Recorded case0 physical outcome: one contact,34.220 mm target error inside50 mm tolerance. This successful run is not an A/B speed or accuracy claim.
- Final focused suite: **86 passed, 5 skipped in34.16 s**. Covers exact checkpoint copying/continuation, epoch/model fallback, accepted-owner/rally isolation, interruption without detector freeze or publication, protected whole bootstrap, restart cap, threaded progress, full-history retention, policy parsing and recorded replay, plus existing estimator/segmentation/scheduler/return tests. The skipped tests are opt-in native tests; the separate native/browser runs above are not substituted test passes.
- Experiment compilation, validator JavaScript syntax and git diff --check passed. No full-suite, installed-wheel or Docker build/run verification claimed. Render/test artifacts remain outside Git. SciPy minimum updated for callback support.
