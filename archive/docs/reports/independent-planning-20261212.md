# Independent flight-estimation and return-planning lanes

## Change

The physical-return demo previously ran fitting, incoming extrapolation and return-hit search sequentially in one callback. It now uses three actual threaded lanes: FIFO RGB perception, single-owner segment-local estimation, and return-hit planning. Estimation continues while planning is busy. Only redundant work requests coalesce: no delivered images or completed observations are discarded.

Each planner invocation owns a deep-copied completed-estimate snapshot. New estimates replace its pending request, never its running input. The next planner call consumes the newest available completed estimate. Exports identify the source estimate, version, actual availability and consumed capture IDs. Full estimator history and same-segment warm starts remain in the estimation lane; planning cannot mutate them.

Segmentation holds publish invalidation at estimation completion with the same command/reaction delay, clear pending planning, and suppress older in-flight planner results. New valid segment estimates may resume planning. Physics, calibration, net, target, hit deadline and commit cutoff are unchanged; no full bounce propagation was added.

The physical demo's solver_extra_ms now delays only return planning, not estimation too. Each lane's measured callback time is charged honestly, including actual contention; worker_busy_s is a sum, not elapsed makespan. The timing-only diagnostic has no return-hit search and retains its existing two lanes. The serial virtual baseline composes estimation/planning sequentially.

## Verification

- Final focused tests covering estimator, segmentation, warm starts, independent lanes, original scheduler, demo APIs and return execution: **77 passed, 5 native-render tests skipped in 35.23 s**. Experiment compilation, JavaScript validator syntax and git diff --check passed. Native/browser evidence below is separate from those skipped opt-in tests.
- Dedicated regressions cover slow planning with five later estimate completions, latest-estimate handoff, mutation isolation, actual thread-barrier overlap, in-flight hold invalidation/resumption, command/extra-delay deadlines, serial costs and worker shutdown.
- Unified Lab Chromium acceptance passed on the actual physical-return demo: actual estimation/planning overlap, per-lane serialization, causal copied observation snapshots, 17/17 delivered frames retained, increasing versions, continuous playback, pause, scrub, playhead and JSON download; zero page errors. Recorded seed 20261207 / case 0 physical outcome: one contact, 46.691 mm target error within 50 mm tolerance. This is a measured run, not a controlled speed comparison or guarantee of hitting on every host.
- Captured native timeline inspected: image, estimation and return-hit rows display independent overlapping blocks. Full browser artifacts are retained under ignored results/independent-planning-20261212/browser/.
- Separate measured native seed 20261213 / case 22: 14 estimation jobs (11 nonempty outputs), four actual return-planning jobs, seven overlapping estimator/planner job pairs, and five estimate completions while planning was active. All 17/17 images processed with zero drops; final retained counts 8/9; no solve errors. The first plan became effective at 443.709 ms, after the unchanged 410 ms commitment cutoff: **no committed command and no physical contact**. This run demonstrates overlap and full history, not deadline success or a performance improvement.
- Reproducible measured audit: python -m ping_pong_sim.experiments.planning_lane_audit --output results/independent-planning-20261212/native-case22.json (native rendering required). Raw runs remain outside Git. No full-suite, installed-wheel or Docker build/run claim.
