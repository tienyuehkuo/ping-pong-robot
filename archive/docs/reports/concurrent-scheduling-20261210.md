# Concurrent scheduling verification — 2026-12-10

## Scope

Separate actual incoming perception and estimation/planning worker lanes; defensive observation snapshots, coalesced newest-history solver requests, timestamp/version audit, and concurrent timeline display. The production demo uses the threaded backend. Deterministic virtual callbacks remain a separate functional-test backend. Warm-starting, physics/calibration, target solver and fixed hit/commit policy are unchanged.

Based on merged main eb7ee02 in the existing integrated worktree. The older ping-pong-robot checkout and its untracked experiments were not modified.

## Evidence

- Broad source suite: **1005 passed, 23 skipped, 1 expected failure**, 680.82 s. Native opt-in skips remain visible. This long run began before the final queue-display correction; final affected scheduler/demo checks below were run separately on the corrected code.
- Final scheduler tests: **15 passed**. Cover actual overlapping callbacks using synchronization events, private snapshot mutation isolation, causal availability, latest/FIFO policies, coalescing/final drain, reordered drop audits, command delays, callback error propagation and worker shutdown.
- Source native demo/app suite: **15 passed**, 243.09 s, software GLFW/Xvfb. Covers actual camera rendering, physical contact, outgoing RGB and app routes. This preceded the final queue-display correction.
- Corrected package non-native scheduler/app tests: **26 passed, 2 skipped**, 1.95 s.
- Final installed-wheel native timing tests outside the checkout: **3 passed**, 61.57 s, including actual threaded backend, completed-snapshot causality, bounded displayed queues and expired commands.
- Final installed-wheel Chromium acceptance: exit 0. Actual detector/solver wall intervals overlap; no within-lane overlap. Increasing result versions, causal observations, pending/displayed queues <=2, native animation, pause, scrub, timeline cursor and JSON export verified. No browser errors. Screenshot inspected.
- Wheel: ping_pong_sim-0.1.0-py3-none-any.whl, SHA-256 `6226aacd71d9a4ce0882bba37870ece8eeaf77f57923136220b7462ea525dfb0`. Installed into an isolated target under ignored results and launched from /tmp; dependencies reused from the project environment.

Counts overlap and must not be added together. Raw logs, wheel, screenshots and JSON remain in ignored `results/concurrent-scheduling/`. Reproduction: `tools/validation/verify_concurrent_demo.cjs` against the installed-wheel closed-loop server. Headless rendering used existing Xvfb and GLFW because this host lacks OSMesa. Browser executable was supplied through CHROMIUM_EXECUTABLE. No Docker build/run was performed (Docker is unavailable).

## Recorded production outcome — not a success-rate claim

Final browser run used default seed/case/target and actual concurrent callback timing under shared-host load:

- 17 captures delivered, 15 detected; 2 pending images superseded.
- 7 completed nonempty solves; 5 solver requests coalesced. 6 updates effective by the hit deadline, 1 expired.
- Committed solve:8 at the unchanged 410 ms cutoff.
- One independently stepped racket contact at 450.859375 ms.
- Predictor position error: 0.003128 mm; actual physical position error: **46.4678 mm**, within the requested **50 mm** tolerance, scored at the unchanged 850 ms time.
- Outgoing camera detections: 18 and 19; outgoing fit remains weak_spin.
- An earlier recorded browser run had 46.6909 mm actual error and is retained separately, not replaced by this result.

No isolated-runtime or serial speedup comparison is claimed. Callback contention, dispatch and host interruptions affect measured outcomes; Python threads do not guarantee multicore speedup. The synthetic camera images are prerendered and time-released; this is not live acquisition or a hard-real-time hardware test.

## Issues caught and corrected

- The existing convergence test expected the old 100 us incoming timestep despite merged production physics already using the shared contact timestep throughout. Corrected only the assertion; no physics changed. Targeted convergence test passed.
- Missing stale-pending frame audit records were added.
- Per-stage CPU diagnostics now use calling-thread CPU time rather than double-counting process-wide concurrent work.
- Final native testing exposed queue-depth reconstruction counting theoretical arrivals before delayed host dispatch. The scheduler now exports actual queue membership history and replay uses those transitions. The failed native run is retained in installed-native.log; corrected run passed in installed-native-final.log.
- Serial selection is explicitly labeled historical virtual baseline, not a measured single-worker benchmark.

## Remaining boundaries

No warm-start, adaptive interception deadline, actuator limits, full legal-rally sequencing, real cameras/material validation or continuous two-robot rally. Outgoing observation remains passive after incoming work drains. A hung native callback cannot be forcibly terminated by the worker shutdown path. FIFO/history retain the finite batch, not an indefinite bounded-memory stream. Legacy full timing/closed-loop browser scripts were adapted for concurrency but were not rerun end-to-end; the dedicated concurrency browser acceptance above was run.
