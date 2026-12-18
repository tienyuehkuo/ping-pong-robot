# Predict-ahead / correct-after-bounce receive prototype — 2026-12-18

Base: merged main `46c8feeae4e2513b166f20c3806ebdd78cafcd59`.

## Implemented

- Explicit opt-in physical receive mode; fixed-hit diagnostic remains default.
- Camera-derived pre-impact fit predicts a receiving-half table bounce with the existing rigid impulse model, static production-profile reference restitution, and friction 0.3. This is provisional material modeling, not physical calibration.
- Prepare a post-bounce return before observing impact; preserve trusted frozen prefit preparation during impact quarantine. Replace prediction with the camera-confirmed postfit and allow corrected plans.
- Adaptive per-plan hit time within the maximum horizon; existing accepted return solver, frozen racket calibration, world, launches, and process-isolated finish-then-latest scheduling remain unchanged.
- Commit only with causally available matching camera-confirmed rebound evidence (50 mm position / 0.5 m/s incoming velocity gates), including command/reaction delay. Holds invalidate pending plans. Incoherent replacements cannot displace an already coherent pending plan; later events cannot rewrite a committed stroke. Corrected next-surface predictions can invalidate old plans.
- Native execution independently steps table/net/racket contacts, initializes the ball only at launch, and scores exactly one preceding own-half table contact as `legal_receive`. World contact truth is evaluator-only.
- Replay distinguishes early preparation from committed execution; outgoing observation and target scoring use the selected hit time. Shared Lab configuration retains provenance while timing-only runs use their fixed 450 ms horizon.

Usage and engineering bounds: [closed-loop guide](../demos/closed-loop.md#default-predict-ahead-receive-prototype).

## Verification

Final focused run: **88 passed, 1 skipped in 49.69 s**.

```sh
.venv/bin/python -m pytest -q tests/test_bounce_receive.py tests/test_lab_app.py tests/test_virtual_time.py tests/test_timing_return.py tests/test_process_lanes.py tests/test_rail_loops.py
```

Coverage includes pre-impact preparation, postfit correction, wrong-half/outside/no-bounce rejection, next-surface exclusion, endpoint interpolation, late/mismatching confirmation, holds/recovery, command/reaction delays, no retroactive commitment, dynamic replay/scoring, Lab navigation, and established process/rail/fixed-hit regressions.

The camera-bearing integration fixture generates test-only bearings from an independent native no-racket recording of unchanged case 0. Actual controller estimation prepares a return before the recorded table bounce, then corrects using later bearings. The unchanged solver supplies the racket plan. Independent native execution produces one racket contact after one receiving-half table contact; no-confirmation/no-plan runs cannot manufacture a hit. This verifies controller-to-native contact with synthetic bearing observations, **not rendered RGB acceptance or measured production throughput**. A separate replay fixture mocks rendering/execution only to test summary and timing causality. Target accuracy is not inferred from contact success.

Earlier broader focused run: **78 passed, 2 skipped in 21.34 s**, including table-hit segmentation and anytime pipeline regressions. Initial fixed-path run: **26 passed, 2 skipped in 28.98 s**. These overlap and must not be added as unique tests.

Full-suite intermediate run: **1117 passed, 23 skipped, 1 xfailed, 2 failed in 557.45 s**.

1. Existing historical experiment failure: `test_direct_frame_experiment.py::test_three_way_experiment_plans_before_any_execution` forwards `on_feasible_candidate` to an older reference solver that does not accept it. Previously reproduced on clean main during the process-isolation work; left unchanged.
2. New UI field-list adjacency regression: `test_rail_loops.py::test_real_query_api_and_ui_wiring`. Corrected by appending the new receive fields after the established fields in both UI lists. The verifier was unchanged; final focused run includes the entire rail suite and passes.

The full run began before the final corrected-next-surface guard and UI list-order correction. Final focused tests cover both changes; the complete suite was not rerun afterward.

Other checks:

- Final wheel builds successfully; receive module and both changed HTML assets match source byte-for-byte. Imports and packaged resource access were independently checked from the wheel.
- Both changed HTML scripts compile with Node `vm.Script`; this is syntax checking, not browser execution.
- `pip check` and `git diff --check` pass.
- Local raw logs/wheel remain under ignored `reports/bounce-receive-*`.

## Limits / not verified

Incoming acquisition ends at 750 ms and every possible receive stroke starts afterward. This preserves causality for prerecorded no-racket camera frames, but prevents confirming later bounces or receiving earlier shots. Late-bounce, wrong-half, infeasible, and unconfirmed cases remain explicit misses; launches are not resampled or tuned. This is a finite-batch, one-receive prototype, not a full rally/serve rules engine or continuous hardware sensing loop.

Native rendered RGB-to-return-to-outgoing-RGB, browser animation/control acceptance, Docker execution, and Mac playback remain **unverified**. This host lacks OSMesa/EGL libraries; no privileged installation or policy bypass was attempted. The target remains a specified 3D position/time rather than a table landing; collision-free return prediction does not guarantee physical net clearance or target accuracy. Engineering margins/gates are not measured confidence bounds or actuator feasibility.

Initial publication status was local-only. Subsequently published as PR #41 at the user’s request.

## Follow-up: receive becomes the default

At the user’s explicit request, physical return page/API defaults now enable receive-after-bounce with a 1.2 s horizon. Timing-only defaults and the generic TimingConfig remain unchanged. Fixed-hit mode is explicitly selectable. Lab settings migrate once to receive mode so saved old defaults cannot hide the change; later explicit selections persist. Research scheduling flags still select their compatible fixed-hit path when no receive policy is specified. Established fixed-hit native fixtures now supply TimingConfig explicitly to retain their original scenario. Follow-up checks: **74 passed, 4 skipped in 17.10 s** (reports/receive-default-tests.log); JavaScript syntax and diff checks passed. Rendering/browser execution remains unverified.

## Follow-up: dedicated table-receive incoming gallery

The original gallery intentionally includes off-table, very fast and wide stress shots. Reusing it as the default receive demo obscured the intended behavior. Receive mode now defaults to eight explicitly defined, bounded table-receive families (standard/faster/higher/diagonal/descending/topspin/sidespin) with deterministic one-draw seed variations. This deliberately changes scenario inputs, not world material, net, aerodynamics, frozen racket calibration, or controller search. No runtime outcome filtering, rejection, hidden resampling, or per-shot physics fitting occurs. The original launch function path remains unchanged for fixed-hit diagnostics and is selectable in receive mode with Incoming shots → Original stress gallery (`launch_set=stress`). Capture, execution and exported flight metadata share the selected launch.

Verification: **112 passed, 1 skipped in 162.50 s**, covering receive-gallery, bounce-receive, Lab, virtual timing, physical return, rail loops and process-lane tests (reports/receive-gallery-tests.log). All eight families in both directions across two seeds (32 independently stepped native no-racket trials) contacted the correct table half at 350–650 ms, without prior net contact. A separate predictor matrix checked 64 launches across four seeds. These finite samples do not prove every possible seed or guarantee controller return success. Tests also cover deterministic launch identity, capture/execution trajectory agreement, metadata, invalid configuration and explicit original-gallery fallback. Existing tests were not weakened to accommodate outcomes.

Wheel build and byte-for-byte source/asset packaging checks, JavaScript syntax, pip check and diff check passed. The full suite was not rerun for this follow-up. Native rendered RGB/browser/Docker acceptance remains unverified; numerical table-contact checks do not substitute for it.
