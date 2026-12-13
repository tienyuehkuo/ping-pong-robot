# Latest-input retained-state rails — implementation and native comparison

## Verdict

The default-off `iterative_rails` experiment implements worker-owned latest-input iteration loops, not the earlier fixed-input persistent SciPy-call experiment. **Keep it experimental: this comparison does not show a contact improvement.**

Eight sequential native runs (two cases × two repeats × two modes) processed **136/136 frames**, with **zero drops and zero solve errors**. Latest-input loops committed **3/4 swings**, but made **0/4 physical contacts**. Historical slices committed **4/4 swings** and made **3/4 contacts**. Neither mode met the 50 mm target tolerance. This is a small shared-host comparison, not general hit-rate statistics or a causal cost profile.

## Actual iteration contract

See [the guide and architecture visual](../iterative-rails.md).

1. Two numerical workers are submitted once; each owns its session and runs autonomous iterations.
2. Each iteration reads the latest full upstream snapshot at that boundary: full capture-time-sorted history for flight, latest accepted flight revision for return-hit.
3. Compatible prior numerical candidates survive input changes, including unfinished/unaccepted racket surfaces. Old costs are never compared against new-input costs.
4. One bounded public numerical improvement is performed. Bootstrap, first post-bounce, failed fits and successful-bootstrap-followed-by-refit paths cannot hide a second solve or cold retry within that iteration.
5. Current-input validation gates publication. A newly accepted fit revokes old executable return permission while the retained racket candidate is revalidated; actual safety holds remain authoritative.
6. Workers wait on convergence/no new input, with safeguards of 16 steps/input, 128/lane and a command/reaction deadline. These are cooperative boundaries, not hard preemption.

Candidate/checkpoint state is retained, **not private SciPy Hessian/trust-region state**. Same-segment epoch changes re-express state with the same flight dynamics. A physical segment change resets incompatible state. Individual iterations still include objective evaluations, propagation, validation and export work; they are not guaranteed small wall-time quanta.

The return rail's upstream is the latest **accepted flight estimate**, not unprocessed observations. Camera arrival alone does not cancel return work; a newer accepted estimate does require revalidation. All frames remain retained. Legacy slice return-session semantics are explicitly isolated in `LegacyReturnStepSession`; default and previous experiments remain available.

## Native observations

Seed **20261213**, cases **140** and **124**, default timing/target, `protect_detection=True` in both policies; alternating order by case/repeat. Commitment cutoff **410 ms**, nominal contact **450 ms**. First-publication times are availability, before command/reaction delay.

| Repeat | Case | Mode | First usable flight ms | First return solution ms | Eligible at commit | Execution |
|---|---|---|---:|---:|---:|---|
| 0 | 140 | slices | 161.53 | 214.07 | 2 | contact; target error 336.72 mm |
| 0 | 140 | latest-input | 180.18 | 276.82 | 2 | committed swing; no contact |
| 0 | 124 | latest-input | 186.01 | 249.42 | 2 | committed swing; no contact |
| 0 | 124 | slices | 170.00 | 341.89 | 1 | contact; target error 249.01 mm |
| 1 | 140 | latest-input | none | none | 0 | no committed swing |
| 1 | 140 | slices | 162.72 | 207.43 | 1 | committed swing; no contact |
| 1 | 124 | slices | 155.05 | 211.41 | 2 | contact; target error 151.99 mm |
| 1 | 124 | latest-input | 158.51 | 241.06 | 3 | committed swing; no contact |

Each latest-input run recorded **two worker submissions** and **20, 18, 11, 21** numerical steps respectively (native run order). Repeated-input steps were **5, 6, 2, 5**; changed-input steps were **15, 12, 9, 16**. There were **zero same-lane charged-interval overlaps**. These counts establish scheduling behavior, not numerical-state retention by themselves; focused session/call-count tests establish retention and boundedness.

This corrected implementation does publish timely return solutions in three runs, unlike the older persistent-call experiment's four missing/late commitments. That is not a controlled cross-version improvement claim. In the new comparison those three swings missed the ball; one further run never accepted a usable flight in time. A miss is not a measured successful-return target error. Dominant causes of timing/physical misses have not been profiled or isolated; no speculative attribution to image priority, GIL, bootstrap or validation is made.

Protected detection uses a prewarmed spawned process and worker-local limits/affinity, not an exclusive CPU. Startup is recorded separately. Transport, result handling, numerical work, copying and contention remain charged. Physics, net, frozen racket calibration and deadlines are unchanged; controller inputs remain calibrated RGB bearings only. World state is used only for independent execution/scoring.

## Processing-plot correction

Accepted results use filled colored markers at actual acceptance time. Rejected/unpublishable results use red crosses at emission/end time. Amber markers/arrows are safety holds, not estimates. Blue arrows mean processed observations became available, not that a flight fit already exists. Purple arrows connect accepted return solutions to command handling and label late solutions. Transport/result handling is separate from configured extra delay. The timeline semantics regression covers callback and worker-iteration outcomes, acceptance versus emission, holds, return→command and late-result arrows.

## Verification and reproduction

Selected integrated numerical/scheduler/demo regressions: **139 passed, 4 skipped in 48.58 s**. Skips are opt-in rendering-dependent checks; the native comparison rendered all eight cases. Tests cover full-history next-boundary adoption, worker/session retention, same-segment epoch transport, failed revalidation, segment reset, no hidden bootstrap/refit/cold retry, per-input budgets, FIFO delay charging, source freshness, same-observation hold recovery and execution permission gates. Timeline semantics and diff checks passed before the native run.

Final regression tests completed before native comparisons began; no test workload overlapped those comparisons. The host is still shared, so these are not isolated-host performance measurements. Native browser acceptance passed afterward: two numerical worker submissions, 19 iteration outcome markers, 26 actual/derived handoff arrows, 17/17 retained frames, config round-trip, native frame progression, animation/pause/scrub/replay/speed/export, and zero JavaScript errors. Both the scene and final timeline screenshots were inspected. Focused checks after diagnostic-only label/validation-metadata corrections passed **49 tests, 2 skipped**; optimizer behavior, acceptance gates and the eight-run numerical comparison were unchanged. Configured extra delay is visibly empty when configured to zero; numerical result handling is separate. A pure timeline regression also labels after-commit solutions late even if they meet the nominal hit deadline. No full-suite, installed-wheel, Docker-build/run, hard-real-time, global accuracy or exclusive-CPU claim is made.

Raw local artifacts (ignored): `results/iterative-rails-20261212/native.json`, `native.log`, `tests.log`, `browser/` and final `browser-final/`. Reproduce on an available native display:

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 DISPLAY=:110 MUJOCO_GL=glfw LIBGL_ALWAYS_SOFTWARE=1 .venv/bin/python -m ping_pong_sim.experiments.persistent_rail_audit --output results/iterative-rails-20261212/native.json --seed 20261213 --cases 140 124 --repeats 2 --policies slices iterative
```

The audit used its own temporary Xvfb display. For browser verification use the command in the guide with `RAIL_MODE=iterative_rails`. Defaults stay unchanged; no merge is requested.
