# Anytime three-rail prototype — 2026-12-12

## What changed

This is a separate experiment from PR #33's interruption/restart-only policy. The physical-return demo has an opt-in **Anytime pipeline → Experimental best-so-far updates** selector (TimingConfig(anytime=True), query anytime=true). Restart-only refresh must be off. The default remains the existing finish-then-refit pipeline.

```text
detection FIFO ──► full capture-time-sorted completed observation history
                         │ latest pending history snapshot
                         ▼
flight optimizer ──► validated provisional estimates ──► completed estimate
                         │ latest pending estimate snapshot
                         ▼
return-hit optimizer ──► fine-replayed feasible incumbent ──► refined solution
                         │ command + reaction delay
                         ▼
                    fixed commitment / racket stroke
```

All three workers execute independently. Intermediate publications wake the scheduler without completing their parent job. Each numerical job owns an immutable input snapshot; newer inputs replace only its pending successor, never its in-progress data. This first prototype does **not** change a residual's observation set mid-iteration, immediately rebase an in-flight return solve onto a different fit, or run unlimited refinement after its bounded search has stopped. Same-segment flight refits warm-start as before; return search now revalidates and warm-starts from its previous racket normal and surface velocity.

## Publication rules

- Flight estimates: native SciPy least-squares iteration callback, positive ranges, geometry rank/covariance and angular residual checks. Provisional iterates are explicitly marked optimizer_converged=False. The unchanged regularized objective must improve on the previous published iterate (and the compatible preceding completed estimate) **on the same fitting snapshot**. Objectives from different histories are not compared as if identical. A published provisional fit is not proof of convergence, calibration, ball identity or spin identifiability.
- Segmentation: provisional states cannot mutate the detector's completed pre/post fit ownership, freeze/confirm a rebound, or bypass impact quarantine. Pre-flight publication must agree with all retained current-snapshot observations and remain before the predicted impact boundary. The first post-impact fit is not provisionally published until rebound ownership has been established. All rows remain retained even when fitting uses a segment-specific prefix.
- Return solutions: predictor contact-validity and fine-step replay checks apply before callback publication. Feasible means contact/predictor-valid **best effort**, not necessarily target_met. Only improving fine-validated objective values are published within an invocation. The best fine-validated candidate remains available even if a later coarse candidate fails replay. No MuJoCo trial, privileged launch/world state or net-removal feedback enters this search.
- New input fit: only the old racket surface is reused, not its old launch or predicted arrival. It is evaluated again against the new estimated incoming flight. Holds, segment changes and epoch changes clear the incumbent. Each publication has a unique ID, source estimate ID, observation version and provisional marker. Separate estimate revisions distinguish intermediate/final estimates from the same snapshot.
- Late output: anytime mode rejects both provisional and final hit outputs once their source estimate has been superseded, including within the same observation version. A segmentation hold also suppresses in-flight old outputs and clears pending return work. Previously issued commands retain the existing command/reaction and commitment semantics; no instantaneous actuator cancellation is claimed.
- Work: validation, curve generation, copies and callbacks consume actual worker wall time. Fine replays for hit publication also consume the search evaluation budget. This is cooperative publication at safe boundaries, not a hard-real-time or robot-reachability guarantee. Existing physics, calibrated contact law, net, objectives, quality bounds, hit/commit deadlines and reaction delay are unchanged.

## Recorded-bearing comparison

Five rotating-order repetitions on each included 17-observation fixture; measured threaded replay with a no-op return lane to isolate estimation. These timings were collected before the final stale-return-output filter (which does not change estimator validation). Shared-host observations, not controlled throughput or physical hit-rate proof.

| Metric (median) | Finish | Restart-only | Anytime |
|---|---:|---:|---:|
| Case22 publications before410ms |8|6|13|
| Case22 longest publication gap |27.64ms|40.63ms|29.43ms|
| Case22 time-sampled age |76.44ms|77.68ms|99.77ms|
| Case22 summed fit wall |80.50ms|85.53ms|234.91ms|
| Case0 publications before410ms |10|6|18|
| Case0 longest publication gap |35.94ms|45.77ms|31.33ms|
| Case0 time-sampled age |78.89ms|81.27ms|97.81ms|
| Case0 summed fit wall |83.69ms|79.50ms|219.35ms|

Anytime counts include provisional and completed publications, not independent converged fits. It produces more updates but this straightforward validation implementation is expensive: repeated quality/impact checks and prediction can slow consumption of newer history. Therefore **more publications are not demonstrated fresher estimates or better hits**. Time-sampled age excludes samples before the first estimate; missing duration is exported separately. All observations are retained; no speedup is inferred from lower optimizer counts.

Reproduce:

    python -m ping_pong_sim.experiments.anytime_pipeline_audit --input tests/fixtures/bootstrap-case22.json --output results/anytime/case22.json --repeats 5
    python -m ping_pong_sim.experiments.anytime_pipeline_audit --input tests/fixtures/refresh-case0.json --output results/anytime/case0.json --repeats 5

Full native physical experiment (rendering required):

    python -m ping_pong_sim.experiments.planning_lane_audit --estimator-policy anytime --case 0 --seed 20261207 --output results/anytime/native.json

Use finish or refresh to select the other policies. Raw recordings and browser exports stay in ignored results/anytime-20261212/. No Docker build/run or hard-real-time guarantee is claimed.

## Initial native evidence (before final stale-output rejection)

A native case0 anytime run exercised9 provisional flight estimates and7 provisional hit solutions, retained17/17frames with zero drops/errors, but missed commitment and made no contact. The following finish-mode run made contact but missed the50mm target tolerance (127.5mm error). These are sequential shared-host runs, not hit-rate statistics. Initial browser acceptance exercised11 provisional estimates and16 provisional solutions and made contact with178.2mm physical target error, outside50mm tolerance. Do not treat these as final-code A/B evidence.

## Final-code verification

- Focused integrated suite: **116 passed, 5 skipped in37.02s**. Includes both numerical rails, actual threaded early handoff/copying, holds and incumbent-generation reset, superseded ordinary estimates, intermediate/final estimates with identical observation versions, monotonic fine-validated candidates and evaluation budgets, plus existing estimator/segmentation/scheduler/demo regressions. Skipped tests remain opt-in native tests; the separate native/browser run is not counted as those test passes.
- Final unified Lab browser acceptance with anytime enabled: **17 provisional flight estimates,8 published provisional hit solutions,30 superseded outputs rejected**,17/17frames, zero drops and solve/page errors. Actual estimation/return-search overlap, per-lane serialization, causal full-history snapshots, selector/config/export, animation/pause/scrub/playhead/download passed. Screenshot inspected. The independently stepped physical case0 **missed commitment and made no contact**; no improvement in physical outcome is claimed. This run overlapped the test suite on the shared host and is not a throughput benchmark.
- Compilation, validator syntax and git diff checks passed. No full-suite, installed-wheel or Docker build/run verification claimed.

The immediate next performance questions are the cost/frequency of validation and prediction, and how to revalidate an incumbent promptly when estimates supersede a busy return solve. This prototype establishes observable, guarded best-so-far publication; it does not establish an optimal update policy.
