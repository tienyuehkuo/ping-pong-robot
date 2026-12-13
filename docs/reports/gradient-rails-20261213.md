# Continuous gradient rails — 2026-12-13

## Scope and contract

This is the actual gradient-descent experiment requested after returning to main `e0b6c79`: three continuous threads, priority image > flight > return-hit, retained candidates, latest full input read at each iteration boundary, one fixed-rate projected gradient proposal per usable numerical step. Earlier SciPy-wrapper results did not test this design. Default behavior is unchanged; enable **Continuous gradient rails** in Physical camera return. [Contract, diagram and reproduction](../demos/gradient-rails.md).

Normal upstream changes during a step do not discard its valid completed result; next iteration adopts and re-scores new input. Physical segment changes and actual safety holds revoke incompatible results. All image frames/history are retained. No privileged world state enters controller estimation or planning.

## Verification

- Selected 13-file regressions: **117 passed, 3 skipped**, 40.35 s. Includes exact normalized gradient-update tests, finite-difference checks of both real objectives, retained-state/input-change tests, continuous unchanged-input work, immutable histories, native nice ordering/main unchanged, exceptions, explicit priority failure, mid-step upstream publication, and safety-hold rejection.
- Focused final numerical/scheduler set: **34 passed**, 2.46 s.
- Timeline-publication semantic regression, browser-validator JavaScript syntax and git diff checks passed before measured native runs.
- Independent read-only review found no concrete safety-hold ordering or causality issue; reviewer ran no tests.
- No full-suite, installed-wheel or Docker execution is claimed.

## Eight native comparisons

Seed 20261213; cases 140 and 124, two repetitions each, alternating sequential policy order. Native MuJoCo/GLFW under Xvfb with software GL; OPENBLAS/OMP/MKL startup thread caps all 1 for both policies. No heavy tests overlapped the measurements. Raw batches/logs: ignored `results/gradient-rails-20261213/native.json` and `native.log`. Native command is in the linked guide.

| Case | Repeat | Policy | First flight ms | First return ms | Committed swing | Physical contacts | Physical target error m |
|---|---:|---|---:|---:|---|---:|---:|
|140|0|finish|153.41|265.16|yes|0|3.3352|
|140|0|gradient|201.47|none|no|0|3.3352|
|124|0|gradient|151.70|250.41|yes|0|3.3491|
|124|0|finish|156.44|383.08|yes|0|3.3491|
|140|1|gradient|151.06|280.07|yes|0|3.3352|
|140|1|finish|152.04|258.74|yes|1|0.2897|
|124|1|finish|190.41|373.36|yes|0|3.3491|
|124|1|gradient|151.68|261.55|yes|0|3.3491|

All **136/136 frames** were processed with **zero queue/stale drops and zero solve errors**. Gradient: **3/4 committed swings, 0/4 contacts**; finish: **4/4 committed swings, 1/4 contacts**. Neither met the 50 mm physical target tolerance. A valid return plan is not a physical racket contact. These small shared-host measurements establish no general speed or accuracy improvement; keep the experiment default-off.

In case 140 repeat 0, the one computed return proposal passed numerical validation but was rejected by an actual segment hold. This is not normal-new-frame invalidation. The other gradient runs completed three return proposals each; some were also invalidated by segment holds. Hold causality remains visible in job status/source revisions.

### Actual priority and step counts

All four gradient runs read back three distinct native thread IDs and nice levels **image 0, flight 5, return 10**, Linux scheduling policy 0. These are weighted OS priorities, not hard real-time preemption; Python GIL contention/inversion remains possible. Each run submitted exactly **two numerical workers**, not one task per iteration.

| Case/repeat | Worker boundaries | Flight gradient proposals | Return gradient proposals |
|---|---:|---:|---:|
|140/0|25|2|1|
|124/0|26|12|3|
|140/1|26|11|3|
|124/1|31|11|3|

Every recorded numerical proposal reports **gradient_updates=1, optimizer_calls=0**. Boundary counts include unusable-input/segmentation transitions and must not be described as that many gradient proposals. Later frames and safety/segmentation work can produce boundaries without a usable numerical objective.

### Measured per-lane phase totals

Milliseconds summed over actual gradient proposals only, not all wait/segmentation boundaries. Flight handling is the separately measured segmentation/handling remainder; phases do not describe only arithmetic CPU time, because concurrent wall contention is included.

| Case/repeat | Lane | Gradient | Validation | Export | Segmentation/handling |
|---|---|---:|---:|---:|---:|
|140/0|flight|30.22|5.60|10.67|51.41|
|140/0|return|77.15|9.07|8.54|—|
|124/0|flight|66.65|24.51|93.86|85.83|
|124/0|return|230.39|16.92|33.10|—|
|140/1|flight|52.64|39.60|86.27|79.50|
|140/1|return|246.22|23.38|29.02|—|
|124/1|flight|60.64|30.48|75.23|66.56|
|124/1|return|222.03|10.80|24.26|—|

A single gradient proposal is not instantaneous: gradient propagation, incumbent/proposal evaluation, fine validation and output generation remain charged. This report does not infer an unmeasured dominant cost.

## Interpretation and limitations

This changes numerical algorithm, scheduling priority and best-so-far publication semantics together; it is **not an isolated scheduler benchmark**. Flight uses fixed-step RK4 sensitivities (0.01 s) rather than baseline adaptive integration and generates 33 preview points rather than 451 (including the hit endpoint). Fixed scales/rates are documented, not globally tuned. The flight spin prior and calibrated contact law are retained. Return contact-map branch switches and no-impact regions are nondifferentiable; fixed-step rejection can stall. Return objective omits the older search's soft approach penalty. None of these facts alone establishes the observed failure's cause.

The earlier smoke artifact used strict completion-time upstream invalidation and discarded all three returns. It exposed a contract mismatch, was corrected before these eight runs, and is excluded from this comparison. Source-revision and safety-hold tests cover the corrected policy.

## Browser acceptance

Native Lab browser acceptance passed after the sequential comparison: configuration round-trip, all frames, two numerical workers, 29 worker boundaries, one gradient proposal/zero optimizer calls for numerical steps, three distinct native thread IDs with nice 0/5/10, 35 actual handoff arrows, publication outcomes, zero-extra-delay rendering, native animation, pause/scrub/replay/speed and JSON download. Zero JavaScript errors; timeline and full-view screenshots inspected. Browser artifacts are under ignored `results/gradient-rails-20261213/browser/`.

Browser validation exposed a missing physical-response handoff export. The scheduler already recorded handoffs; forwarding that list in `finish_physical` fixed the plot without altering numerical work or the eight-run measurements. A stale validator field was also corrected. Post-fix selected regressions: **14 passed, 1 skipped**; JavaScript syntax and diff checks passed. Browser acceptance is functional verification, not a physical hit-rate claim.
