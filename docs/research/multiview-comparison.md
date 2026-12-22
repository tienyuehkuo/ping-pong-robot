# Frozen paired mono vs two-view comparison (2026-12-07)

## Question and scope

Compare the existing optimized monocular aerodynamic estimator against the new
asynchronous multi-view estimator at 30 Hz per camera. Previous pilot timings
were not paired; no 4–6x advantage is assumed. No estimator/default changes or
tuning on these results. Synthetic free-flight only, with no table/racket
contacts (including trajectories crossing below tabletop height). Not a rally,
rendering, image detector, arm control, smartphone or hardware validation.

## Predeclared datasets (disjoint from the pilots)

- Main paired: seed 20261231, 100 launches, 4 windows, 5 methods = 2,000 fits.
- Independent replication: seed 20270101, same 100-launch protocol = 2,000 fits.
- Bounded sensitivity: seed 20270102, 50 launches, windows 100/200/300 ms,
  11 scenarios, only two-view estimator = 1,650 fits.
- Total 5,650 requested fits; warm-ups excluded. No parameter selection follows.

Broader launch distribution than pilot: initial position
(-1, U[-.4,.4], U[.25,.8]) m, velocity (U[4,10], U[-1.5,1.5], U[.5,3]) m/s,
spin independently U[-150,150] rad/s per axis. This is a declared numerical
stress distribution, not empirically representative of actual rallies.

World frame/table/angle conventions: see multiview-bearing.md. Observer locations
(1.7, ±0.6, .65) m; known 23 ms camera1 clock offset, 7 ms capture phase offset,
±0.5 ms capture-time jitter, 10% independent frame drops, independent 1 mrad
isotropic tangent noise. Camera0 60 Hz stream is generated first; 30 Hz uses
even-index captures with exactly the same noise/drop/time realizations.
Streams are nested over windows. Per-launch random streams are separated from
noise/time/drop streams. Metadata and every row record source and input hashes.

## Methods

1. mono0_30: existing best optimized single-view solver on camera0, 30 Hz.
2. mono1_30: same on camera1 (guards against choosing a favorable single view).
3. mono0_60: same on camera0 at 60 Hz, equal aggregate nominal ray rate to two30.
4. mono0_matched: camera0 30 Hz, single Gaussian stage, gravity-linear
   initialization and tighter integration tolerances matching the new API.
   This is a confounding-control ablation, not a newly tuned default.
5. two30: new two-view solver, both 30 Hz streams jointly.

All share explicit Gaussian spin prior sigma100 rad/s and max_nfev100 per
fitting stage. Old optimized method keeps adaptive cached ODE at rtol1e-5,
atol1e-7, nonlinear gravity initialization, broad bounds, then robust refinement.
New and ablation use rtol1e-7/atol1e-9; two30 uses its joint gravity-linear
initializer and unbounded Gaussian aerodynamic fit. The ablation still retains
the old solver's bounds/stopping rules; it cannot perfectly isolate geometry.
Compare the complete solver packages, do not attribute every speed difference
to geometry. Under five frames the old API refuses to fit: report that as
insufficient input, not an optimizer failure or an enormous speed advantage.

## Fairness, metrics and timing

- Same underlying launches and per-camera observations for all methods; old
  estimates are translated from camera-relative to world coordinates correctly.
- Every method is scored at **window end + 200 ms**, not its own last frame.
  This is at least 200 ms beyond the latest available capture. No extra data.
- Truth: independent RK4 dt0.5 ms with the declared aerodynamic model. All
  estimates replay using that same fine RK4 forecast step (not fitting ODE).
- Capture at each actual timestamp; no fictitious simultaneous ray pairing.
- Warm both APIs once; sequential execution, rotating method order per launch,
  single-thread BLAS; no concurrent benchmark workloads.
- Fit timing includes adapters, initialization, solving and geometric diagnostics;
  excludes generating observations/truth and offline forecast/error scoring.
  Report all-request and returned-only times separately so cheap rejections
  cannot look like speedups. Paired speed ratios use joint-returned cases only.
- Report full denominators, exceptions, non-convergence/conditioning/spin status,
  <=10 cm successes and Wilson95 intervals; errors (median,p90,p95,p99,max)
  conditional on returned estimates; position/velocity/spin errors and nfev.
- Paired bootstrap (2,000 resamples, launch as unit within each window) for
  success-rate differences and joint-returned median speed ratio. No pooled
  independence assumption across nested windows or multiple comparisons.
- 33.3 ms computation threshold is the per-frame interval, not an agreed robot
  deadline. Count returned estimates under it and accurate estimates under it.
  Real-time also needs observation wait, acquisition, planning and arm delays.

## Sensitivity scenarios

All scenarios reuse the launch and measurement random variates, no retuning:
nominal; correctly calibrated baselines 12 cm and 40 cm (versus 1.2 m);
second-camera clock calibration error +1/+5 ms; second-camera world-yaw
calibration error +1/+5 mrad; second-camera Y-position calibration error +1 cm;
truth drag coefficient +10%; truth lift slope +10%; independent-across-camera
AR1 measurement noise with correlation .8 at the scheduled 30 Hz interval
(sqrt(.8) at generating 60 Hz ticks; missing frames have longer lags).
Reported noise sigma stays 1 mrad, estimator physics unchanged. These are
hypothetical sensitivity settings, not measured calibration tolerances.

## Entry point

    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=src \
      python -m ping_pong_sim.experiments.bearing.multiview_comparison \
      --output reports/multiview-paired-20261231 --cases 100 --seed 20261231

Repeat unchanged with seed20270101 in a new directory. Sensitivity uses
--profile stress --cases 50 --seed 20270102. Raw artifacts remain locally in
ignored reports/. Curated results: [full numerical report](../reports/multiview-comparison-20261207.md).

## Verified outcome

All 5,650 requested rows completed and were reconciled: unique keys, source
hashes, per-case input/launch hashes, common targets, stored success counts;
one launch per scenario was independently regenerated to check the hashes.
60 focused tests passed. Both seeds used the frozen protocol unchanged.

Primary paired result (200 launches/window, old camera0 30 Hz vs two30):

- 100 ms: old API cannot accept <5 frames; two30 140/200 within10cm, 14
  insufficient-stream failures, returned median/p95 error7.34/14.03cm.
- 200 ms: 11/200 vs199/200; median/p95 errors37.24/215.42cm vs2.57/6.18cm.
  Returned median/p95 fit24.40/112.28ms vs8.96/13.52ms; joint-returned paired
  median speed ratio2.63x (bootstrap95 2.49–2.83).
- 300 ms: 47/200 vs200/200; errors19.79/63.20cm vs1.35/3.13cm;
  fit31.56/137.25ms vs11.68/19.31ms; paired speed ratio2.75x (2.59–2.99).
- 500 ms: 75/200 vs200/200; errors15.23/56.24cm vs0.65/1.81cm;
  fit60.82/179.18ms vs15.32/23.13ms; paired speed ratio3.86x (3.63–4.13).

This revises the earlier unpaired 4–6x suggestion to a supported ~2.6–3.9x
primary comparison across200–500ms. It remains a complete-package comparison.
The tighter/single-stage monocular ablation is faster than the normal old
solver in some conditions but remains much less accurate (15/38/72 per200 at
200/300/500ms). A60Hz monocular control also remains far behind two30
(26/54/84 per200); improvement is not merely doubling aggregate sample rate.
Both independent runs show the same qualitative result; two30 hits99/100 and
100/100 at200ms, and100/100 in both runs at300/500ms. Wilson95 for199/200
is97.22–99.91%, not a claim of true99.5% population reliability.

### Geometry and calibration

Sensitivity seed20270102,50launches/condition at200ms:
nominal1.2mbaseline50/50;40cmbaseline50/50;12cmbaseline33/50
(p95 forecast16.62cm). A12cmbaseline at100ms reaches only7/50.
Baselines are numerical layouts, not optical field-of-view validated hardware.
At200/300ms all50 estimates meet10cm in the tested single-error scenarios
(clock+1/+5ms,yaw+1/+5mrad,position+1cm,drag/lift+10%,AR1rho.8).
These bounded one-at-a-time results do not guarantee robustness to combined
errors, other directions, worse calibration, real images or outliers.

### Reproducible latency tail (not hard real time)

200ms two30 p99=18.53ms but maximum=340.50ms (seed20261231 case37,
45functionevaluations, correct forecast2.45cmerror). A post-hoc diagnostic,
without changing data/options or replacing original timing, replayed that
same input five times:347.72,356.15,370.78,344.64,325.25ms, always45evaluations.
Raw repeats:reports/multiview-stress-20270102/slow-fit-replay.json.
Thus the expensive case is reproducible. Across main runs199/200 two30fits
at each200/300/500ms window finish within33.3ms; not all do. The model does
not yet support a hard deadline or bounded-latency guarantee. Before live
control, add and validate a deadline/fallback policy; do not simply drop this
outlier or replace it with an average.

### State and uncertainty caveats

At200ms, new solver median initial-position error0.49cm andvelocityerror
0.082m/s vsold48.9cm and1.86m/s. Median spin error remains81.9rad/s,
with all200fits flaggedweak_spin. At300ms median spinerror53.4rad/s;
at500ms15.5rad/s. Neither local covariance nor favorable point errors imply
calibrated safe-to-act confidence or reliable outgoing spin control.

An independent read-only audit found no conclusion-invalidating pairing,
frame/time-transform or truth-leakage defect. It noted accuracy hits include
returned non-converged estimates; the report explicitly shows counts without
explicitnot_converged and all status flags. Primary mono0_30 andtwo30 accuracy
counts do not change when excluding explicitnot_converged; the matchedmono
500ms count changes72to71. Ill_conditioned can mask optimizer non-convergence
in the old API, so the status-derived count is not a formal convergence proof.

**Decision:** Two-view geometry is a strong improvement for these synthetic
200–300ms windows, not proof that the full robot can rally in real time.
Keep30Hz/camera as baseline; baseline width, real-image calibration, spin
uncertainty and the reproducible slow-fit tail remain important engineering
limits. No solver retuning/default changes or publication in this comparison.
