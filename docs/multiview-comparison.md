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
      python -m ping_pong_sim.experiments.multiview_comparison \
      --output reports/multiview-paired-20261231 --cases 100 --seed 20261231

Repeat unchanged with seed20270101 in a new directory. Sensitivity uses
--profile stress --cases 50 --seed 20270102. Raw artifacts remain locally in
ignored reports/. Curated findings and verification will be added below.
