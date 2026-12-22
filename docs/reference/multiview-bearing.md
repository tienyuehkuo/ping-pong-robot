# Asynchronous two-view aerodynamic estimation

Owner authorized this experimental two-observer branch on 2026-12-07. The
monocular solver and its defaults remain unchanged. This is not a change to
course requirements or a completed camera perception stack.

## Coordinate frame (explicit new API convention)

Use one right-handed world frame W, in metres and seconds:

- Origin: centre of the tabletop, at tabletop surface height.
- +X: along the table toward the receiving robot for the current experiment.
- +Y: across the table, chosen so X cross Y = Z.
- +Z: upward. Gravity is (0, 0, -9.81) m/s².
- Standard table bounds: X = ±1.37 m, Y = ±0.7625 m, tabletop Z = 0.

This is a proposed adapter convention, not a relabeling of existing simulator
coordinates. Translate/rotate simulator poses, velocities, spins and camera
poses consistently when connecting it. Only gravity-preserving world-frame
changes are supported by the built-in +Z-up flight model.

Specify each fixed observer using position c in W and a proper rotation matrix
R mapping local ray vectors into W. Identity R means angles already use the
world axes. A physical camera's optical-axis convention must be converted by
its calibration adapter; R is not inferred from the ball trajectory.

Each observation is (theta, phi, timestamp): theta from local **-Z**, phi from
local +X toward +Y, radians. Thus local ray is
(sin(theta)cos(phi), sin(theta)sin(phi), -cos(theta)). This preserves the
existing solver's angle convention; theta is not elevation from the horizon.
World ray u = R * local_ray. Camera intrinsics and distortion correction
must convert pixels into these rays; this module does not process images.

Example test positions: c0=(1.7,-0.6,0.65), c1=(1.7,+0.6,0.65), a 1.2 m
baseline near one end of the table. This is a numerical example, not an
optimized placement or field-of-view/visibility guarantee.

## Time contract: asynchronous is not uncalibrated

Each stream uses its own strictly increasing **capture** timestamps. Frame
rates, start phases and lengths may differ; dropped frames are fine. Across
streams, equal capture timestamps are fine too. There is no frame pairing,
nearest-frame substitution, resampling or interpolated synthetic measurement.

Known clock offset: t_world = t_local + observer.clock_offset_s. All offsets
are in seconds. Unknown offsets, clock drift, exposure/rolling-shutter timing
and network delay are not inferred. Arrival time must not replace capture time.
The return epoch is the earliest corrected observation; forecast times are on
that same common clock. Integration internally uses elapsed seconds to avoid
large absolute-time numerical issues.

## Algorithm and scope

1. Convert both calibrated streams into world rays and stable-sort by corrected
   timestamp, preserving every measurement.
2. Use a joint tangent-plane linear gravity solve to initialize position and
   velocity, with zero spin as an optimizer seed (not a constraint).
3. Jointly fit initial position, velocity and spin to the normalized ray residual
   ((p(t)-c)/norm(p(t)-c) - u)/sigma at every actual capture timestamp.
4. Reuse the aerodynamic adaptive ODE and analytic variational derivatives with
   cached residual/Jacobian rollouts. Reject final negative-range solutions.

Independent Gaussian tangent-noise approximation, scalar or per-camera sigma.
Optional zero-centred spin prior must be explicitly requested; default none.
No robust outlier handling, correlation model or clock calibration yet. At least
two distinct fixed observers and two observations per stream are required;
a rank-deficient gravity initializer is rejected. A nonzero baseline alone does
not guarantee good geometry. Report convergence and geometry-only rank,
conditioning and local standard deviations; these are **not** calibrated
forecast confidence bounds. Weak spin can remain even when position is good.

Only one associated ball in continuous free flight: do not fit across table or
racket impacts. No field-of-view, image detection, occlusion or hardware proof.
No guaranteed latency cap; max_nfev limits optimizer evaluations, not wall time.

## Usage

    from ping_pong_sim.estimation.multiview_bearing import Observer, estimate
    cameras = [Observer([1.7, -.6, .65]),
               Observer([1.7, .6, .65], clock_offset_s=.023)]
    # rows0/rows1: Nx3 theta, phi, capture time in each source clock
    fit = estimate([rows0, rows1], cameras,
                   angular_sigma_rad=[.001, .001], spin_sigma_rad_s=100.)
    predicted_world_positions = fit.predict([future_common_timestamp])

## Sampling baseline update (owner, 2026-12-07)

Use **30 Hz per camera** for subsequent baseline experiments. The two capture
phases remain asynchronous; equal nominal frame rates do not imply synchronized
captures. The runner defaults to 30/30 Hz and accepts explicit --rates-hz A B
for historical reproduction or deliberately mismatched-rate tests.

New run: --output reports/multiview-30hz-20261207 --cases 30. Same 30 launch
seeds and physics/noise assumptions, 7 ms second-camera phase, ±0.5 ms capture
jitter and 10% independent frame drops. At 100 ms only about 3–4 scheduled
frames per camera exist before drops; insufficient-stream errors remain failures
in the full denominator. Noise and drop draws are not paired frame-for-frame
with the historical high-rate run, so this is not a controlled paired rate test.

### Verified 30/30 Hz pilot results

All 90 case/window rows and recorded source hashes verified. Forecast target
remains 200 ms after the latest actual capture; failure cases stay in denominators.

| Window | Within 10 cm | Median / p95 returned error | Median / p95 fit time |
|---|---|---|---|
| 100 ms | 27/30 | 5.78 / 8.94 cm | 6.37 / 7.95 ms |
| 200 ms | 30/30 | 1.98 / 4.59 cm | 8.43 / 11.65 ms |
| 300 ms | 30/30 | 1.05 / 2.66 cm | 10.51 / 12.78 ms |

At 100 ms, three failures had only one surviving frame in one camera; error
quantiles are conditional on the 27 returned estimates. Of those, 24 reported
weak_spin and 3 ill_conditioned (their forecasts were within 10 cm in this
finite sample, but the diagnostics should not be ignored). At 200 ms all 30
reported weak_spin; at 300 ms 29 weak_spin and 1 ok. Fit timing includes rapid
input rejections for failed cases; it excludes forecasting and scoring.

Same small synthetic pilot caveats apply: known poses/clocks, independent noise,
no real images, no hardware or representative-rally validation. The solver was
not tuned on these results.

## Reproducible initial high-rate pilot (historical, not new baseline)

    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONPATH=src \
      python -m ping_pong_sim.experiments.bearing.multiview_bearing_study \
      --output reports/multiview-pilot-20261207 --cases 30 --rates-hz 120 90

Frozen seed 20261230, 30 launches, 100/200/300 ms windows (90 fits), 120/90 Hz,
7 ms phase difference, uniform ±0.5 ms capture-time jitter, 10% random dropped
frames, known 23 ms clock offset, independent 1 mrad tangent noise. Truth uses
RK4 dt=0.5 ms; fitter uses adaptive ODE (rtol=1e-7, atol=1e-9), explicit spin
prior sigma100. Target is 200 ms after the latest actual capture. Timing excludes
truth generation and forecast scoring. Failures remain in success denominators.

Launch distribution: initial position (-1, U[-.3,.3], U[.25,.6]) m;
velocity (U[4,8], U[-1,1], U[.5,2.5]) m/s; spin independently U[-100,100]
rad/s per axis. Entirely synthetic collision-free flight; this is a feasibility
pilot, not a representative rally distribution, paired monocular comparison,
independent deployment validation or hardware benchmark. Stream fingerprints, source hashes, environment and all rows are recorded in
ignored reports/. All 90 unique case/window rows and input fingerprints and all
seven recorded source hashes were reconciled.

### Pilot results (not a holdout or hardware claim)

| Observation window | Within 10 cm | Median / p95 error | Median / p95 fit time |
|---|---|---|---|
| 100 ms | 30/30 | 3.41 / 5.89 cm | 6.89 / 8.89 ms |
| 200 ms | 30/30 | 1.46 / 2.67 cm | 9.44 / 11.62 ms |
| 300 ms | 30/30 | 1.09 / 1.92 cm | 11.90 / 17.48 ms |

No exceptions or optimizer non-convergences. All 100/200 ms fits still report
weak_spin; 300 ms has 15 weak_spin and 15 ok. Good forecast position does not
mean accurate spin recovery. Thirty successes do not establish 100% population
reliability. This is not directly comparable with the earlier monocular studies
because launch distributions and geometry differ. A paired independent study,
baseline/pose/clock-error sensitivity, and actual image-derived observations
are required before claiming a deployment-ready advantage.
