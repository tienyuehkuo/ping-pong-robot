# Bearing-only free-flight prototype

This document describes the gravity-only baseline. The Docker demo now defaults
to the shared aerodynamic flight predictor and nine-state position/velocity/spin
estimation in `bearing_aero.py`; see [bearing-flight-demo.md](../research/bearing-flight-demo.md).
The aerodynamic estimator also supports a confidence-weighted initial position;
see [position-prior API and paired benchmark](../research/bearing-position-prior.md).
An opt-in [explicit RK4 Jacobian experiment](../research/bearing-jacobian.md) compares
forward sensitivities with the unchanged finite-difference default.

This is separate from the shot planner. No camera, table, MuJoCo, collision,
drag or spin is used. A fixed observer is the origin; +Z points down along
gravity, and +X defines arbitrary zero yaw.

Input: an Nx3 array `(theta, phi, time)` with radians and seconds. Theta is
measured from downward gravity; phi rotates from +X toward +Y. Times must
strictly increase. The state epoch is the first timestamp.

`ping_pong_sim.estimation.bearing_flight.estimate` uses a tangent-plane linear least-squares
ballistic initializer and robust nonlinear unit-bearing refinement. It receives
only angles, timestamps and known gravity/noise settings. It never receives the
generated initial state or true ranges. `FlightEstimate.predict(times)` returns
positions in metres relative to the observer.

Rank-deficient observations raise ValueError rather than returning arbitrary
depth. `status` reports optimization/conditioning, not physical accuracy. Noise
can make a truly degenerate geometry appear full-rank. A small angular residual
is NOT proof of correct depth. `state_std` is only a local linearized uncertainty
using supplied isotropic tangent-angle sigma, excluding model and timing error;
it is not a calibrated confidence guarantee.

Run focused tests:

```sh
.venv/bin/python -m pytest tests/unit/estimation/test_bearing_flight.py -q
```

Run reproducible synthetic benchmark (writes a new ignored report directory;
preserve or rename existing output before another run):

```sh
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python -m ping_pong_sim.experiments.bearing.bearing_flight_benchmark
```

The benchmark uses 100 seeded random flights, 6 or 16 observations at 30 FPS,
and 0 / 0.0001 / 0.001 rad tangent-plane noise (600 fits). It evaluates predicted
3D position 200 ms AFTER the final observation, not merely training bearing
residual. Generation uses direct ballistic equations independently of estimator
prediction. Exact-data agreement tests inversion consistency, not real physics
validity. Drag, unknown spin, model mismatch, timing errors, and real-camera
calibration remain outside this first prototype.

## Initial measured results (2026-12-04)

39 focused tests passed, including exact inversion, future prediction, yaw
wrapping, shifted epochs, missing observations, invalid input, vertical
unobservability and weak-depth warnings. The full project suite was not rerun.

600 seeded fits completed (100 cases per configuration). Errors below are
Euclidean position errors 200 ms beyond the observation window, including
returned estimates with warnings, not success-filtered:

| Frames / window | Noise per tangent axis | Median future error | P95 |
|---|---|---|---|
| 6 / 0.167 s | exact | < 1e-10 m | < 1e-10 m |
| 16 / 0.500 s | exact | < 1e-10 m | < 1e-10 m |
| 6 / 0.167 s | 0.0001 rad | 10.2 cm | 58.0 cm |
| 16 / 0.500 s | 0.0001 rad | 0.80 cm | 3.87 cm |
| 6 / 0.167 s | 0.001 rad | 84.0 cm | 7.90 m |
| 16 / 0.500 s | 0.001 rad | 7.35 cm | 35.3 cm |

One short-window high-noise fit was rejected. Among its 99 returned estimates,
one catastrophic extrapolation exceeded 700 km; this is an optimizer/depth
degeneracy, not a plausible flight. Only 52/100 short-window high-noise fits
received status ok; even ok is not an accuracy guarantee. Runtime medians were
about 1.1 ms exact and 2.3-2.9 ms noisy on this host. These timings are not the
shot solver timings.

The weak_depth warning is a heuristic when local position standard-deviation
norm exceeds 25% of estimated initial range. It is not a substitute for
nonlinear multi-hypothesis or profile-likelihood observability analysis.

Raw outputs: reports/bearing-flight-20261204-confidence/{raw,summary}.json.
