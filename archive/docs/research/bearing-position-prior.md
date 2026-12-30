# Confidence-weighted initial position

The spin-aware `bearing_aero.estimate` now accepts an optional Gaussian
position measurement. Both arguments must be supplied:

```python
fit = estimate(
    observations,
    initial_position=measured_position,        # shape (3,), metres
    initial_position_cov=position_covariance, # shape (3,3), metres squared
)
```

Use observer-relative right-handed +Z-up coordinates, at the **first observation
timestamp**, not necessarily the opponent contact timestamp. An earlier contact
measurement must be propagated to this epoch with its uncertainty. Camera pose
and timing uncertainty must be included when constructing the covariance.
The objective assumes the supplied position measurement is independent of the
bearing errors. A position inferred from those same images cannot simply be
counted as another independent measurement without handling the correlation.
The covariance must be finite, symmetric and positive definite; correlated and
anisotropic errors are supported. This is not a hard position lock. Smaller
covariance gives stronger influence; a biased overconfident prior can make
predictions worse. The current broad state bounds still apply.

The objective adds `L^-1 (position - measurement)` to the normalized bearing
residuals, where `L L^T = covariance`. Position residuals remain quadratic
Gaussian terms during robust bearing refinement. The anchor also informs the
initial depth seed. Without a prior the existing bearing-only path is preserved.
Jacobian rank, condition and local state standard deviations include the prior;
they do not prove that bearings alone identify the state. Spin can remain
unobservable or weak. The local uncertainty is not a full multimodal posterior
or an uncertainty estimate that accounts for model mismatch. Standard deviations
use the geometric Jacobian, not robust-loss-adjusted information or a calibrated
posterior covariance.

## Reproducible paired evaluation

From an environment with this package and its test dependencies installed:

```sh
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 python -m ping_pong_sim.experiments.bearing.bearing_position_prior --cases 100 --output reports/position-prior/raw.json
python -m pytest tests/unit/estimation/test_bearing_aero.py tests/unit/estimation/test_bearing_flight.py -q
```

Each seeded incoming flight has seven noisy bearings at 60 Hz (100 ms total),
0.001 rad noise per tangent axis, and random position, velocity and spin. Each
case compares no prior against independent noisy position measurements with
2 cm and 10 cm per-axis standard deviation. The same bearing observations and
standard-normal anchor perturbation are reused across comparisons. Reported
error is 3D position **200 ms beyond the last observation**, a proxy for
interception prediction, not an executed racket interception or crossing-time
benchmark. All returned fits, including warnings and non-convergence, contribute
to errors; failures remain in the raw report and failure/returned counts. Error
percentiles are conditional on a returned estimate. Within-10-cm counts use all
requested cases as the denominator. The experiment evaluates the complete
prior-assisted estimator, including prior-informed initialization; it does not
isolate the Gaussian objective term from its effect on optimizer convergence.

Synthetic generation and estimation share the aerodynamic predictor. This tests
inversion and the value of additional measurements under matched dynamics,
not independent physical validity, real-camera accuracy or calibrated coverage.
The initial-position measurement is simulated by perturbing truth; the fitter
receives only that noisy measurement and covariance, never exact truth.

This change adds the estimator API, tests and benchmark only. Existing browser
demo controls remain bearing-only. Audio detection, table-plane projection,
rally tracking and bounce transitions are not implemented here.

## Measured results (2026-12-04)

Seed 20261204, 100 paired flights / 300 fits, 70 evaluations per optimization
stage. Every fit returned an estimate; warning and non-converged results are
included, without success filtering.

| Position measurement sigma per axis | Median future error | P95 | Within 10 cm | Better than no prior |
|---|---|---|---|---|
| None | 3.615 m | 18.691 m | 0/100 | — |
| 2 cm | 1.962 m | 7.394 m | 1/100 | 59/100 |
| 10 cm | 1.913 m | 7.364 m | 6/100 | 61/100 |

The 2 cm prior reduces the median error by about 46%, but this short-window
configuration is **not reliable enough for interception**. Most fits still
report non-convergence, spin bounds, weak spin or ill-conditioning; only 1, 6
and 5 respectively report `ok`, itself not an accuracy guarantee. The weaker
10 cm prior slightly outperforming the 2 cm prior underscores that stronger
position information does not cure the nonlinear optimization/spin problem.
Neither setting improves every case. Median fit time is about 260–276 ms on
this host, so no real-time claim is made.

Raw runs are preserved locally in
`reports/bearing-position-prior-20261204-100/raw.json`; the earlier 12-case
pilot remains in `reports/bearing-position-prior-20261204/raw.json`.
Focused estimator/demo tests: 70 passed, 1 optional native-render test skipped.
The full project suite, Docker and browser rendering were not rerun.
