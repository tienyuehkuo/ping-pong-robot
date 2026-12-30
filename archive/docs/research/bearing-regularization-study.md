# Reduced-spin / regularization experiment

Bearings and timestamps remain the only sensor inputs. Aerodynamic coefficients are the existing fixed assumed model. No position prior, range floor, truth initialization or cache variant.

## Fixed candidates and selection

- Full nine-parameter baseline.
- Zero-spin six-parameter position/velocity fit, retaining drag.
- Eight-parameter transverse-spin fit in a fixed plane perpendicular to seed velocity. This is an approximation, not proof that axial spin never matters as velocity changes.
- Full nine-parameter fit with zero-mean isotropic Gaussian spin sigma 30, 100 or 300 rad/s. These are explicit modeling assumptions, not measured spin. Penalty stays quadratic in robust refinement; geometric diagnostics exclude it.

Tuning: first 50 launch cases from seed 20261208, all four existing window/noise strata, six variants =1,200 fits. Within each window choose one non-baseline candidate using noisy tuning cases only: maximize <=10cm held-out prediction count; tie-break by mean error capped at20m (failure=20m), then fixed candidate order. Future labels are allowed for training selection only, never fitting or per-case selection.

Validation: first 100 launch cases from independent seed 20261209; baseline versus the frozen selected candidate per window, both exact/noisy =800 fits. No retuning or candidate switching from validation results. Fresh sequential paired timing, rotating method order, one BLAS thread. Per-condition Wilson intervals and paired bootstrap success difference. Report failures in denominators and conditional error quantiles separately.

All fits: 100 evaluations per final fitting stage, dt0.01s, prediction target200ms beyond observations; no online truth stopping. Model reduction may increase bias and geometric diagnostics are conditional on its restriction. The benchmark has spin uniformly drawn from[-100,100]rad/s peraxis; gains do not establish robustness to a different spin distribution, physical coefficient mismatch, detector errors or hardware.

Run tuning from src:

    python -m ping_pong_sim.experiments.bearing.bearing_regularization_study --cases 50 --output ../reports/bearing-regularization-tune-20261207

Freeze selection.json before running validation:

    python -m ping_pong_sim.experiments.bearing.bearing_regularization_study --cases 100 --selection ../reports/bearing-regularization-tune-20261207/selection.json --output ../reports/bearing-regularization-validation-20261207
