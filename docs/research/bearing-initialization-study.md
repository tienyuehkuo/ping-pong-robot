# Initialization improvement and diagnosis

The default gravity seed and objective remain unchanged. Opt-in initialization="staged" fits six position/velocity components with spin fixed to zero (up to 30 additional evaluations), then releases all nine parameters for the usual two-stage fit. The stage shares exact built-in aerodynamics and caches paired residual/Jacobian evaluations. Range penalties/position priors, if explicitly requested, are included in the seed stage too. No regularization or extra sensor data is introduced.

initial_state=BallState is an optimizer starting point, not an added measurement/prior. It must have the first observation epoch; it cannot be combined with staged initialization. Traces begin after initialization; total fit time and rollout counts include initialization. Custom Aerodynamics subclasses cannot use staged initialization.

## Fixed ablation

First 100 launch cases, seed 20261207, same four window/noise conditions and observations as earlier studies. Compare freshly rerun baseline, staged initializer, and explicitly labeled near_truth_DIAGNOSTIC. The diagnostic starts at truth plus deterministic independent Gaussian perturbations: position sigma 1 cm, velocity sigma 0.1 m/s, spin sigma 5 rad/s. It is NOT a deployable method or a fair production performance claim. The staged variant never receives truth.

All variants retain the full final dynamics/objective, max_nfev=100 per final stage and dt=0.01 s. No position prior, range floor, or spin regularization. Rotate variant execution order by launch case; execute sequentially with one BLAS thread. Time includes initialization and diagnostics, excludes held-out future scoring/import startup. Held-out future position is evaluated 200 ms after the observation window; it never chooses an iterate or variant. All failures remain in success denominators.

1,200 fits total. Bootstrap paired success changes and Wilson success intervals are condition-stratified. Returned-error quantiles are conditional on an estimate, so compare failure counts too. Synthetic matched physics only, not hardware validation.

From src:

    python -m ping_pong_sim.experiments.bearing.bearing_initialization_study --cases 100 --output ../reports/bearing-initialization-100-20261207

The angular convention was checked directly: both estimators measure theta from downward gravity. bearing_aero maps z=-cos(theta), while the gravity estimator uses z=+cos(theta); reflecting only the output state is correct. No input-angle reflection was added.
