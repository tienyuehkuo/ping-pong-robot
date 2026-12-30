# Segment-local estimator warm starts — 2026-12-12

## Change

The physical-return TableHitDetector now initializes each refit from the previous accepted position, velocity and spin in the same flight segment. Bootstrap and the first post-bounce estimate remain cold; prefit is never used as postfit’s seed, and new detector/rally instances have no shared state. The low-level multiview estimator accepts an optional initial_estimate; other direct callers remain cold by default.

Warm starts only change optimization initialization. They do not add pseudo-observations/priors, alter the spin regularizer, drop old measurements, change physics/calibration, or modify acceptance/segmentation/deadlines. Previous arrays are copied, not mutated. If the earliest corrected epoch changes (for example when an older frame arrives), the aerodynamic model changes, the previous status is unaccepted or its state is invalid, the estimator uses its normal linear seed. No approximate timestamp rebasing or propagation across impacts is introduced.

If a warm fit raises a numerical error or fails the detector’s existing quality gate, the detector retries once cold. Actual measured solve duration includes both attempts. Exported estimator evaluations identify initialization and fallback/retry reasons; optimizer counts refer to the returned optimizer run, not a failed attempt that did not return. They should not be interpreted as comprehensive retry work counters.

## Identical-prefix comparisons

Command:

	source interpreter: .venv/bin/python
	python -m ping_pong_sim.experiments.warm_start_audit --input tests/fixtures/bootstrap-case22.json --output results/warm-start-20261212/case22-comparison.json --repeats 5

Five repetitions alternate cold/warm execution order. Each mode receives exactly the same recorded RGB bearing prefixes and calibration, without simulator state. All runs preserve 17 observations and fit availability. These small measurements do not establish a general speedup:

- Uploaded seed 20261213 / case 22: cold 48 optimizer evaluations / 48 sensitivity rollouts; warm 49 / 50. Median summed fitting wall time: cold 77.73 ms, warm 78.40 ms. Maximum prediction difference at elapsed hit time 450 ms: 4.07e-9 m. Warm starts did **not** improve this case.
- Earlier seed 20261207 / case 0: cold 49 evaluations / 49 rollouts; warm 48 / 49. Median summed fitting wall time: cold 76.89 ms, warm 73.75 ms. Maximum prediction difference: 4.91e-9 m. This is a small, host-specific timing difference, not proof of robust throughput improvement.

Times cover estimator fitting calls, not rendering, planning or complete pipeline execution. Raw per-fit/status/evaluation records are in ignored results/warm-start-20261212/. A cold baseline is reproducible through the experiment’s detector subclass; no user-facing scheduling/physics setting was added.

## Verification

- Final focused suite: **63 passed, 5 skipped in 2.85 s**. Includes exact initial-state reuse, no mutation, unchanged observations, close warm/cold predictions, epoch/model/status/state fallback, numerical and quality-gate cold retries, segment boundaries, new-rally reset, recorded replay, and existing scheduling/causality/bounce tests.
- Separate actual native make_batch(seed=20261213, case=22, physical=True) run: 17/17 images processed, zero queue/stale drops, final prefit retains all 17 observations, no solve exceptions, five actual return-planner calls. Planner input diagnostics show one linear_seed fit (9 observations), then four previous_estimate fits (12, 13, 15, 17 observations).
- Native measured run recorded one racket contact and 10.900 mm actual target error (50 mm tolerance). This is a recorded physical outcome, not a speed comparison with earlier native runs: measured timing changes snapshots/coalescing and selected commands.
- No new browser, full-suite, installed-wheel or Docker verification is claimed. Native Xvfb process was trap-cleaned. No new bounce dynamics or probabilistic uncertainty model was added.
