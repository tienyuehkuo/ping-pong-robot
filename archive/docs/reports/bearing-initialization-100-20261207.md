# Staged initialization and near-truth diagnostic

Verified 1,200 unique fits with matched input hashes and frozen source hashes before subsequent cache changes. 100 launch cases per condition. Default / staged / near-truth diagnostic within-10-cm counts:

- 100 ms exact: 25 / 30 / 100.
- 100 ms noisy: 0 / 0 / 0.
- 500 ms exact: 99 / 99 / 100.
- 500 ms noisy: 36 / 35 / 35.

Median runtime (ms), default / staged / diagnostic:

- 100 ms exact: 139 / 151 / 76.
- 100 ms noisy: 233 / 242 / 243.
- 500 ms exact: 222 / 248 / 113.
- 500 ms noisy: 306 / 356 / 285.

Staged fits add up to 30 zero-spin six-parameter evaluations before the original full fit. This yielded a small exact-short benefit but no noisy benefit and generally increased runtime; not enabled by default.

Near-truth initialization is NOT deployable performance: truth plus fixed Gaussian perturbations (1 cm, 0.1 m/s, 5 rad/s) was supplied only to this diagnostic variant. Exact short success 100/100 vs 25/100 demonstrates an optimization/initialization problem exists without noise. Noisy short success remains 0/100 even from near truth; median error is 2.04 m vs 2.89 m baseline (conditional returned estimates). Noisy long error remains roughly 15-17 cm median. These observations are consistent with weakly constrained noise-sensitive solutions, but do not prove statistical impossibility or isolate all local minima.

34 focused initialization/estimator/study tests passed. Code/protocol 2628308 and isolation regression 0e3fc17. Raw metrics preserved in reports/bearing-initialization-100-20261207; summary/meta curated alongside this report.
