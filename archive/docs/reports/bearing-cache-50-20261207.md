# Shared trajectory cache ablation

400 fits, 50 matched launch cases per condition, default sensitivity evaluation versus cache_trajectory=True. Same objective, seed, budgets and observations; no extra sensors or truth initialization. Verified 400 unique rows, source hashes, all 200 paired input hashes, exactly equal future error/status outcomes.

Median fit ms baseline / cache:

- 100 ms exact: 140.2 / 140.0.
- 100 ms noisy: 241.9 / 239.0.
- 500 ms exact: 232.5 / 213.1.
- 500 ms noisy: 319.8 / 347.7.

Median paired speedup (baseline/cache) and case-bootstrap95:

- 100 ms exact: 1.002 [0.966,1.049].
- 100 ms noisy: 1.007 [0.960,1.026].
- 500 ms exact: 1.034 [1.001,1.062].
- 500 ms noisy: 0.920 [0.869,1.018].

Ratio of runtime medians is not median paired speedup. This small shared-host synthetic experiment does not establish a general speed improvement: computing sensitivities on rejected trial states offsets the benefit of reusing accepted-state rollouts. Leave opt-in, not default.

Initialization diagnosis and caching are separate trials, not an ablation of a combined method. Staged initialization gave no noisy accuracy improvement. No fast-and-accurate production solver is claimed.

Code9855a91, cached report statistics and metadata retained alongside this report. Raw fits in reports/bearing-cache-50-20261207.
