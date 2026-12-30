# Independent validation: reduced spin and spin prior

## Protocol integrity

1,200 tuning fits on seed20261208 selected zero-spin for100ms and full9parameter Gaussian spin prior sigma100rad/s for500ms. Selection was committed507106a before validation. Evaluated800 fits on100 independent seed20261209 launches percondition. All800unique rows, paired input hashes, frozen3source hashes, disjoint tuning/holdout input hashes and selection equality verified. No holdout retuning. Full shared physics; angles/timestamps only; no position prior, rangefloor or truth initialization.

## Main finding: noisy500ms observations

Baseline -> Gaussian spin sigma100rad/s:

- Within10cm:32/100 ->58/100. Paired success difference+26percentagepoints, bootstrap95[+14,+38].
- Median future error:18.64cm ->8.12cm.
- P95 future error:86.34cm ->31.72cm.
- Median fit time:319.32ms ->125.25ms.
- Median paired speedup:2.401x, bootstrap95[1.842,2.629]. Ratio of runtime medians is a different statistic.
- Failed fits:0 ->0;97 regularized fits still flag weak_spin. The prior improves prediction but does not create measured spin observability.

The penalty spin/100 adds a zero-centered Gaussian assumption and remains quadratic even under robust bearing refinement. This discourages noise-explaining extreme spin excursions. It does NOT hold spin fixed at zero, add a measured spin/depth cue, or change the flight physics. Geometric diagnostics exclude prior rows.

## Other conditions and trade-offs

- Exact500ms:99/100 ->99/100;224 ->221ms median. Prior introduces tiny clean-data bias (median error~0.48micrometres vs numerical zero); not a general exact-data speedup.
- Noisy100ms, selectedzero-spin:0/100 ->1/100; median returned error3.07m ->1.89m and229 ->41ms. Not accurate enough. Baseline6failed vszero0failed; conditional-error medians have different denominators.
- Exact100ms, zero-spin:22/100 ->5/100; significant bias; do not adopt zero-spin generally merely for speed.

## Limitations

This is genuine independent-holdout improvement within one matched synthetic distribution, not universal or hardware validation. Benchmark true spin is uniform[-100,100]rad/s peraxis. Different spin distributions and model coefficients may change the bias/variance tradeoff. The regularized500ms method still misses10cm in42/100 cases and takes~125ms median: not real-time-ready. All new behavior remains opt-in; zero-spin is not promoted.

Implementationbef01d8; full raw reports in reports/bearing-regularization-{tune,validation}-20261207; curated summary/meta/pairedtime beside this file.
