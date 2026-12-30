# During-optimization range penalty: 100-case ablation

Completed and verified 1,200 fits: 100 seeded launch cases per condition, default versus 0.25 m and 0.5 m signed-range floors. All three variants share identical inputs; source hashes and row uniqueness checked. No position prior or spin regularization.

Within-10-cm predictions out of 100 (default / 0.25 m / 0.5 m):

- 100 ms exact: 25 / 25 / 25.
- 100 ms noisy: 0 / 0 / 0.
- 500 ms exact: 99 / 99 / 97.
- 500 ms noisy: 36 / 36 / 35.

Short noisy fits: baseline 5 near-zero/invalid-range rejections; 0.25 m penalty 5 floor-violation rejections; 0.5 m penalty 2 floor-violation rejections. Thus this soft penalty implementation did not reliably produce feasible replacements. It is not a hard constrained solve. Returned median future errors were 2.893 / 2.897 / 2.917 m, conditional on returned estimates (95/95/98 estimates). This is not evidence that rejection reduction improves prediction.

The 0.25 m penalty leaves noisy 500 ms median error unchanged at 0.15147 m; p95 remains 0.76642 m. Median fit times default / 0.25 m are 363 / 371 ms. On short noisy fits median times were 270 / 291 ms. No accuracy or speed benefit established.

The 0.5 m floor excludes two true long-window trajectories in this cohort; it causes two rejections in each long-window condition. This illustrates the cost of an incorrect exclusion assumption. No calibrated hardware bound exists here; floors are exploratory.

Conclusion: keep disabled by default. A hard-constrained formulation or penalty continuation would be needed to enforce the bound reliably; even successful range feasibility alone cannot resolve the broader depth/spin ambiguity. Do not interpret the soft-penalty failure as proof that a hard constraint cannot help.

Implementation and runner saved in commit 547df17. Parent verified 31 focused estimator/study tests plus one direct active-range residual Jacobian and robust-weight test. Raw metrics/summary/meta remain in reports/bearing-range-100-20261207.
