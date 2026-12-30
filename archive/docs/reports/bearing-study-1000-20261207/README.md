# 1,000-case paired bearing study

Completed 8,000 untraced timing fits and 800 separate traced fits. Every input pair and traced input hash matched; all frozen source hashes verified. Focused estimator/study/report tests: 29 passed.

FD -> sensitivity median fit times (ms), <=10 cm counts out of 1,000:

- 100 ms exact: 216 -> 140; 230 -> 232.
- 100 ms, 0.001 rad noise: 363 -> 226; 4 -> 3.
- 500 ms exact: 273 -> 220; 982 -> 981.
- 500 ms, 0.001 rad noise: 423 -> 324; 327 -> 328.

Median paired speedups (case-bootstrap 95%): 1.538 [1.524,1.549], 1.541 [1.527,1.560], 1.256 [1.247,1.263], 1.325 [1.317,1.331] respectively. In the short noisy condition, sensitivities rejected 78 fits for non-positive observation ranges versus zero FD rejections; jointly returned pairs still had median speedup 1.526. This is a reliability regression, not an accuracy improvement.

Both methods have essentially the same physical prediction accuracy. The noisy 500 ms median future error is 19 cm and p95 about 88 cm. The noisy 100 ms errors are metres despite fitting angular noise. Noisy convergence curves often improve bearing fit while worsening held-out position error, consistent with weakly constrained depth/spin and noise fitting, not proof of a Jacobian error. Future truth must not choose stopping times in production.

Next investigation: diagnose the positive-range regression and compare a realistic depth/position prior or reduced-spin regularization on identical cases. Keep sensitivity mode opt-in. Timing remains hundreds of milliseconds, not real-time validated.

Report figures are condition-stratified; orange=FD, cyan=sensitivity. Raw JSONL and complete grid-level summary remain in reports/bearing-study-1000-20261207. statistics.json preserves the numerical report; report.md contains full condition results. Matched synthetic dynamics only; no hardware validation.
