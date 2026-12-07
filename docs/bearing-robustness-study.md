# Frozen aerodynamic and sensor mismatch diagnostic

Seed20261226,30launches, two observation conditions300ms37 and500ms61,200ms forecast. Six scenarios: nominal; drag coefficient0.9/1.1times nominal; lift slope0.9/1.1times nominal (lift cap unchanged); correlated measurement innovations rho0.8. Total360fits. These are hypothetical sensitivity scenarios, NOT measured error ranges or robot acceptance criteria.

Unchanged selected adaptive solver, prior100, robust refinement,100evaluations/stage, default nominal aerodynamic parameters. No parameter learning, truth initialization, sensor addition, or tuning on this diagnostic. Fine RK4dt.001 generates all scenario trajectories and scoring truth; this differs from earlierdt.01generators, so only within-study matched comparisons isolate mismatch.

Each case has identical launch state across scenarios and conditions. Physics variants share Gaussian innovations. Correlated scenario uses stationary isotropic world-axis AR1 before tangent projection: z_i=.8z_(i-1)+sqrt(1-.8²)e_i. Every frame retains the same unit marginal covariance before projection and1mrad tangent scale, but temporal dependence differs. Tangent-frame correlation is not exactly0.8 when direction moves. Rates are fixed near120Hz, not tuned.

All cases including failed/nonconverged returns retained. Report10cm success, status counts, future-error tails, angular residual and fit-only latency (forecast/scoring excluded). Low residual with large forecast error must not be interpreted as accuracy. No equivalence between this CPU and smartphone established. No bounce dynamics are tested.

Three new construction tests pass (stationary covariance/correlation, matched launches with distinct observations, repeatability/validation), plus six uncertainty regressions. Freeze source before360fit run. Conclusions are diagnostic; no universal impossibility or success claim from30launches.

## Results (frozen source f29c6b8)

All360fits completed,360unique inputs,12groups of30; recorded source hashes verified. No exceptions; nonconverged returns included in scoring. Artifacts:docs/reports/bearing-robustness-20261207.

At300ms: nominal6/30within10cm; drag-low7,drag-high5,lift-low7,lift-high6; correlated2/30. At500ms: nominal17/30; drag-low16,drag-high16,lift-low17,lift-high17; correlated13/30. This small diagnostic does not establish statistical equivalence of physics variants.

Correlated noise worsens median forecast error from27.3to42.7cm at300ms and8.55to13.43cm at500ms. Its p95errors are2.50m and54.7cm versus nominal1.04m and41.5cm. Yet median angular residual FALLS from1.31to0.915mrad and1.35to1.08mrad respectively. Good fit to observations is not a forecast-accuracy certificate. Correlated p95fit times340/252ms versus nominal86/107ms.

The±10% physics scenarios do not remove the existing ambiguity/noise limitations; similar residuals can also absorb coefficient errors into state/spin. This is not validation of physical coefficients. Main new actionable diagnostic: temporal independence assumption matters, and treating correlated angular errors as independent can produce misleadingly small residuals. No estimator change or tuning from these30cases. Next bounded candidate: covariance-aware measurement weighting, with derivative/sign tests and fresh paired training/validation cases, not stronger launch priors or added sensors. Do not assume actual camera correlation equals0.8.
