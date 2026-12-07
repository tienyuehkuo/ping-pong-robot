# Frozen aerodynamic and sensor mismatch diagnostic

Seed20261226,30launches, two observation conditions300ms37 and500ms61,200ms forecast. Six scenarios: nominal; drag coefficient0.9/1.1times nominal; lift slope0.9/1.1times nominal (lift cap unchanged); correlated measurement innovations rho0.8. Total360fits. These are hypothetical sensitivity scenarios, NOT measured error ranges or robot acceptance criteria.

Unchanged selected adaptive solver, prior100, robust refinement,100evaluations/stage, default nominal aerodynamic parameters. No parameter learning, truth initialization, sensor addition, or tuning on this diagnostic. Fine RK4dt.001 generates all scenario trajectories and scoring truth; this differs from earlierdt.01generators, so only within-study matched comparisons isolate mismatch.

Each case has identical launch state across scenarios and conditions. Physics variants share Gaussian innovations. Correlated scenario uses stationary isotropic world-axis AR1 before tangent projection: z_i=.8z_(i-1)+sqrt(1-.8²)e_i. Every frame retains the same unit marginal covariance before projection and1mrad tangent scale, but temporal dependence differs. Tangent-frame correlation is not exactly0.8 when direction moves. Rates are fixed near120Hz, not tuned.

All cases including failed/nonconverged returns retained. Report10cm success, status counts, future-error tails, angular residual and fit-only latency (forecast/scoring excluded). Low residual with large forecast error must not be interpreted as accuracy. No equivalence between this CPU and smartphone established. No bounce dynamics are tested.

Three new construction tests pass (stationary covariance/correlation, matched launches with distinct observations, repeatability/validation), plus six uncertainty regressions. Freeze source before360fit run. Conclusions are diagnostic; no universal impossibility or success claim from30launches.
