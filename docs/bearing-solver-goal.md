# Bearings-only aerodynamic solver goal

Owner request (2026-12-07): continue until fast and accurate under the requirements, or an evidence-backed dead end. No extra sensor channels or publishing.

## Acceptance and scope

`requirements.md` leaves quantitative tolerances, shot distribution, camera rate, compute device and reliability open. Our current experimental yardstick is <=10 cm error 200 ms beyond the final observation, at 1 mrad tangent bearing noise. It is NOT a user-agreed acceptance specification. Report observation duration separately from computation time; 500 ms observation can already be too late for a rally. Smartphone-class CPU and timely interception are the actual requirements; desktop timings are not device certification.

Do not claim success from median improvements. Track success denominator including failures, tail errors, latency percentiles, dependence on launch/spin distribution, and sensitivity to physics mismatch. No inference-time truth or depth inputs. Truth may only be used for explicitly offline diagnostics.

## Current evidence

See bearing-regularization-study.md: prior100 improves independent noisy 500 ms holdout from 32/100 to 58/100 within 10 cm, median fit 319 to 125 ms, p95 error still 31.7 cm. Short-window results remain poor. This is progress, not solved.

## Next work

1. Construct actual pairs of physically admissible trajectories with nearly indistinguishable observed bearings but different future positions. Use exact forward verification, not only a condition number. This diagnoses information limitations but is not a general impossibility proof.
2. Investigate sample-rate/window tradeoffs and budgeted, sequential warm-started updates; do not initialize with ground truth.
3. Investigate faster kernels only after profiling. Preserve baseline and independent holdouts; freeze choices before final validation.

## Latest progress (10:33 UTC)

Constructive ambiguity study complete (150 condition/case pairs), documented in bearing-ambiguity-study.md. Simple warm5/warm15 sequential pilot complete (750 fits), rejected: faster but much worse tail errors. See bearing-sequential-study.md. Warm-start initialization overhead removed and covered by tests. Next: adaptive dense-output flight integration with continuous sensitivities, separately validated before any paired solver experiment. Default remains original RK4.

## Continuation

Resume this goal from the same worktree. Check native goal state and running processes before starting duplicate work. Reconcile completed experiment artifacts and tests. If running under the saved continuation automation, use next_check to rearm that same job while the goal remains active. End autonomous pursuit only on success, evidenced dead end, cancellation, or an external blocker. Explain results plainly to Joseph.

## Progress10:55UTC

Frozen precision-envelope diagnostic completed: 600 fits across 50 launches, 3 windows, 4 noise levels; all 600 input fingerprints unique and selection/source hashes verified. At 500ms, 10cm successes were 49/50 at zero noise, 48/50 at 0.1mrad, 41/50 at 0.3mrad, 31/50 at 1mrad. At 100ms performance stayed poor even noiseless (11/50, 42 non-convergences). Details in bearing-precision-study.md and docs/reports/bearing-precision-20261207. Sensor precision may materially help only on longer windows; no camera feasibility or success claim. Next investigate temporal/sample-rate budgeted updates and independent validation; do not tune on this diagnostic.

## Progress10:52UTC

Frozen adaptive/shared/looser integration validated on100newlaunches/1000fits.
Same success classification in every pair, noisy500ms fits roughly3–4x faster;
median47.5ms(16bearings),59ms(61bearings),p9599/139ms. Still only60/65%
within10cm and early windows1/20%. Not solved. Next precision-envelope
diagnostic separates achievable sensor precision from optimization limits;
no algorithm retuning on validation data.

## Progress11:13UTC: information limit, not tuning

Gaussian-only replacement rejected on independentholdout;Jacobianrescaling
rejected on exactshortarcs. Exactnormalizedsensormodel ambiguity test completed
3.9milliontrialson78fixedpairs with independentlyreviewed mathematicalreduction.
100ms7example has1.356mforecastseparation and>=32.9% conditionalfailurelowerbound
for ANY10cm pointforecaster under equalprior onthatpair; worstfoundpair>=49.1%.
See bearing-pair-risk-study.md for precise conditional/nonpopulation caveats.
No uniformshort-windowcure via numericaltuning. Next finiteoperationalmilestone:
evaluate localforecastuncertainty and disjoint calibration/abstention on longer
windows; report acceptedcoverage versus10cmrisk, not selectiveaccuracy asoverall
success. No newmeasurements or unannouncedlaunchpriors. Activegoalnotcomplete.

## Progress: evidence reconciliation and sampling-rate replication

Uncertainty600fit evidence verified and archived: accepted0/7/25 per100 at300ms37/500ms16/500ms61; accepted successes0/7/23. Abstention is not a complete solution. Sampling-rate180fit pilot verified: at500ms successes17/20/23 per30 at60/120/240Hz, but300ms6/9/8 and nonuniform tails. Frozen independent600fit replication seed20261224 follows unchanged solver; no further rate search if inadequate. See bearing-sampling-rate-study.md for protocol and timing-scope correction. Goal active, no publication or new sensor information.

## Progress11:23UTC: rate gain did not replicate

Independent600fit replication complete and reconciled.500ms success63/65/62 per100at60/120/240Hz,300ms13/19/18. No supported overall accuracy gain from doubling sample rate. Close rate sweep. See bearing-sampling-rate-study.md; keep goal active, solver defaults unchanged.

Next finite milestone: freeze and test robustness of the selected solver at300ms37 and500ms61 under matched physics, ±10% drag coefficient, ±10% lift coefficient, and temporally correlated angle errors with unchanged marginal1mrad variance. Changes are hypothetical sensitivity scenarios, not measured hardware uncertainties. Use same launch cases across scenarios, no truth initialization, unchanged estimator/prior, independent seed20261226,30launches per condition; retain failures, report angular residual versus future error and total latency. No tuning on these outcomes; use them to decide whether a real-world validation path remains credible. Inspect existing physics APIs before implementing. Exact robot thresholds remain open; do not silently choose acceptance criteria.

## Progress11:27UTC: robustness diagnostic reconciled

Frozen360fit robustness study completed/verified (sourcef29c6b8). Nominal500ms17/30success versus correlated13/30; median error8.55to13.43cm despite LOWER angular residual.300ms6/30to2/30.±10%drag/liftslope scenarios mostly similar to nominal within this small sample, not proven robustness. Archive in bearing-robustness-study.md. Goalactive; no defaults changed.

Next method gate: examine covariance-aware measurement residuals for temporally correlated errors. Preserve sign/depth safeguards and priors; test derivatives and independent-noise equivalence before benchmarks. Use fresh seed20261227 for bounded candidate diagnostic; freeze any selection before independent seed20261228. Treatrho0.8as hypothetical known-model diagnostic, not camera calibration or new measurement. Retain iid baseline and compare bothiid/correlated cases; reject universal replacement if independent-noise accuracy/tails regress. Do not continue rate/regularization grids. Existing native continuation owns follow-through.
