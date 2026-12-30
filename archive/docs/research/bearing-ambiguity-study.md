# Constructive bearings-only ambiguity diagnostic

2026-12-07. This diagnoses information in the observations, not optimizer speed.

## Protocol

30 independent launches, seed20261210, five observation schedules, 200ms prediction horizon. States and alternatives are constrained to the same original launch support: p=[2..4,-.8...8,.8..1.5]m, v=[-7..-3,-1..1,1..3]m/s, each spin component[-100,100]rad/s. Known fixed aerodynamic coefficients; free flight only. No changed sensor or inference-time truth.

Offline truth-centered bearing Jacobian SVD and forecast-sensitive combinations propose directions. A bounded line search then evaluates the actual nonlinear shared RK4 predictor for each alternative. We keep the pair with greatest future separation subject to `sqrt(sum(angle_difference_i**2)) / .001 <= 2`. This metric is a descriptive separation in units of the tangent noise scale; it is NOT an exact likelihood-ratio bound for the normalized-noise generator. No claim of a general impossibility theorem or exhaustive ambiguity search. All pair states are saved in ignored raw output.

## Results

- 100ms,7 bearings:25/30 searched cases have a pair >20cm apart at prediction; median greatest found separation51.3cm.
- 100ms,31 bearings:25/30; median49.7cm. Increasing rate alone did not resolve these short-arc examples.
- 250ms,16 bearings:26/30; median34.7cm.
- 500ms,16 bearings:2/30; median7.10cm.
- 500ms,61 bearings:0/30; median4.43cm. Failure to find a pair is NOT proof of uniqueness or an accuracy guarantee.

Example case4,100ms/7: angular RMS difference0.321mrad, whitened separation0.850, future separation1.356m. Both initial states lie within the original launch support, not near the camera origin. See examples.json for complete reproducible state vectors. A second example at500ms/16 differs31.8cm in future position with angular RMS0.483mrad.

Any single point prediction cannot be within10cm of both members when separation exceeds20cm. Their finite bearing differences can be obscured by sensor noise. This is constructive evidence that short-arc failures cannot all be repaired by searching harder. It does not quantify an optimal estimator's population risk, account for temporal priors across hits, or establish that the full approach is a dead end. Longer arcs help in this experiment; they also cost observation latency.

## Next

Separate speed from information: test prefix-only sequential updates and evaluation budgets, then examine observation-time and sampling tradeoffs. Preserve uncertainty and avoid interpreting a small angular residual as an accurate forecast.

## Artifacts and checks

Curated: docs/reports/bearing-ambiguity-20261207/{meta,summary,examples}.json. Raw: reports/bearing-ambiguity-20261207/pairs.jsonl.150 unique condition/case rows; all accepted separations<=2. Tests cover unit-direction derivatives, support boundaries, exact nonlinear verification. Combined aerodynamic/warm-start/ambiguity regressions:31passed.
