# Research and retained evidence

These studies are reproducibility records, not a list of equally recommended production paths. No study, raw local run, curated result or runtime asset was deleted during repository organization. Existing URLs remain valid. Start with the [pipeline documentation](README.md) for current navigation.

## Monocular bearing studies

- [bearing adaptive study](bearing-adaptive-study.md)
- [bearing ambiguity study](bearing-ambiguity-study.md)
- [bearing ar1 study](bearing-ar1-study.md)
- [bearing conditioning study](bearing-conditioning-study.md)
- [bearing flight demo](bearing-flight-demo.md)
- [bearing flight estimator](bearing-flight-estimator.md)
- [bearing initialization study](bearing-initialization-study.md)
- [bearing jacobian](bearing-jacobian.md)
- [bearing large study](bearing-large-study.md)
- [bearing likelihood study](bearing-likelihood-study.md)
- [bearing pair risk study](bearing-pair-risk-study.md)
- [bearing position prior](bearing-position-prior.md)
- [bearing precision study](bearing-precision-study.md)
- [bearing range study](bearing-range-study.md)
- [bearing regularization study](bearing-regularization-study.md)
- [bearing robustness study](bearing-robustness-study.md)
- [bearing sampling rate study](bearing-sampling-rate-study.md)
- [bearing sequential study](bearing-sequential-study.md)
- [bearing solver goal](bearing-solver-goal.md)
- [bearing uncertainty study](bearing-uncertainty-study.md)

## Robot mechanisms

- [Arm design exploration](arm-design-exploration.md): initial requirements audit and candidate mechanisms; no hardware selection or dynamic arm validation yet.

## Physics, solvers and evaluation

- [backprop solver](backprop-solver.md)
- [ball physics](ball-physics.md)
- [contact calibration protocol](contact-calibration-protocol.md)
- [direct contact](direct-contact.md)
- [fixed step extensive study](fixed-step-extensive-study.md)
- [forward flight](forward-flight.md)
- [gradient descent](gradient-descent.md)
- [inverse contact](inverse-contact.md)
- [inverse shot audit](inverse-shot-audit.md)
- [inverse shot](inverse-shot.md)
- [large step sweep](large-step-sweep.md)
- [literature calibration](literature-calibration.md)
- [multiview bearing](multiview-bearing.md)
- [progressive flight study](progressive-flight-study.md)
- [pure flight audit](pure-flight-audit.md)
- [rgb bearing pipeline](rgb-bearing-pipeline.md)
- [stop policy study](stop-policy-study.md)
- [surface contact](surface-contact.md)
- [table hit detection validation](table-hit-detection-validation.md)

## Older viewers and integration guides

- [bearing flight demo](bearing-flight-demo.md)
- [calibrated comparison demo](calibrated-comparison-demo.md)
- [calibrated demo](calibrated-demo.md)
- [contact comparison](contact-comparison.md)
- [contact demo](contact-demo.md)
- [demo](demo.md)
- [interception comparison](interception-comparison.md)
- [interception demo](interception-demo.md)
- [inverse contact demo](inverse-contact-demo.md)
- [inverse replay](inverse-replay.md)
- [multiview comparison](multiview-comparison.md)
- [playground](playground.md)
- [solver comparison](solver-comparison.md)
- [solver flight demo](solver-flight-demo.md)

## Evidence locations

- `docs/reports/`: retained curated machine-readable summaries, figures and selected reports.
- `docs/audits/`: retained compact solver audit records.
- `tests/fixtures/`: versioned reproducibility fixtures.
- `src/ping_pong_sim/data/`: wheel-bundled runtime assets, deliberately separate from research output.
- Root `reports/` and `results/`: ignored local runs, logs and screenshots; preserve locally or deliver as release artifacts.

Offline tools remain in `ping_pong_sim.experiments`, with original module names and invocation via `python -m`. Historical source hashes are not rewritten by this cleanup.
