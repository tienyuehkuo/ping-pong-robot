# Research and retained evidence

These studies are reproducibility records, not a list of equally recommended production paths. No study, raw local run, curated result or runtime asset was deleted during repository organization. Existing URLs remain valid. Start with the [pipeline documentation](README.md) for current navigation.

## Monocular bearing studies

- [bearing adaptive study](research/bearing-adaptive-study.md)
- [bearing ambiguity study](research/bearing-ambiguity-study.md)
- [bearing ar1 study](research/bearing-ar1-study.md)
- [bearing conditioning study](research/bearing-conditioning-study.md)
- [bearing flight demo](research/bearing-flight-demo.md)
- [bearing flight estimator](reference/bearing-flight-estimator.md)
- [bearing initialization study](research/bearing-initialization-study.md)
- [bearing jacobian](research/bearing-jacobian.md)
- [bearing large study](research/bearing-large-study.md)
- [bearing likelihood study](research/bearing-likelihood-study.md)
- [bearing pair risk study](research/bearing-pair-risk-study.md)
- [bearing position prior](research/bearing-position-prior.md)
- [bearing precision study](research/bearing-precision-study.md)
- [bearing range study](research/bearing-range-study.md)
- [bearing regularization study](research/bearing-regularization-study.md)
- [bearing robustness study](research/bearing-robustness-study.md)
- [bearing sampling rate study](research/bearing-sampling-rate-study.md)
- [bearing sequential study](research/bearing-sequential-study.md)
- [bearing solver goal](research/bearing-solver-goal.md)
- [bearing uncertainty study](research/bearing-uncertainty-study.md)

## Controller timing

- [Real-time replay](research/real-time-replay.md): recorded camera pictures played to one controller on a real clock; open loop.
- [Gazebo speed test](research/gazebo-speed-test.md): whether Gazebo and its cameras keep up with real time in Docker.
- [One return in Gazebo](research/gazebo-one-return.md): the camera-only controller returns served balls live, in real time.
- [Two-robot rally in Gazebo](research/gazebo-rally.md): two camera-only controllers play each other live, in real time.
- [TX60 arms in Gazebo](research/gazebo-arms.md): jointed arms hold the rackets, compared with the real arm's limits.
- [Ball physics](../../docs/design/ball-physics.md): the ROS 2 controller's model of flight and contact, compared with Gazebo.
- [Fitting a flight to sight lines](../../docs/design/flight-fit.md): how the ROS 2 controller finds position, velocity and spin, compared with Gazebo.
- [Noticing hits and starting new flights](../../docs/design/flight-tracker.md): how the ROS 2 controller decides which sight lines belong together, tested on Gazebo hits.
- [Planning a hit](../../docs/design/hit-planner.md): how the ROS 2 controller chooses where to hit the ball, and how the racket must meet it.
- [Can a UR15 play these swings?](../../docs/design/ur15-arm.md): what the arm can follow, and how far it lags in Gazebo.
- [Moving the racket to the ball](../../docs/design/racket-path.md): the smooth curve on which the ROS 2 controller moves the racket.

## Robot mechanisms

- [Arm design exploration](research/arm-design-exploration.md): initial requirements audit and candidate mechanisms; no hardware selection or dynamic arm validation yet.

## Physics, solvers and evaluation

- [backprop solver](reference/backprop-solver.md)
- [ball physics](reference/ball-physics.md)
- [contact calibration protocol](reference/contact-calibration-protocol.md)
- [direct contact](reference/direct-contact.md)
- [fixed step extensive study](research/fixed-step-extensive-study.md)
- [forward flight](reference/forward-flight.md)
- [gradient descent](reference/gradient-descent.md)
- [inverse contact](reference/inverse-contact.md)
- [inverse shot audit](research/inverse-shot-audit.md)
- [inverse shot](reference/inverse-shot.md)
- [large step sweep](research/large-step-sweep.md)
- [literature calibration](research/literature-calibration.md)
- [multiview bearing](reference/multiview-bearing.md)
- [progressive flight study](research/progressive-flight-study.md)
- [pure flight audit](research/pure-flight-audit.md)
- [rgb bearing pipeline](reference/rgb-bearing-pipeline.md)
- [stop policy study](research/stop-policy-study.md)
- [surface contact](reference/surface-contact.md)
- [table hit detection validation](reference/table-hit-detection-validation.md)

## Older viewers and integration guides

- [bearing flight demo](research/bearing-flight-demo.md)
- [calibrated comparison demo](research/calibrated-comparison-demo.md)
- [calibrated demo](research/calibrated-demo.md)
- [contact comparison](research/contact-comparison.md)
- [contact demo](research/contact-demo.md)
- [demo](research/demo.md)
- [interception comparison](research/interception-comparison.md)
- [interception demo](research/interception-demo.md)
- [inverse contact demo](research/inverse-contact-demo.md)
- [inverse replay](research/inverse-replay.md)
- [multiview comparison](research/multiview-comparison.md)
- [playground](research/playground.md)
- [solver comparison](research/solver-comparison.md)
- [solver flight demo](research/solver-flight-demo.md)

## Evidence locations

- `docs/reports/`: retained curated machine-readable summaries, figures and selected reports.
- `docs/audits/`: retained compact solver audit records.
- `tests/fixtures/`: versioned reproducibility fixtures.
- `src/ping_pong_sim/data/`: wheel-bundled runtime assets, deliberately separate from research output.
- Root `reports/` and `results/`: ignored local runs, logs and screenshots; preserve locally or deliver as release artifacts.

Offline tools remain in `ping_pong_sim.experiments`, with original module names and invocation via `python -m`. Historical source hashes are not rewritten by this cleanup.
