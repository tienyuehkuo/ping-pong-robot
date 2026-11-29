# Dependency-driven engineering plan

This plan specifies prerequisite order, not a promise that the complete system fits three weeks. No gate below has been executed or passed. Numeric criteria are pending initial measurements and owner agreement.

## Dependency graph

```text
G0: contracts, experiment harness, CPU/rendering feasibility
 |
 +--> G1: forward flight and contact models
 |      +--> G2: inverse shot and racket-impact planning --+
 |                                                       |
 +--> G3: arm mechanics and timed racket-state tracking ---+--> G4: ground-truth returns
 |                                                                    |
 +--> G5: camera/detection/state estimation ----------------------------+--> G6: camera-only returns
                                                                                |
                                                                                +--> G7: two-robot rallies
```

G3 and G5 may develop independently using controlled inputs after G0. The estimator’s dynamics-based stages also depend on the relevant verified G1 models. Integration cannot assume an unverified dependency is correct. Test scaffolds may bypass components only when explicitly labeled; they are not final-demo shortcuts.

## Gate contract and evidence

For every gate record: input envelope, output definition, error tolerance, runtime/memory budget, failure behavior, prerequisite evidence, and regression cases. Record thresholds before acceptance testing. A module is ready when its measured accuracy and timing meet downstream needs, not when its error is zero.

Each evidence bundle contains source revision, environment/hardware, configuration and parameter provenance, seeds, test commands, raw logs, plots/summary, failures, and a pass/fail decision. Actual evidence files will be added when experiments exist; this documentation does not claim results.

## G0 — Trustworthy experiment foundation

Build units/frames/time conventions, state and command contracts, seeded scenarios, logging, and replay. Benchmark a minimal CPU-only physics/arm world with actual camera images and ball detection in Docker on the target host. Verify the CPU rendering path before choosing the simulator.

**Proof:** repeatable outcomes within declared numerical tolerance; measured physics/render/detection cost and RAM; no GPU dependency. Resolve initial resource/camera assumptions. Separate simulation time from wall time and record both.

**Unlocks:** all branches. A simulator with CPU physics but GPU-dependent rendering does not pass.

## G1 — Forward ball and contact models

Build gravity flight, drag, spin-dependent forces/torques, table contact, and moving-racket contact incrementally. Each submodel has its own tests before composition. Prevent tunneling and handle discontinuous contact events explicitly.

**Proof:** analytical gravity cases; timestep convergence; independent reference cases; consistent restitution, friction, angular response, and energy accounting (moving rackets can add energy). Parameter sweeps cover the declared envelope and expose runtime cost. Add measured-data comparisons if available, without mislabeling synthetic verification as physical validation.

**Unlocks:** trustworthy forward evaluation, G2, and the model-based portion of G5.

## G2 — Inverse shots and impacts

First search launch velocity/spin at a fixed position. Then invert racket contact for outgoing ball targets. Test with prescribed impact conditions, without an arm or camera. Define target event/time, separate objective errors, constraints, and search deadline.

**Proof:** forward-generated reachable targets, independent/tighter forward replay, diverse held-out cases, arbitrary or infeasible requests, best-so-far behavior, and CPU latency distributions. Distinguish target reached, search stopped, and proven infeasibility. Multiple launch solutions may be valid.

**Unlocks:** impact intentions for G4, not yet executable robot actions.

## G3 — Constrained arm execution

Select one documented baseline arm or explicitly specified simple model. Verify kinematics, joint limits and actuation. Progress from reachable poses to timed racket pose/velocity tracking, using controlled reference trajectories.

**Proof:** actual achieved racket pose, velocity and timing errors; tracking across the workspace; joint/torque/velocity/acceleration and collision checks. Log failure on unreachable commands. No teleportation or unlimited actuators.

**Unlocks:** executable impact plans in G4. Can proceed independently of inverse-shot development.

## G4 — One-robot returns with true ball state

Requires G1, G2 and G3. Join shot planning, impact planning and arm execution; revise interception choices when motion is unreachable. Use true incoming ball state only as an explicitly labeled scaffold.

**Proof:** legal returns over a fixed input set; target position/velocity/spin errors, impact execution errors, planning deadlines and actuator violations. Classify modeling, planning and execution failures. Preserve this baseline for later perception comparisons.

**Unlocks:** a verified return stack before perception integration. Does not prove a camera-driven robot.

## G5 — Camera perception and interception estimation

Start early with prerecorded synthetic image sequences and known truth. Verify calibration/projection and image detection before temporal reconstruction. Add verified dynamics, state uncertainty, missed frames, blur, noise, latency and occlusion. Sensor timestamps represent acquisition time, not processing completion.

**Proof:** image detection errors, 3D position/velocity errors, spin ambiguity/uncertainty, prediction error at future interception times, and CPU cost. Test whether information becomes available early enough for G3/G4. Use independent held-out sequences and parameter mismatch.

**Unlocks:** G6 only when estimation meets the return stack’s error/timing budget. Perfect spin identification is not assumed.

## G6 — One-robot camera-only returns

Requires G4 and G5. Replace only the ground-truth state source; keep comparable scenarios. Account for image acquisition, estimation, planning, command and actuation delays.

**Proof:** legal-return rate and target errors against the G4 baseline; deadline misses and total CPU/RAM; audit that no privileged ball data enters control. True state remains evaluation-only.

**Unlocks:** two camera-driven players.

## G7 — Two-robot real-time rallies

Run identical controller implementations with separate camera observations and joint feedback. Start cooperative; use randomly requested targets with an explicitly declared feasible sampling policy. Handle arbitrary requests separately.

**Proof:** held-out seeded trials; legal-return rate, consecutive-return distribution, target errors, missed deadlines, total runtime/CPU/RAM, and parameter/observation mismatch. Count legal rallies under the declared rules, not merely repeated contacts. Save full episodes, not just a selected successful video.

**Final acceptance:** both camera-only robots rally under declared physical and compute constraints in real time. Numeric success thresholds still require agreement. No physical-robot transfer claim without physical validation.

## Trial-and-error loop

1. State a falsifiable hypothesis and freeze the test inputs.
2. Predict the expected result and execute the experiment.
3. Compare expected/actual outputs and timing; preserve failed episodes.
4. Localize the fault using controlled substitutions: true state for estimated state, known feasible shots for optimized shots, or known executable motions for planned motions.
5. Change the responsible component, preferably one hypothesis at a time.
6. Rerun the failing case and all affected downstream regressions.
7. Accept or reject based on accuracy, reliability and compute cost; record the evidence.

If an upstream model changes, its own gate and affected downstream gates must be rechecked. A previous pass is not permanent permission to trust changed behavior. Do not tune against the held-out final set.

## Optional learning accelerator

Only after a measured numerical baseline: use a small CPU-trained model, lookup table, or prior-solution warm start to propose candidates. Verify/refine with the physics planner and retain fallback behavior. Compare quality, latency, deadline misses, out-of-distribution failures and training cost on equal budgets. Omit learning if it does not improve the result.

## Three-week execution policy

Prioritize the dependency graph, not arbitrary calendar progression. Timebox feasibility risks, allow independent branches in parallel, and reserve evaluation/packaging time. Never move a dependent component through acceptance because its calendar slot arrived. If a gate fails, diagnose it and explicitly revise the operating envelope, design, or schedule with the owner. Do not silently weaken the final goal.

Defer competitive strategy, optimized custom arm design, moving-base exploration, elaborate UI and ROS 2 adapters unless required for the baseline. Keep interfaces ROS-friendly without making middleware a prerequisite.
