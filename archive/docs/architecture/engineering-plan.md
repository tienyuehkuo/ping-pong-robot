# Engineering plan: earn trust before building on it

The [design](requirements.md) describes how a return works. This plan answers a different question: **how do we build that system without stacking untested assumptions on top of one another?**

If a robot misses, the camera could be wrong, the ball prediction could be wrong, the planned hit could be impossible, or the arm could have executed it badly. Building everything at once makes these explanations difficult to separate. We will therefore test small pieces with known inputs, connect pieces only after they meet their requirements, and keep simpler tests available when integration fails.

The [goal](requirements.md#the-goal) is a controller intended for a real robot, proved in simulation without using information taken directly from the simulator. Early steps may use exact state to test one piece in isolation; that is a diagnostic, not the proof.

A **gate** below is a checkpoint: evidence required before another component may rely on this one. None has passed yet. The three-week horizon is a constraint, not evidence that every step will fit.

## The order, at a glance

The ball calculations, arm movement, and camera processing have different prerequisites. They are branches, not one long to-do list:

```text
Common foundation: repeatable tests, units/time, CPU simulation and images
    |
    +-- Ball prediction --> shot search --> racket-impact search --+
    |                                                             |
    +-- Arm model --> timed racket movement ----------------------+
    |                                                             |
    |                                      One arm returns balls using exact state
    |                                                             |
    +-- Camera images --> detection --> state estimation ----------+
                                                                  |
                                               One arm returns balls using images
                                                                  |
                                               Two robots rally using their cameras
```

The state estimator also needs the verified ball model when it uses physics to interpret images. Camera detection and basic arm tests can start independently; their final acceptance depends on the accuracy and timing required by the return controller. We should investigate camera/CPU feasibility early, not discover at the end that the selected approach cannot work.

## Step 0 — Make experiments trustworthy and check the platform

**Build:** a small Dockerized experiment that moves a ball, produces actual camera frames without a GPU, and records what happened. Define units, coordinate directions, timestamps, saved inputs, and how to repeat a run. Benchmark a simple arm scene too, without trying to play yet. This is a feasibility experiment, not a full perception implementation.

**Why first:** a meter/centimeter mismatch can look like bad physics. A renderer that requires a GPU violates the hardware constraint even if physics runs on CPU. We need to resolve these foundations before committing to a simulator.

**Test and evidence:** rerun identical inputs, compare results, and record CPU time and memory for physics, image generation, and a basic detection attempt. Identify the reference computer and initial camera settings. Keep simulation timestamps separate from processing time: an image describes the world when it was captured, not when processing finished.

**Ready to build on when:** experiments are reproducible, image generation is genuinely CPU-only, and measurements support a plausible runtime budget. Do not claim final real-time performance from this tiny scene.

## Step 1 — Check forward flight and collisions

**Build:** gravity-only flight first; then air resistance and spin effects; then table and moving-racket contacts. Test each addition before combining them.

**Why before search:** search evaluates many predictions. A bad model can make the search very efficient at finding bad answers.

**Test and evidence:** compare gravity-only flight with an exact textbook calculation. Reduce the time step and check that results settle toward a stable value. Test simple bounces and collisions against independently calculated reference cases. Check friction, spin changes, and energy behavior; a moving racket can add energy, so “energy always decreases” is not a valid universal test. Verify fast balls cannot pass through a table between simulation steps. Save error plots, parameter sources, and runtime measurements.

**Ready to build on when:** errors and runtime meet agreed limits across the chosen range of shots. If physical measurements are unavailable, call this numerical verification, not proof of real-world accuracy.

## Step 2 — Find a shot, then find a hit

**Build:** first search the ball’s outgoing velocity and spin for a requested target. Then search the racket conditions that produce those outgoing values. Use prescribed ball/racket contact states in these tests; do not add arm or camera errors yet.

**Test and evidence:** take a known valid launch, predict its landing state, and give that landing state to the inverse search. It should find a satisfactory launch, although not necessarily the original one. Replay its answer with an independent reference or more accurate simulation settings. Repeat for racket impacts. Include difficult arbitrary requests and cases with no acceptable solution. Record separate position/velocity/spin errors and how long the search took.

**Ready to build on when:** solutions survive forward replay and respect constraints, while time-limited or unsuccessful searches report their status honestly. “The optimizer stopped” must not mean “the target was reached.”

## Step 3 — Make an arm reach timed racket states

**Build:** choose a baseline arm with declared joint and actuator limits. Start by reaching known poses, then move the racket through a requested position and orientation at a requested time and velocity. This branch can develop alongside the ball models.

**Why separate:** we need to know whether a planned racket motion is actually executable before blaming the ball calculations.

**Test and evidence:** compare requested and achieved racket position, orientation, velocity, and timing. Log joint travel, speed, acceleration, torque, and collisions. Try unreachable requests as well as reachable ones. The arm must move through its actuated joints, not teleport the racket to the answer.

**Ready to build on when:** execution errors and timing are bounded over a declared workspace, and impossible requests are rejected or replanned.

## Step 4 — Return balls with perfect ball information

**Requires:** verified ball models, shot/impact search, and arm execution.

**Build:** combine them into one robot that receives the simulator’s exact incoming ball state. This is a temporary test mode that deliberately removes perception errors. The robot predicts interceptions, chooses an executable hit, and commands the arm. If the arm cannot make the hit, revise the interception or return rather than commanding the impossible.

**Test and evidence:** replay a fixed set of incoming shots. Measure legal returns, target errors, achieved impact conditions, planning time, and actuator-limit violations. Keep failed episodes.

**Ready to build on when:** returns are reliable within agreed limits with exact state inputs. This proves the planning-and-motion stack under those inputs, not the camera-driven final system.

## Step 5 — Infer motion from images

**Build:** use synthetic recorded image sequences with known answers. First verify where a known 3D ball appears in an image, then test ball detection, then reconstruct motion from a sequence. Add the verified dynamics model and uncertainty estimates. Introduce frame-rate limits, delay, blur, noise, occlusion, and missed detections.

**Why separate:** image tracking can look good while its 3D estimate is too inaccurate or too late to hit the ball.

**Test and evidence:** compare image detections and reconstructed state with hidden exact state. More importantly, ask where the estimator predicts the ball will be at a future hit time and compare with what actually happens. Measure how much observation time is needed, spin ambiguity, and processing cost.

**Ready to build on when:** the estimate becomes accurate early enough for the measured planning and arm-execution delays. The acceptable error comes from the return stack’s needs, not merely a visually smooth trajectory. If unmarked-ball spin remains too ambiguous, record that limit rather than claiming exact recovery.

## Step 6 — Replace exact information with the camera

**Requires:** Steps 4 and 5.

**Build:** keep the same one-robot return system but feed its state estimator from camera images instead of using true ball state. Include all acquisition, processing, planning, and actuation delays.

**Test and evidence:** run the same incoming-shot cases as Step 4 and compare success rates and target errors. Audit controller inputs so exact ball state cannot leak into planning. Measure end-to-end latency, CPU/RAM, and missed deadlines.

**Ready to build on when:** camera-driven returns meet the agreed accuracy, reliability, and timing limits. A video alone is not evidence of these conditions.

## Step 7 — Let two robots rally

**Build:** run the same verified robot twice, on opposite sides, with separate observations. Start with cooperative returns and randomly requested targets from a declared reachable range; test arbitrary requests separately. Competition is not required.

**Test and evidence:** evaluate many initial conditions, not just a selected successful video. Count legal returns and rally lengths, check target errors and missed deadlines, and measure the whole demo’s resource use. Reserve some scenarios for final evaluation instead of repeatedly tuning against all of them. These reserved scenarios are the **held-out test set**.

Also change physical parameters slightly between the world and the controller’s predictions. A robot that succeeds only when both use identical parameters may be exploiting a perfect-model assumption rather than tolerating realistic error.

**Final milestone:** both robots rally in real time using only allowed observations and physically limited motion, under declared test conditions. Numeric thresholds still need agreement. This is not proof of performance on physical hardware.

## The trial-and-error loop: an example

Suppose the robot repeatedly misses the ball to the left. Do not immediately retune everything. Save the episode and isolate the cause:

1. **Replay with exact ball state.** If the miss disappears, investigate camera estimation or its delay.
2. **If it remains, compare intended and achieved racket contact.** A late or misplaced racket points to motion execution or a bad feasibility decision. Test a previously verified executable motion.
3. **If the racket motion is correct, compare predicted and actual outgoing ball state.** A disagreement points toward contact-model parameters or implementation.
4. **If outgoing state matches but the landing does not, test the flight model.** Check forces, parameters, time steps, and coordinate conventions.
5. **Change the suspected cause and repeat the saved episode.** Then rerun earlier tests to make sure the change did not break working behavior. Those reruns are regression tests.

One replay may not identify a unique cause, and several faults can coexist. These substitutions narrow the problem; they are not shortcuts allowed in the final demonstration.

## What counts as proof, and when we move on

For each checkpoint, agree on its input range, acceptable output errors, runtime budget, and failure behavior. Keep the source revision, machine/environment, scenario configuration, physical-parameter sources, random seed, test command, raw results, and summary plots. A seed is the saved starting value that makes randomized tests repeatable.

A component is ready when its measured performance is good enough for the next component—not when its error has been driven to zero. If an upstream component changes, rerun its tests and the affected downstream tests. Keep synthetic verification distinct from validation against physical measurements.

With only three weeks, investigate risky assumptions early and allow independent branches to proceed in parallel. Do not declare an unpassed checkpoint complete because a calendar date arrived. If a prerequisite cannot meet its requirements, explicitly revisit the design, tested shot range, or schedule with the owner. Partial milestones do not silently replace the final goal.

Only add a learned search accelerator after measuring a working numerical baseline. Compare time, accuracy, reliability, training cost, and fallback behavior on equal CPU budgets. Custom optimized arm designs, competitive strategy, moving-base exploration, elaborate graphics, and a ROS 2 adapter remain deferred unless evidence makes them necessary.
