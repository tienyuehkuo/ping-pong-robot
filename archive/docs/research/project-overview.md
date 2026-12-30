# Historical project overview

Preserved from the pre-cleanup README. Status counts and development horizons below are historical, not current verification. Standalone container recipes have been removed; native research launches are shown for historical studies, while integrated modes use the Lab. Historical numerical claims are unchanged. Start with the [current README](../../README.md) and [documentation index](../README.md).

# Ping-Pong Robot

## Camera-driven physical return demo

[Closed-loop Docker demo](../demos/closed-loop.md): RGB estimates → delay-aware
return plan → finite moving racket → independently stepped contact → outgoing RGB.
Run `docker compose up --build`, then open
http://localhost:8776. Racket limits excluded; actual Docker execution unverified.


**Can two robot arms learn enough about a moving ball from ordinary camera images to keep a game of table tennis going?** This project aims to build the software that makes that possible, and demonstrate it entirely in simulation.

Imagine a virtual table with a robot on each side. Each holds a racket and has one camera. A ball comes toward the first robot. The robot must work out where the ball is going, choose a return, and move its racket into the right place at the right time. The second robot must then do the same. The final demonstration is a continuous rally between these two robots, running in real time on CPU-only hardware.

This is **not a scripted animation**. A successful return must come from camera observations, predictions, and commands to a physically limited arm. The long-term motivation is to make the controller useful on a real robot; no physical robot is available for this project.

## Incoming-ball solver comparison (full interaction)

    docker compose up --build

Open http://localhost:8776/lab/comparison/. Uses the existing interception scene and controls:
**incoming ball → moving racket collision → outgoing flight**, independently
stepped in MuJoCo for each solver. Both full interactions play **side by side**
on the same incoming shot and target, with a shared clock, camera and controls.
Both finite-difference and backpropagation branches use the **same frozen calibrated
contact model**; only the inverse-flight gradient method differs.
See [comparison instructions and verification limits](interception-comparison.md).

## Saved pure-flight benchmark playback

    MUJOCO_GL=osmesa python -m ping_pong_sim.demos.solver_flight_demo --port 8770

Open http://localhost:8770. Includes all 1,000 saved case pairs, synchronized
playback, and separate predicted-flight and independent MuJoCo modes.
See [native research instructions and verification limits](solver-flight-demo.md).

## Calibrated contact comparison

Run the baseline and calibrated controllers side by side:

    MUJOCO_GL=osmesa python -m ping_pong_sim.demos.calibrated_comparison --port 8768

Open http://localhost:8768. See the [demo guide](calibrated-demo.md),
[calibration protocol](../reference/contact-calibration-protocol.md),
[visual report](../reports/calibrated-contact/calibrated-contact-report.pdf),
and [repository layout](../architecture/repository-layout.md).

## What the robot needs to figure out

A ball’s **state** means its position, velocity, and spin. Velocity includes direction as well as speed; spin includes the axis and rate of rotation. These matter because gravity, air resistance, spin, and collisions all affect where the ball goes.

Consider one return. We want the ball to land near a chosen point on the opponent’s side, traveling with a desired velocity and spin just before it touches the table. To do that, the robot must solve several different problems:

1. **See the incoming ball.** A camera gives images, not exact 3D coordinates. Several images and a physical model help estimate the ball’s current state.
2. **Predict its path.** From that estimate, calculate where and when the ball could be intercepted.
3. **Work backward from the desired return.** Find an outgoing velocity and spin that would carry the ball toward the requested landing state.
4. **Work out the hit.** Given the incoming ball, determine how the racket should be oriented and moving at contact to produce that outgoing state.
5. **Execute the hit.** Find joint motions that bring the racket there in time without demanding impossible speed or force from the arm.
6. **Observe again.** New images may reveal a prediction error, so the robot updates its estimate and plan while there is still time.

These calculations depend on one another. A good launch prediction is useless if the arm cannot execute the required hit. A perfectly moving arm still misses if the ball estimate arrives too late.

## Prediction versus inverse search

A **forward predictor** answers: “If the ball starts here with this velocity and spin, what happens next?”

An **inverse search** answers: “What starting velocity and spin would produce the outcome we want?” It can try candidate starting states, use the forward predictor to evaluate them, and improve the candidates until it finds a satisfactory shot or runs out of its allotted time.

For the current rigid sphere–surface contact law, we can instead invert the impact analytically in an impulse-aligned shot frame, then verify the result with the forward contact predictor. Search remains useful for approximate targets, richer material laws, and arm constraints. A small neural network might later accelerate numerical search, but would not replace verification.

## Two systems, not one omniscient robot

The **world simulator** acts as the virtual physical world: it moves the ball and arms, handles collisions, and produces camera images.

The **controller** acts as the robot’s mind: it receives those images and information about its own joints, estimates what is happening, and issues movement commands. It must not secretly read the simulator’s exact ball state. We may use that exact state in development tests to isolate failures, but not as the final robot’s perception.

## What we are committing to—and what is still unknown

The goal is two robots rallying, with each return attempting a randomly requested target state. Competition and choosing deliberately difficult shots come later. The target must obey table-tennis rules and may not be physically achievable; the software needs to distinguish a successful shot from merely the best candidate it found.

The stated development horizon is three weeks. Other constraints are CPU-only computation, a Dockerized desktop environment, one ordinary RGB camera per robot, and no specially marked ball. The intended compute ceiling is smartphone-class, but a concrete reference machine and camera specification have not yet been selected. This combination is ambitious; feasibility is not established.

Rust, C++, MuJoCo, and Gazebo are possibilities, not decisions. Android is not required. Future connection to ROS 2—a robotics messaging and integration framework—should remain possible, but building a ROS 2 adapter is not part of the current demonstration.

## How to read the rest

- [Historical native launcher](demo.md) — archived random-ball browser study; use the Lab for the supported application.
- [Design and requirements](../architecture/requirements.md) explains each component, why it exists, its inputs and outputs, and the limits of the proposed approach.
- [Visual inverse-shot replay](inverse-replay.md) — all six objectives, same-target scale presets, velocity/spin arrows, and buffered actual MuJoCo playback with measured errors.
- [Generic inverse shot search](../reference/inverse-shot.md) — optional 3D state/time goals with error-scale priorities; prototype, no intermediate bounces.
- [Interactive contact comparison](contact-comparison.md) — native MuJoCo-rendered prediction versus independently simulated contact, with full approach/rebound trajectories.
- [Random contact animation](contact-demo.md) — fixed impact point, random incident velocity/spin, and slow-motion rebound visualization.
- [Analytical inverse contact](../reference/inverse-contact.md) — solve racket normal and contact-point velocity directly from desired outgoing velocity/spin, with explicit feasibility checks and forward replay.
- [Inverse racket MuJoCo demo](inverse-contact-demo.md) — random incoming/target states, solved racket motion, and four-scale closest-match fallback for incompatible requests.
- [Shared contact prediction](../reference/surface-contact.md) — sphere–surface impulse mechanics, separate table/racket laws, and explicit validation limits.
- [Engineering plan](../architecture/engineering-plan.md) explains what must work before we build on it, how to test each step, and what evidence counts as progress.

## Side-by-side return comparison

Run `python -m ping_pong_sim.demos.solver_comparison --port 8767` for the
[native two-solver demo](solver-comparison.md): two-stage solver on the
left, direct racket-to-final-target solver on the right, identical incoming
ball/target/scales, separate actual MuJoCo executions and synchronized cameras,
pause/scrub/replay and all six error-scale controls.

## Direct racket-to-target solver

The [direct contact solver](../reference/direct-contact.md) searches racket orientation
and contact-point velocity against the original final-state target, composing
our own forward contact and flight predictors. It does not use MuJoCo inside
the controller, does not solve an intermediate launch-state target, and adds
no net-clearance objective. Fixed or optimized post-hit arrival duration and
optional position/velocity/spin goals are supported; prediction remains
collision-free and independent world execution is separate.

## Incoming-ball integration demo

The [incoming-ball interception demo](interception-demo.md) connects forward prediction, inverse flight and inverse contact to an independently stepped MuJoCo racket hit and subsequent flight. It reports model mismatch and target errors; it is an ideal-racket offline experiment, not camera tracking or an arm controller.

## Repository status

This repository contains the design and plan plus an initial [MuJoCo playground](playground.md). 63 tests pass locally, covering analytical flight cases, source-backed coefficient reproduction, train/test leakage checks, empirical table-contact targets, isolated racket contacts, fast table collisions, and both rendered RGB camera projections. See [ball physics and verification](../reference/ball-physics.md) for the provisional baseline and [literature-backed calibration](literature-calibration.md) for selectable empirical models and a held-out real-trajectory evaluation. The calibrated flight candidate shows only a small test improvement, not universal realism; racket spin-contact calibration remains unresolved. CPU-only OSMesa rendering works; the accuracy-first physics configuration remains below real-time throughput. The Docker recipe remains unverified because the development host lacks Docker. No engineering milestone or final real-time performance claim is being made. Earlier exploratory code was set aside; it remains recoverable in Git history. These documents describe the project owner’s intent as of 2026-11-29, not an independently confirmed course grading rubric.

A [generic inverse-shot prototype](../reference/inverse-shot.md) now searches outgoing
velocity, spin, and arrival time for optional 3D position, speed/direction,
spin rate/direction, and time goals. Error scales alone express soft priorities.
It retains finer-replayed candidates and reports each objective error; geometry
is a feasibility filter, not an obstacle-avoidance planner. No intermediate
bounce or arm feasibility is claimed, and this is not a real-time controller.

## Virtual-time latency demo

Run the Lab with `docker compose up --build`, then open http://localhost:8776/lab/timing/.
See [timing demo semantics and limits](../demos/timing.md): timestamped RGB delivery,
measured computation charged 1:1 to virtual time, queues, command/reaction delay
and paired ideal contact-point prediction. This does not execute a racket return.

## Docker RGB viewer

Run the Lab with `docker compose up --build`, then open http://localhost:8776/lab/camera/.
See [RGB demo instructions and limits](../demos/rgb.md). This is a native RGB pipeline
viewer, separate from the earlier ideal-bearing solver comparison.

## RGB camera-to-solver pipeline

The [RGB bearing pipeline](../reference/rgb-bearing-pipeline.md) adds an orange-ball detector,
calibrated pixel-to-ray conversion, asynchronous observation export and a native
two-camera end-to-end audit. This is a synthetic perception foundation, not
real-camera tracking; the accepted trajectory solver is unchanged.
