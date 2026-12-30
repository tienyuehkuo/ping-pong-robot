# How the robot will play: design and requirements

Start with the [project overview](../../README.md) if you have not read it. This document explains the proposed machinery behind one return. It distinguishes what we want from choices we have not made and capabilities we have not proved.

## The goal

Design a controller intended for a real robot, and prove it by showing that it can control a robot in a simulated environment without cheating. Simulation is the test, not the destination. The two-robot rally described below is the demonstration that provides the evidence.

### Use as few resources as possible

Prefer the least hardware and computation that still plays accurately enough. Adding a sensor or more computation needs evidence that the simpler option falls short. The two-camera decision in [section 6](#6-seeing-the-ball-with-two-ordinary-cameras) is an example.

### What counts as cheating

Cheating means the controller uses information taken directly from the simulated environment. The test for any controller input is: **would a real robot have this, from its own sensors or from preparation before play?**

| The controller may use | The controller must not use |
|---|---|
| Its own camera images and their capture times | Exact ball position, velocity or spin from the simulator |
| Its own joint sensor readings | Simulator contact events, or the opponent's state or commands |
| Camera and table calibration measured before play | Trial runs in the simulated world to choose or refine a shot |
| Its own prediction models | Scores or outcomes fed back into the current shot |

Exact simulator state may be used to score, debug and display a run after or outside the controller's decisions.

**Known gaps in the current evidence:**

- Rackets follow commanded paths directly. No motor-driven arm, joint feedback or actuator limits are simulated during play.
- The controller's flight model shares parameter values with the simulated world. This is not reading simulator state, but it makes prediction easier than it would be in reality. The table-bounce model used to receive a ball is instead [calibrated from camera flight estimates](../demos/rally.md#camera-calibrated-table-bounce-2026-12-25), and a real table would need its own calibration.
- Camera poses and clock offsets are known exactly, without calibration error.
- The current rally uses clean camera images only.

## 1. Why simulate a robot rather than just a ball?

A ball trajectory tool can answer where a shot goes, but a real player must also see the incoming ball and physically make the shot. This project joins those tasks into a complete loop: observe, predict, plan, move, and observe again.

There is no physical robot available. A world simulator will therefore stand in for the table, ball, cameras, and robot mechanics. MuJoCo and Gazebo are candidate robotics simulators, not selected dependencies. The world must create actual camera images as well as moving bodies; sending exact ball coordinates to the controller would skip the perception problem.

Inside that world are two instances of the same robot design and controller. Each receives its own camera stream and its own joint feedback. Their observations differ even though their software is identical. Exact simulator state is called **ground truth**: useful for scoring and debugging, but unavailable to the final playing controller.

## 2. Predicting a ball in flight

**Question:** If we know the ball now, where will it be later?

**Input:** position, velocity, spin, and physical parameters such as ball mass and air-resistance coefficients. **Output:** predicted position, velocity, and spin at later times, or at an event such as reaching the table.

Gravity pulls the ball downward. Air resistance slows it. Spin can change the aerodynamic force and curve the path; aerodynamic torque may change the spin itself. The model advances the state in small time steps, accounting for these effects. Contact with a table or racket is handled separately because it changes motion abruptly.

Why this comes first: every shot search will repeatedly ask the predictor what a candidate shot would do. An inaccurate predictor can make an optimizer confidently choose the wrong shot. Smaller time steps can reduce calculation error, but they cannot fix wrong physical assumptions. Both kinds of error need tests.

## 3. Searching backward from a desired landing

**Question:** What velocity and spin should the ball have immediately after our hit?

Suppose we choose a point near the opponent’s back corner and request a particular arrival velocity and spin. This is an illustrative request, not a fixed test specification. We hold a candidate hit position fixed, try outgoing velocities and spins, predict their paths, and compare their outcomes with the request. The search improves the candidates within a limited computation time.

**Input:** candidate hit position, desired target state, constraints, and search budget. **Output:** a proposed outgoing velocity and spin, predicted target errors, and a status explaining whether an acceptable shot was found.

The usual target is the ball state **immediately before it touches the opponent’s table**. This avoids confusing the incoming velocity with the changed velocity after a bounce. We also want prediction and search across a table bounce—for example, when reasoning about the state that the next player will receive. Arrival time must be tracked; it is not assumed to be uniquely determined by target position and velocity.

The owner’s requested priority is position first, then velocity, then spin, then time. Exact tolerances are still open. We should not let an insignificant position improvement justify a wildly wrong velocity merely because the implementation uses a strict priority rule. We need meaningful acceptable-error bands.

A legal position does not make every velocity/spin combination achievable. Net clearance, legal bounces, available impact conditions, and arm reach all constrain the shot. For testing, we will distinguish reachable target requests from arbitrary requests. Failing to find a solution is not automatically proof that none exists.

## 4. Predicting and choosing a racket collision

**Question:** How should the racket meet the incoming ball to create that outgoing velocity and spin?

The outgoing shot is not a command we can apply directly to the ball. It must result from a collision. A tilted racket moving upward can produce a different outcome from a stationary racket, even at the same contact point. Friction during contact can exchange linear motion and spin.

A **contact predictor** takes the incoming ball state, racket orientation and motion, and surface properties, and predicts the outgoing ball state. A table-contact predictor does the equivalent for a bounce from a stationary table.

The **impact search** tries candidate racket conditions and evaluates them with the contact predictor. For a chosen interception position and time, it proposes racket orientation and motion—not a finished arm movement. The interface must distinguish the racket’s linear velocity at a declared reference point from its angular velocity. Rotation changes the surface velocity at the ball-contact point, so the collision calculation needs the contact location too. It must report how closely the proposed collision achieves the requested outgoing state.

## 5. Making the arm execute the hit

**Question:** Can the arm actually put the racket there, moving that way, at the required time?

The arm has joints with limited travel, speed, acceleration, and motor torque. Its shape determines what positions and orientations it can reach. Degrees of freedom means the number of independent motions in its mechanism. The requirement is no more than a human arm; the exact count remains undecided. Seven arm joints is a candidate, not a settled specification.

**Input:** current joint state and a proposed racket contact state. **Output:** timed joint commands, or a report that this contact cannot be executed under the declared limits. We must measure the racket motion that results, not assume commanded and achieved motion are identical.

A coordinating return planner ties these searches together. It proposes candidate contact times along the predicted incoming trajectory; each time gives a corresponding ball position and incoming state. For each candidate, it asks the shot search for an outgoing state, the impact search for racket conditions, and the arm planner whether those conditions can be executed. If a hit is unreachable, it tries a different interception or return shot. Before accepting a candidate, it predicts the outgoing ball from the achievable racket contact and follows that ball all the way to the original target. Passing each local calculation approximately is not enough if the combined landing is wrong. This feedback is why ball planning and arm planning cannot remain isolated solvers. An existing documented arm is a sensible starting point; a simple joint-link model is acceptable. Fixed or moving bases and a purpose-built arm remain possible experiments, not required initial features.

## 6. Seeing the ball with two ordinary cameras

**Question:** What ball state best explains the recent images?

A single image gives a small ball-shaped region in a 2D picture, not its exact distance or velocity. Known table geometry, camera calibration, apparent ball size, and several observations over time can help reconstruct its motion. A physical model helps compare possible states with what the camera actually saw.

**Input:** timestamped images and known camera/table calibration. **Output:** estimated ball position, velocity, spin, and uncertainty. Uncertainty matters: several different states may explain the images almost equally well. The planner should know when its estimate is unreliable.

**Decision: two cameras per robot.** The original design used one camera to keep resources low, but its perception could not be made accurate enough. Two is the smallest number of cameras that has worked so far.

In a [paired simulation study](../reports/multiview-comparison-20261207.md), each method watched the ball for 200 ms and predicted its position 200 ms later. The prediction was within 10 cm in 199 of 200 launches with two 30 Hz cameras, against 26 of 200 with one 60 Hz camera, which has the same total frame rate. Median fitting time was also lower with two cameras: 9.0 ms against 27.0 ms. That study used simulated bearing measurements with modeled noise, not real cameras, and the timing excludes image processing.

Each robot gets two smartphone-like RGB cameras: two viewpoints, color images, no direct depth measurement. Camera resolution, frame rate, exposure, placement, and latency still need specific values. The ball must not have special tracking marks. Depth is a possible later allowance, not an assumed input.

Spin is particularly difficult to observe on an unmarked sphere. Its effect on flight and bounces can provide indirect evidence, but the available frames may not identify it uniquely or early enough to act. The goal is uncertainty small enough to make good returns, not an unsupported promise of exact spin recovery. We must test this risk early.

The response to uncertainty still needs a design decision. One proposed approach is to evaluate a shot against several plausible ball states and prefer a return that tolerates their differences. When confidence is insufficient, the controller must report that limit rather than treat its best guess as exact. Whether it then attempts a conservative legal return or ends the trial must be chosen and logged explicitly.

## 7. What learning might help with

Searching many candidate shots or impacts may be expensive. Once a numerical search works, we can use its examples to train a small neural network on CPU. Given a new request, the network could suggest a promising region to search rather than starting from scratch. This is a **warm start**, not permission to trust an unchecked answer.

The forward/contact models still check and refine the proposal. We will compare against simpler alternatives such as reusing a nearby previous solution. Learning is optional: keep it only if measured planning time improves without unacceptable loss of reliability.

## 8. What the demonstration must show

The final demonstration is two robots keeping a rally going and attempting randomly specified target states. We are not initially optimizing targets to defeat an opponent. Broad return capability is the ambition, but “any legal shot” may be physically unreachable for a given arm. We still need a declared range of incoming speeds, spins, and placements for meaningful evaluation.

Net clearance and legal bounces are requirements. The exact rally rules, handling of edge/net contacts, and how the rally is started must be specified. A test that counts racket contacts without checking legal returns is not enough.

Target accuracy and rally survival are separate outcomes: a legal return may keep play going while missing the requested velocity or spin. For ordinary rally tests, the proposed policy is to sample reachable targets. For arbitrary or unexpectedly unreachable requests, we still need to choose whether to attempt a best-effort legal return or stop the trial. Either way, a missed target must be recorded as missed; continuing the rally must not disguise it as target success.

The demonstration must run in real time: calculations must finish early enough for their commands to affect the hit, without slowing the world to wait. All computation is CPU-only, including any training and the generation of camera images. We want no more compute demand than a typical modern smartphone, but have not chosen a reference device, RAM limit, or whether that budget covers the entire world plus both robots or only their controllers. Whole-demo budgeting is a conservative planning assumption, not a confirmed allocation.

The software should run in Docker, primarily developed on Linux or macOS, with a portable desktop design. Android is not required. It should support inspecting trajectories, replaying experiments, saving scenarios, and exporting numerical results so a failure can be understood rather than merely watched. Rust/C++, simulator, and interface choices remain open.

The stated development horizon is three weeks; daily effort, exact delivery date, and feasibility are not established. Partial demonstrations are useful milestones, but do not silently replace the two-robot goal. Course/advisor acceptance also needs separate confirmation.

## 9. Keeping a path to physical robots

A real robot is the intended user of this controller, so this boundary is part of the design rather than a later addition.

ROS 2 is a framework for connecting robotics components through messages and other interfaces. Future integration motivates clean boundaries: the controller should accept timestamped sensor/joint information and produce explicit robot commands without depending on simulator-only data.

We should define units, coordinate frames, clock behavior, input delays, joint names, command meaning, and what happens when observations stop arriving. The simulator adapter and a future ROS 2 adapter would translate these inputs/outputs without changing shot-planning logic. A ROS 2 adapter is not required for the current demo, and simulation success alone would not establish readiness for physical hardware.

## 10. Decisions we still need to make

- **Physics mismatch:** decide how far the simulated world's physical values should differ from the controller's, so that success does not depend on both sharing the same numbers.
- **Reference computer and camera:** turns “smartphone-class” and “real time” into measurable budgets. A Docker CPU quota alone does not establish equivalence between different processors.
- **Shot range and physical parameters:** use published measurements where available. Simulation can explore our model’s behavior but cannot establish real-world speed/spin distributions.
- **Success tolerances:** how much landing, velocity, spin, and timing error is acceptable, and how reliable returns must be. A computation deadline is not an accuracy criterion.
- **Baseline arm and commands:** choose its geometry, actuation limits, feedback, and command interface before trusting executable hit plans.
- **Simulator and deployment:** verify CPU camera rendering and select the primary demo OS/architecture before committing to a stack.
- **Delivery agreement:** clarify course expectations, available hours, and what to change if a prerequisite cannot be verified within the development horizon.

The [engineering plan](engineering-plan.md) turns these ideas into a build order with tests before each dependency is trusted.
