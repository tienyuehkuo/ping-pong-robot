# Project vision and requirements

Source: project-owner discussion and supplied planning answers, 2026-11-29. These are owner requirements and proposals, not independently confirmed course/advisor acceptance criteria.

## 1. End goal

Two identical robots on opposite sides of a table rally autonomously in simulated reality. Broad return capability is the ambition. The demonstration emphasizes returning balls toward randomly requested target states, not adversarial strategy. Competitive target selection is deferred until reliable target execution. No hardware is currently available.

Each robot estimates ball state from its own single camera and controls an arm with no more degrees of freedom than a human arm. The exact joint count and interpretation remain open; seven actuated arm joints is a candidate, not an approved requirement. Existing documented arms are preferred starting candidates; simple joint-link models are acceptable. Fixed/moving bases and specialized arm designs are experiment options, not selected commitments.

## 2. Ball dynamics and inverse planning

Ball state consists of 3D position, linear velocity, and angular velocity (spin). Forward prediction includes relevant gravity, aerodynamic effects, rotational effects, and contact friction. Drag is aerodynamic resistance, not an additional duplicated friction force. Model parameters should be traceable to measurements or literature; uncertain parameters must be declared.

At a fixed launch position, inverse search selects launch velocity and spin to approach a target position, velocity, and spin. The default target event is immediately before table impact. Prediction and inverse search must also support trajectories across a table bounce. Arrival time is an optimization variable or event result, not assumed uniquely fixed by target position and velocity.

Owner objective priority: **position > velocity > spin > time**. Search should return the best feasible candidate within a computation deadline. Exact tolerances, priority-band semantics, and time budgets remain unresolved. Solver termination is not evidence of target success.

Net clearance and legal bounce requirements are mandatory. Precisely encode the chosen rally rules, including net contact and edge cases, before evaluation. Serve generation/rules remain to be specified separately.

Not every requested full target state is reachable. Report infeasibility or failure to find a solution honestly; a failed local search alone does not prove mathematical infeasibility. Evaluate both reachable targets and arbitrary requests, and distinguish approximation from success.

## 3. Contact and arm planning

- Table/racket contact predictors map incoming ball state and surface properties/motion to outgoing ball state.
- Inverse impact planning selects racket pose and motion to produce a desired outgoing state.
- Arm planning reaches the required racket state at the interception time under joint, actuator, workspace, and collision constraints.
- Shot, impact, and arm planning must exchange feasibility information; a feasible ball trajectory may require an impossible arm motion.
- Joint sensing and command semantics must be specified; a pose-teleporting racket is not the final arm controller.

Small CPU-trained neural models may propose search regions or warm starts. They are optional accelerators, not prerequisites; numerical checks and fallback behavior remain necessary. First measure a non-learned baseline.

## 4. Perception

One smartphone-like monocular RGB camera per robot. Depth is a possible later allowance, not the baseline. No specially marked ball (interpreting the supplied text’s “market ball” in context). Camera placement, calibration, resolution, frame rate, exposure, latency, noise, and occlusion assumptions require concrete specifications.

Use temporal image positions/apparent sizes, table references, and dynamics to estimate state and uncertainty. Spin uncertainty must be low enough for successful returns; this is an outcome goal, not a guarantee of observability. An unmarked sphere may not reveal spin uniquely, even across image sequences. Depth alone does not solve spin estimation.

The final controller must not read simulator ball ground truth, true contact impulses, or hidden opponent state. Its allowed inputs are camera observations and declared proprioceptive/calibration data. Ground truth is allowed for development scaffolds and evaluation, with that mode explicitly labeled.

## 5. Runtime and deployment

- Three-week development horizon stated on 2026-11-29; daily effort and exact delivery date remain unspecified.
- Real-time operation, CPU only; no GPU dependency in physics, rendering, perception, optimization, or training.
- Dockerized environment, developed primarily on Linux or macOS. Desktop-first cross-platform design; Android removed from scope.
- Smartphone-class compute ceiling remains qualitative until a reference device/workload is selected. Docker CPU quotas do not establish equivalence between different processors.
- Whether the budget covers the full world plus both controllers or controllers alone remains open. Planning provisionally assumes the whole demo; this is not an owner-confirmed allocation.
- Measure wall-clock performance, latency, and deadline misses; slower-than-real-time development runs do not satisfy the final requirement.
- Visualization, experiment replay, saved configurations, and numerical data export support investigation and proof.

ROS 2 is a future compatibility consideration, not a required adapter in the three-week demo. Keep middleware-independent logic with explicit timestamped sensor/joint inputs and command outputs, units, frames, time semantics, stale-input handling, and safe-stop behavior. Language bindings, distribution, and driver remain open.

## 6. Physical realism and evidence

Use realistic ball, table, and racket properties as far as evidence permits. Research empirical speed/spin ranges and distributions. Simulator-generated distributions are model outputs, not evidence of real-world shot distributions.

Maintain separate world and controller model boundaries. Test parameter mismatch rather than validating solely against an identical model. Analytical cases, convergence checks, and independent reference calculations support numerical verification; without measured physical data, do not claim real-world accuracy or hardware readiness.

## 7. Decisions still required

1. Reference CPU/RAM budget and whether it covers rendering, world simulation, and both controllers.
2. Camera specification and placement.
3. Bounded speed/spin/placement operating envelope and legal-shot/serve definitions.
4. Target tolerances, priorities, feasible target sampling, planner deadlines, and evaluation thresholds.
5. Baseline arm, joint feedback, control interface, actuator limits, and base choice.
6. Primary demo OS/architecture and what cross-platform verification means.
7. Simulator and CPU camera-rendering path; Rust/C++ and UI choices remain open.
8. Course/advisor acceptance, development hours, and agreed action if a prerequisite gate cannot pass.

Do not silently replace the two-robot final goal with a partial milestone. Partial milestones are valuable evidence but are not the complete demonstration.
