# Ball physics: numerical model and verification

This report describes the original provisional baseline. The newer [literature-backed calibration report](../research/literature-calibration.md) adds selectable source-backed flight and table-contact models, actual trajectory fitting and explicit held-out results; the original baseline remains available for comparison.

## What is implemented

The world uses MuJoCo for rigid-body dynamics and compliant contacts. Explicit aerodynamic forces are applied only to the ball. Native fluid forces remain disabled, avoiding double counting. SI units throughout; spin is rad/s, not rpm.

Ball radius is 0.02 m, mass 0.0027 kg. Its rotational inertia is the uniform thin-shell approximation I = (2/3) m r² = 7.2e-7 kg m², rather than MuJoCo’s inferred solid-sphere inertia. This is an approximation to a hollow ball, not a measured inertia.

`ball_physics.Aerodynamics` is immutable and configurable from Python. Defaults are explicitly provisional:

- Air density: 1.225 kg/m³.
- Constant drag coefficient: 0.47.
- Lift slope: 0.6; lift coefficient capped at 0.6.
- Exponential spin-decay rate: 0.1/s.

These are engineering assumptions, NOT fitted table-tennis data or a claimed literature-validated ball model. Reynolds-dependent drag, detailed surface effects and experimentally identified spin decay are not implemented.

For still air, drag is -0.5 rho A Cd |v| v. Lift points along omega cross v; its coefficient is min(Cl_max, lift_slope * r * |omega cross v| / |v|²). Only transverse spin contributes. Torque is -I * spin_decay * omega. Zero speed/spin and axial spin have defined zero-lift behavior. Force and torque are world-frame; MuJoCo free-joint angular velocities are transformed from the body frame. Aerodynamic forces are evaluated once per simulation substep; this is not a higher-order aerodynamic integrator.

The ordinary playground enables this model by default. `--no-aero` isolates gravity/contact tests. The synthetic detection/physics evaluator is permitted to inspect ground truth; a future playing controller must not.

## Contacts and timestep

The original `solref=".003 .5"` settings were placeholders, NOT restitution=0.5. A 0.3 m gravity-only drop at 0.5 ms rebounded only about 0.0288 m, with substantial timestep sensitivity. Those settings are replaced.

The current provisional contact reference is direct-format `solref="-100000000 -1000"`, with constant impedance `solimp=".999 .999 .001 .5 2"`. These are acceleration-format spring/damper parameters, not material Young’s modulus or a literal restitution coefficient. Nominal timestep is 0.015625 ms (64 kHz physics). A 32 kHz candidate missed the existing 6 mm rebound-agreement limit on the 0.6 m drop, so the timestep was refined rather than loosening that check. This is an accuracy-first baseline, not a demonstrated real-time configuration. The stiff parameters are assigned only to explicit ball–table/net/racket contact pairs; unrelated arm and floor contacts retain softer defaults to avoid destabilizing the robot. MuJoCo bad-state warnings invalidate a world run rather than silently accepting its automatic reset. Sliding friction remains 0.3. Table and racket currently share ball-contact coefficients; real table and rubber should eventually be identified separately.

A simple underdamped spring/damper gives reference restitution exp(-pi*zeta/sqrt(1-zeta²)), where zeta = b/(2*sqrt(k)); this is an approximate numerical reference for contact tests, not a rubber law. Contacts have finite penetration, and contact onset is discretized. High-speed penetration and timestep errors must be inspected, not hidden by an attractive rendered bounce.

## Reproduce

```sh
.venv/bin/python -m pytest -q
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 TEST_RENDER=1 .venv/bin/python -m pytest -q
.venv/bin/python physics_audit.py
.venv/bin/python -m ping_pong_sim.demos.playground --seconds 2 --output results/aero-world
```

The audit writes raw drop trajectories and metrics to `results/physics-audit/drops.json`, and isolated impact results to `impacts.json`. Earlier placeholder measurements were preserved locally in `results/physics-audit-candidate-32khz/baseline-drops.json`. The final `summary.json` records machine/software versions, source hashes, contact/aerodynamic settings, and whether sources changed during the run. Drop heights refer to the ball bottom’s initial clearance above the table; bounce height uses the same convention. Rebound speed is sampled after separation, so it includes a small gravity/time-discretization effect.

## Measured results — 2026-11-29

The full opt-in RGB suite passed **33/33 tests**. The final audit completed 15 drop cases and 24 isolated impacts; its source hashes remained unchanged during execution.

Gravity-only drops at the nominal 15.625 microsecond step:

| Initial clearance | Rebound clearance | Change after halving timestep | Peak penetration |
| --- | --- | --- | --- |
| 0.10 m | 0.072961 m | 0.305 mm | 0.129 mm |
| 0.30 m | 0.222225 m | 0.026 mm | 0.225 mm |
| 0.60 m | 0.442272 m | 0.898 mm | 0.317 mm |

These are numerical outcomes of the assumed contact model, not measured target specifications. The 0.30 m drop now rebounds about 22.2 cm rather than the original 2.88 cm.

Normal plate impacts swept incoming speeds 2, 5, 10, 20 and 30 m/s, surface speeds 0 and 2 m/s, and nominal/half timesteps. All 20 normal cases separated on the incoming/front side; effective restitution ranged 0.8541–0.8676 and maximum penetration was 2.981 mm. Four additional friction/spin cases exercise tangential contact. This is not proof of all angles, edge cases, or executable robot-arm hits. Actual table tests separately cover normal incoming speeds 5, 15 and 30 m/s.

### CPU cost

After the audit finished, a separate one-second two-camera run at 320x240 and 30 requested frames/s per camera took **13.183 s wall time**: 6.203 s in physics, 6.774 s rendering, and 0.055 s detection, producing 62 images including initial/end sampling. This excludes renderer setup and final JSON writes. The run used no concurrent experiment from this task, but this shared host is not a controlled smartphone reference. The earlier concurrent-audit run took 14.237 s.

The current accuracy-first implementation is therefore not remotely a demonstrated real-time solution. Optimizing Python force/step overhead, contact stepping and software graphics is required before integration. Do not reuse the earlier gravity-only timing as a claim about the current model.

## Verification scope

- Gravity trajectory and quadratic-drag straight-line motion are checked against closed forms.
- Pure uncapped Magnus motion at constant spin is checked against closed-form circular motion.
- Lift direction/spin reversal, axial-spin zero lift, drag power sign and spin-decay exponential are checked.
- Drops sweep heights and timesteps, recording apex, rebound speed, penetration and contact steps.
- Racket tests use a separate heavy 1000 kg sliding plate with the same ball inertia/contact parameters, zero gravity and no aerodynamic forces. It approaches an independently specified planar-surface reference without teleporting. This isolates contact; it is NOT evidence that the toy arm can execute such a hit. Stationary and moving contacts check total system passivity and increased outgoing ball energy relative to the stationary-surface case. A moving racket does not necessarily leave the ball with more energy than the incoming ball when contact dissipation is large.
- Frictionless reference uses contact dimension 1, because merely setting friction to zero still encounters MuJoCo’s numerical minimum friction. Tangential impacts check spin generation and passive ball-energy behavior.

Real-world validation remains blocked on reference data: measured drops, flight trajectories, and incoming/outgoing racket states, or suitably documented published datasets. No simulator gate is declared passed solely from these synthetic checks.
