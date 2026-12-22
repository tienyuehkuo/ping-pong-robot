# Robotic arm design: first exploration

Date: 2026-12-18. Status: requirements audit and mechanism shortlist, not a
validated arm, CAD release, purchasing list or hardware safety approval.

The subsequent [ten-design movement gallery](../demos/arms.md) implements dimensioned kinematic mechanisms and native animations. This document retains the initial requirements study; the gallery does not establish actuator feasibility.

## Recommendation

Prototype **three Cartesian translation axes plus a two-axis orienting wrist**
(5 driven axes) as the simplest transparent reference for our current task.
Compare with a fixed-base 6R serial arm before selecting hardware. Keep a
parallel/hybrid mechanism as a later option if measured moving mass makes the
Cartesian design too slow. All driven axes count; do not quietly add a moving
base beyond the project's human-arm-DOF constraint.

This is a proposed simulation baseline, not a claim that a large fast gantry
will be cheaper or easier to build. Five axes cover the present circular,
axisymmetric racket's three position coordinates and two normal angles;
rotation about the face normal is unused by the current contact planner.
Real handle orientation, asymmetric faces, cable management, collision clearance
or independent racket angular motion can justify a sixth axis. Angular motion
and changing orientation are not yet commanded by the existing stroke model.

## 1. Evidence we actually have

Source: three committed requests in **one** camera-only rally recording, seed
20261207/case 0, revision 6a541ea0c95e4553bde41e4149f5fcc1. This is a pilot,
not a representative shot population, independent sample set, or sufficient
motor-sizing envelope. It includes requests whose returns missed their targets.
The audit does not filter for successful shots or read simulator ball truth.

Coordinates are SI, table surface Z=0. Rotate the negative peer by 180 degrees
about Z so both sides use local +X away from the net, +Z up. Table end is
X=1.370 m. The two designs must be mirrored copies with identical capability.

| Requested quantity | Pilot range |
|---|---:|
| Racket centre X | 1.394–2.006 m |
| Racket centre Y | −0.520 to −0.056 m |
| Racket centre Z above tabletop | 0.130–0.268 m |
| Racket translational speed at planned contact | 2.430–4.137 m/s |
| Velocity components X / Y / Z | −2.321…−1.157 / −0.848…3.929 / 0.367…0.699 m/s |
| Final effective plan to planned contact | 61–92 ms |
| Incoming recognition to planned contact | 517–727 ms |
| Same-side planned hit interval | 1.383 s; only one measured interval |

Only one lateral side is represented after frame normalization. Neither the Y
range nor the vertical range should be used as the full required workspace.
A requested contact is not achieved contact time or measured tracking accuracy.
The audit uses the actual predicted control point (aware_point), not ball truth.
The racket-centre offset at contact is

    p_racket = p_predicted_ball − (ball_radius + racket_half_thickness) * normal

Here ball radius is 20 mm and racket half-thickness 8 mm. The current racket
radius is 120 mm: a simulation collision shape, **not a selected physical paddle**.
Its million-kilogram inertial placeholder is also not a physical payload estimate.
A different real paddle/handle requires revisiting geometry and contact calibration.

The farthest requested racket centre lies **0.636 m beyond the table end**.
The interception planner's preferred edge region is not a hard reach constraint;
its fallback can select farther contacts. Arm limits must constrain candidate
interceptions, with explicit infeasibility rather than silently extending reach.

## 2. Existing execution shortcuts must go

The current racket appears at activation with its solved orientation and velocity,
then disappears after the stroke. No trajectory connects its previous state to
that placement. There is no motor torque, joint limit, braking or recovery model.
Do not attempt to size motors from that body mass or call this arm execution.

For the present 80 mm retraction and 40 ms buffer, with r=(hit−t)/T:

    p(t) = anchor + u*(t−hit) − 0.08*r^3*n
    v(t) = u + (0.24/T)*r^2*n
    a(t) = −(0.48/T^2)*r*n
    j(t) = (0.48/T^3)*n

At T=0.040 s, the retraction adds 6 m/s along the normal at activation,
peak acceleration is 300 m/s² and stroke jerk is 7,500 m/s³. The pilot activation
speeds are 8.21–8.86 m/s, substantially above contact speeds. The join at contact
is C2, but activation and retirement are physically unconstrained. These are
properties of the demo trajectory, not accepted actuator requirements.

**Motion policy to investigate:** move toward a feasible preparation region from
early camera predictions, refine a reachable stroke as estimates improve, and
accept a late revision only inside a declared tracking/correction envelope.
Camera uncertainty must affect that envelope. Do not require post-bounce camera
confirmation or discard valid predicted hits when sparse confirmation is absent.
Retain finish-current-then-newest solver scheduling. Joint-state feedback is
allowed; ball/contact truth and opponent notifications remain excluded.

## 3. Candidate mechanisms

| Mechanism | Strengths | Main risks | Decision |
|---|---|---|---|
| XYZ translation + 2-axis wrist | Direct workspace mapping; simple position Jacobian; easily audited limits; wrist near racket centre can reduce required orientation torque | Heavy nested stages; long beam stiffness; rail travel and stopping clearance; wrist offset couples position and rotation | First numerical baseline; candidate custom build only after dynamics |
| Fixed-base 6R arm | Compact mounting; full orientation; documented robot models may be reused; easier alternate poses around obstacles | Configuration-dependent speed/torque; singularities; distal inertia; IK branches and self-collision; catalog joint speed does not prove racket speed | Strong comparison baseline; no vendor chosen |
| Delta/parallel translation + wrist | Potentially low moving mass and stationary motors | Coupled workspace, joint loads and singularities; complicated orientation/assembly; legs or top frame may block views/sweeps | Defer until Cartesian mass budget is quantified |
| Compact serial arm + one lateral rail | Wider lateral reach with shorter links; at most seven axes if using 6R+1P | Rail motion carries whole arm; coordination and braking; extra footprint/control complexity | Reserve if fixed-base coverage fails; not the first prototype |

A large SCARA with a tilting wrist is another hybrid worth considering if its
planar speed and vertical stroke cover the measured envelope. No mechanism has
yet passed dynamic feasibility, collision or structural validation here.

### Provisional Cartesian layout to test

For the positive peer, put an end-side support frame outside the table sides,
with a lateral Y carriage, a fore/aft X stage and a short vertical Z stage.
Attach a yaw/pitch wrist with its axes near the racket centre. Mirror the entire
assembly for the negative peer. Camera placements and views must be preserved
or recalibrated, never assumed unobstructed.

Initial **test box**, deliberately broader than the pilot, in racket-centre
coordinates: X=1.10…2.05 m, Y=−0.85…+0.85 m, Z=0.08…0.65 m. Nominal normal
points toward the net (−X). Start by testing ±45-degree yaw and pitch; these
are proposal limits to evaluate, not a claim to cover all returns. Axis stroke
is at least 0.95 / 1.70 / 0.57 m before adding tool dimensions, stop overtravel,
structure and hard-stop margins. A 120-mm-radius disk tilted near table height
can intersect the table even if its centre lies in this box.

The full swept volume must include the paddle, handle, wrist, slides, cables,
table edges, net, supports and cameras. Preserve the table and net geometry.
Use broad Cartesian limits only as an early rejection check; full motion still
needs collision checking and orientation-aware geometry.

### Serial-arm layout exploration

Evaluate fixed bases behind each table end with floor/side mounting height as a
parameter. Sweep shoulder/elbow link lengths and base offset; do not choose a
length from maximum reach alone. At each target pose solve IK for multiple
branches, compute joint speed/acceleration and torque, and test recovery paths.
A reachable point near full extension can have unusable directional speed or
poor stiffness. Include real wrist/tool offsets and cable constraints. A
manufacturer's published model is preferable to guessed inertias for a purchased
arm; an explicitly assumed model is acceptable for early custom-arm comparisons.

## 4. First actuator and transmission calculations

For illustration only, constant Cartesian braking at 50 m/s² from pilot contact
speed needs **49–83 ms** and **59–171 mm**. This excludes latency, jerk, gravity,
joint coupling and uncertainty, so it is a lower-bound scenario, not safe clearance.
Use each axis velocity for axis sizing; speed magnitude is an overall demand.

Example lateral axis assumptions: moving mass 5 kg, acceleration 50 m/s²,
velocity 3.93 m/s, pulley pitch radius 20 mm, transmission efficiency 0.9.

- Translational force m*a: 250 N before friction and other loads.
- Ideal output-side motor torque F*r/efficiency: about 5.6 N m.
- Motor speed v/r: about 1880 rpm at 1:1 drive.
- Mechanical translation power F*v: about 983 W; about 1.09 kW before additional losses.
- Translational kinetic energy at full speed: about 38.6 J to manage during braking.

These are coupled point demands, not a selected motor rating. Add rotor and
transmission reflected inertia, speed-dependent torque, peak duration, RMS
heating, drive voltage/current, regenerated energy, belt/structure compliance,
and gearbox backlash. Belt drives or linear motors deserve comparison on long
fast axes; a lead/ball screw requires critical-speed and acceleration checks.
No bill of materials or cost is justified until moving masses are known.

## 5. Arm/controller interface and acceptance gates

Input to arm planning: timestamped measured joint state; target contact time;
racket reference point/frame, normal, centre linear velocity, and explicit
angular velocity (currently zero during each prescribed stroke); uncertainty
and available revision time. At an offset contact point,

    v_contact = v_reference + omega × (p_contact − p_reference)

Output: bounded joint trajectory through preparation, strike, braking and
recovery, plus feasibility status/margins. Realized joint dynamics determine the
racket surface motion; never overwrite its pose or ball velocity to force a hit.
Allow continuous execution of the previous safe trajectory while re-planning.

Before hardware selection:

1. Expand the workload over declared incoming/target variations, both lateral
   directions and higher/lower balls; count failures/unreachable requests too.
   Report envelopes and coverage, not a successful-seed-selected maximum.
2. Implement identical task constraints for Cartesian and serial candidates.
   Compare feasible-contact fraction, Jacobian conditioning, joint limits,
   velocity, acceleration, jerk, collision clearance and recovery margins.
3. Introduce finite masses/inertias, motor/drive dynamics, gravity, transmissions
   and timestamped encoder feedback. Hold the ball/world/contact calibration
   fixed while comparing arms. Retest contact tracking and outgoing target error.
4. Define prototype payload/tool mass, speed range, power, footprint, budget and
   manufacturing constraints before choosing motors or committing CAD.
5. Add independent E-stop, guarded operation, hard/soft limits, loss-of-feedback
   handling and energy/overtravel analysis before powered fast-motion hardware.

Next implementation recommendation: a bounded continuous 5-axis arm execution
baseline with preparation and braking, **not** a new teleporting playback model.
A limited workspace and explicit missed/unreachable shots are acceptable evidence.
A working CAD rendering or geometric reach result alone is not execution proof.

## 6. Reproduce the pilot audit

    python -m ping_pong_sim.experiments.arms.arm_requirements \
      docs/reports/arm-design-pilot-input.json \
      --output reports/arm-design/requirements.json

Optional --acceleration changes the illustrative constant-deceleration scenario;
it does not change the rally controller. Tests cover mirrored coordinates,
ball/racket-centre distinction, timing, derivative checks and invalid demands.
The curated input and summary are in docs/reports; full recordings remain in
ignored reports. The audit performs no new physics or control trials.

## 7. Primary reference and important boundary

D'Ambrosio et al., [Achieving Human Level Competitive Robot Table Tennis,
arXiv:2408.03906v3](https://arxiv.org/html/2408.03906v3), section II-A, describes a
6-DoF ABB IRB 1100 on two Festo gantries (4 m lateral and 2 m toward/away), with
125 Hz ball cameras. This is evidence for serial-plus-linear architectures,
not a specification transferable to our system or a reason to exceed our DOF
budget. Its episode/high-level policy uses opponent-hit triggers; **we will not
copy that activation boundary**. Our incoming recognition stays camera-only.

The paper's measured match performance does not validate our arm, cameras or
contact model. Vendor actuator curves and candidate inertias have not yet been
verified. Web search was unavailable during this first pass; the paper itself
was read directly. No hardware purchase or system configuration change was made.
