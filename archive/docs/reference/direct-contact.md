# Direct racket contact to final target

API: `ping_pong_sim.planning.direct_contact.search_direct_contact`.

## Controller boundary

For every candidate, the controller evaluates:

racket normal and contact-point velocity → own forward contact predictor → own free-flight predictor → original final-state objective.

There is no intermediate inverse launch-state target or contact approximation search. MuJoCo is not imported or queried. The solver receives an estimated incoming ball state AT a selected contact instant; it does not select an interception instant, estimate the ball from cameras or query world truth. MuJoCo may execute the chosen action afterward as an external evaluation, never as an optimization oracle. World geometry and net remain unchanged. No net-clearance objective or filter is added.

## Example

```python
from ping_pong_sim.planning.direct_contact import search_direct_contact, DirectContactConfig
from ping_pong_sim.physics.forward_flight import BallState
from ping_pong_sim.planning.inverse_shot import ShotTarget, PositionGoal, ScalarGoal

incoming = BallState([.75, 0, 1.2], [4, 0, -.3], [0, 20, 0])
target = ShotTarget(
    position=PositionGoal([-1., .2, .78], scale=.03, tolerance=.03),
    arrival_time=ScalarGoal(.3, scale=.015, tolerance=.01),
)
result = search_direct_contact(
    incoming, target, duration=.3,
    config=DirectContactConfig(max_evaluations=1400, wall_time_s=10.),
    seed=7,
)
if result.candidate is not None:
    action = result.candidate.surface
    # Send action.normal and action.point_velocity to the actuator planner.
    print(result.status, result.candidate.errors)
```

Use existing ShotTarget optional position, speed, velocity_direction, spin_rate, spin_direction and arrival_time goals. SI units: m, m/s, rad/s, s; angular errors in radians. Every objective uses squared error divided by scale squared. Scale is a preference, tolerance is a separate acceptance threshold. Omitted objectives are not scored. A missing tolerance prevents target_met.

Set duration to fix the elapsed post-contact evaluation time (five variables). Omit it to optimize duration within time_bounds (six variables), optionally penalized by arrival_time. This extra variable is arrival timing, not racket interception timing. A candidate reports its predicted launch and arrival states and all errors against the ORIGINAL target. The input BallState.time is deliberately rebased to zero at contact; duration is elapsed time.

## Canonical internal frame

Both baseline and frozen calibrated contact laws use the same direct solver.
The public API remains world-frame. At entry the solver translates positions by
minus the incoming ball position at contact and yaw-rotates so the target's
horizontal displacement lies on local +X. Local +Z stays world up, local +Y
completes the right-handed frame, and target position is (r, 0, delta-z).
Vertical/near-vertical (horizontal distance <= 1e-12 m) and absent position goals
use yaw zero. This fallback is deterministic, not a yaw-equivariance guarantee
for underdetermined geometry.

Incoming velocity/spin, target velocity/spin directions and all warm-start
surface vectors are rotated without translation; surface contact_offset is a
vector, not an absolute position. Goal scales/tolerances, material parameters,
budgets, radial speed bounds and acceptance criteria are unchanged. Contact,
free-flight and objective scoring all operate in this fixed canonical frame.
Gravity stays (0, 0, -9.81). World-directed custom aerodynamic models are adapted
at their wrench boundary rather than silently treating them as isotropic.
Returned surface actions and launch/arrival states map back to world coordinates;
the post-contact clock is still rebased to zero.

The previous impulse-aligned angular/velocity search basis is removed: search
angles and velocity components now refer directly to the canonical yaw axes.
This changes finite-budget optimizer trajectories; physical equivalence of a
candidate does not imply identical selected optima or faster convergence.
No world/net/contact-law changes or recalibration are included.

## Algorithm

Multistart SLSQP: two normal angles and three normalized point-velocity components, in the fixed launch-yaw basis; optional normalized duration. Enforce the radial point-speed bound (default 20 m/s), approaching collision and positive compressive impulse. Deterministic ballistic and facing-incoming guesses, then seeded randomized normals. Optional initial_surfaces are guesses only, never replacement targets or privileged simulator-derived deployment inputs.

Every objective evaluation composes forward contact and flight and scores the final state. No search_shot, search_contact or solve_contact calls. The ballistic seed is an inexpensive geometry/gravity guess, not a nested inverse solver. Evaluation budgets are shared across starts rather than allowing the first to consume everything. All feasible encountered candidates compete in a bounded coarse shortlist. Reserve evaluations for freshly replaying that shortlist at verify_dt, reject excessive normalized replay disagreement and choose the lowest verified final-target cost.

Defaults: five starts, 1400 total rollout slots (including up to eight verification rollouts), 100 local iterations/start, coarse dt=.004 s and verify_dt=.001 s. Wall cap is cooperative: a running evaluation may overrun, and bounded verification still happens after search stops. A rollout slot includes both contact evaluation and one forward flight; it is substantially more expensive than an old contact-only evaluation. Equal slot counts do not mean equal compute time.

Statuses: target_met only when ALL active tolerances are present and satisfied after fine replay; best_effort for a valid verified compromise; no_valid_candidate when none survives; unsupported_regime when unsupported predictor regimes prevent a result. Termination and optimizer reports are separate from physical/target success. Local optimizer success is not a global optimality certificate.

## Deliberate limits

This initial solver evaluates collision-free final state at an elapsed time, matching the existing flight-search semantics. It does NOT localize first table landing, replay intermediate bounces, promise a legal rally, avoid net collisions, or change the environment. For a target at table-height it targets that full state in its internal free-flight model; external execution may hit the table/net earlier. Do not present predicted free-flight accuracy as independently simulated landing accuracy.

Point-speed bounds are not arm/joint feasibility. Material/aerodynamic assumptions are provisional. Contact-model mismatch remains measurable in independent execution; no world-oracle correction is hidden in the optimizer. Arbitrary full-state targets may be incompatible. No real-time or physical-world accuracy claim.

## Frame comparison experiment

See the [six-shot matched comparison](../reports/yaw-local-direct/README.md) and
its compact per-plan results. No general speedup or rally-rate claim is made.

Run from a Git checkout with the historical revision available:

    python -m ping_pong_sim.experiments.flight.compare_direct_frames --reference 92a4751 --output reports/yaw-frame/comparison.json

The default six fixed scenario IDs are 0, 64, 128, 192, 256, 320, with 1400
rollout slots per plan and both contact laws. Three variants separate the old
solver, canonicalized contact/flight retaining impulse search coordinates, and
the new fully yaw-local search. All six plans for a scenario finish before any
independent MuJoCo execution. Same seed and budget do not guarantee identical
physical random guesses across coordinate systems. This is a small diagnostic
sample, not a representative rally-performance estimate. Add --trace to record
best feasible coarse-predictor cost and component errors versus elapsed time;
tracing has overhead, so use nontraced runs for runtime comparison. Trace
incumbents have not yet passed the final fine-replay gate. Reference source
loading is experiment-only, never a runtime dependency of the controller.

## Verification

Frame tests: tests/unit/planning/test_direct_contact_frame.py checks the full-core boundary,
world output mapping, warm-start reference/angular/offset vectors, both contact
laws, translation/yaw equivalence, deterministic fallback and custom aerodynamic
wrench adaptation. Existing solver tests still check independent forward replay,
budgets, unsupported regimes and forbidden simulator/inverse-search calls.

Run PYTHONPATH=src .venv/bin/python -m pytest -q tests/unit/planning/test_direct_contact.py tests/unit/planning/test_direct_contact_edges.py.
Tests cover unseeded feasible full-state recovery, fixed/variable duration, position-only goals, budgets, impossible targets, input validation, finer-replay rejection and fresh-process forbidden-import/call guards. Unit witness seeds are used only in the explicitly named warm-start test, not in the unseeded recovery test. See reports/direct-contact-2026-12-01 for actual test and independent-evaluation evidence.

Run the one-way evaluation with PYTHONPATH=src .venv/bin/python examples/direct_contact_evaluation.py --cases 6. This is a known-state development harness, not the final camera-only controller. It plans once and executes once per shot with the original world unchanged; no world output informs the current shot's solver.

Initial six-case smoke run: three model-generated feasible targets were solved without witness warm starts (all final-state tolerances met); final predicted position residuals were below 0.000001 m. Independent world requested-time position errors were 10.32, 9.57 and 6.39 cm. Three independently requested full-state targets returned explicit best-effort compromises: predicted position errors 1.34, 2.31 and 3.79 cm, world requested-time errors 35.43, 52.54 and 37.33 cm. All six recorded one actual racket contact. These are diagnostic cases, NOT a representative accuracy estimate or a matched comparison against the prior 324-shot batch. World requested-time errors may include intervening environment contacts. Full errors, budgets and events are saved in evaluation.json; the remaining model discrepancy is not hidden.
