> Current scope: **pure flight only**. Collisions are disabled in the inverse
> solver default, visual replay and randomized audit. Any older geometry/contact
> discussion below concerns a legacy opt-in path, not the current task.

# Generic inverse shot search

Current default (2026-12-04): 64 ms controller flight-search integration,
with unchanged 1 ms verification and target tolerances. Explicit dt overrides
remain supported. Physics/world integration and standalone predictor defaults
are unchanged. See `large-step-sweep.md` for accuracy/speed tradeoffs.
The separate direct-contact optimizer retains its own 4 ms default; it was not
the solver covered by this timestep sweep.

This controller-side prototype asks: **for a desired relative displacement
(and optional arrival velocity, spin, and time), what outgoing velocity and
spin best approach the target, and when?**
It does not choose an interception point, calculate racket impact, or control
an arm. It uses the standalone forward model; it never reads simulator truth.

## Relative displacement and canonical pure-flight frame

Pure flight under uniform gravity and still uniform air is invariant under 3D
translation and horizontal yaw rotation around `+z`.

- `search_relative_flight(target, ...)` is the core pure-flight entry point:
  launch is always at `(0, 0, 0)`, and `target.position` (when provided) is the
  relative displacement `Δp = p_target - p_launch`.
- Internally, `FlightFrame.from_displacement(Δp)` rotates the horizontal plane
  around `+z` so `Δp` becomes `(r, 0, Δz)` with `r = hypot(Δx, Δy) >= 0`,
  keeping gravity fixed along `-z`. Target directions, warm starts, and any
  custom aerodynamics model are rotated consistently into this canonical frame,
  and the solved launch/arrival vectors are rotated back.
- `search_shot(launch_position, target, ...)` is a thin world-frame wrapper:
  with default `table=None`, it subtracts `launch_position` from
  `target.position`, delegates to `search_relative_flight`, and shifts the
  returned positions back to world coordinates.

## Contract and units

All quantities are SI. Launch time is zero. Arrival time is **elapsed seconds
from launch**. Every target field is optional; at least one must be present:

- position: 3D relative displacement (`search_relative_flight`) or world-frame
  ball-center coordinate (`search_shot`), meters;
- speed: velocity magnitude, m/s;
- velocity_direction: nonzero 3D vector, normalized on input;
- spin_rate: angular-velocity magnitude, rad/s (not revolutions/s);
- spin_direction: oriented angular-velocity vector, normalized on input;
- arrival_time: elapsed seconds.

Each goal supplies a strictly positive error scale. Position error is Euclidean
distance. Scalar errors are signed differences. Direction error is the shortest
angle in [0, pi], using atan2 of cross-product norm and dot product, in radians.
Opposite spin directions are different, not equivalent axes. All errors are
measured at **one shared arrival instant**.

The objective is the sum of squared normalized errors:

    cost = sum((error / scale)**2)

There are deliberately **no additional weights**. Halving a scale quadruples
its penalty for the same error. Scales are preference/tradeoff parameters, not
necessarily measured statistical standard deviations, hard bounds, or success
tolerances. Position uses one distance scale, not per-axis scales/covariance.

Optional per-goal tolerance fields define success and early stopping, without
changing the loss or turning goals into optimizer constraints. `target_met`
requires every active goal to have an explicit tolerance and every verified
error to satisfy it (inclusive). The entire search returns immediately on the
first valid fine-replayed hit, even from an initial or warm-start seed.
Otherwise a candidate is best_effort, even if its objective is very small.
Strict priority/hierarchical optimization is not implemented.

Direction is undefined at zero magnitude. Zero magnitude plus a direction target
is rejected. Exploratory zero vectors receive a finite pi penalty, but cannot
be returned for an active direction objective: the arrival magnitude must exceed
the configured min_direction_speed / min_direction_spin. These minimums are
feasibility filters, not smooth optimization constraints.

Default SearchConfig now uses a 20 ms cooperative wall budget and 32 objective
evaluations maximum. Callers can explicitly configure other budgets. This is a
short-budget baseline, not a hard real-time guarantee: in-progress evaluations
can overrun. The demo reports elapsed search time and overrun independently of
MuJoCo replay/render preparation time.

## Algorithm

1. Search seven variables: launch velocity (3), angular velocity (3), duration.
2. Generate deterministic guesses at several allowed durations. A position goal
   supplies a gravity-only analytical velocity guess. Spin goals/alternating
   transverse spin provide initial spin guesses. A prior candidate may be added
   as a warm start; it is recomputed at the new launch position.
3. Refine each guess with SciPy SLSQP and finite-difference derivatives by default.
   Optional `SearchConfig(gradient_mode="backprop")` supplies discrete reverse-mode
   gradients; see [algorithm, limitations and benchmark](backprop-solver.md). Decision
   variables are normalized separately from objective errors. Launch speed and
   spin magnitude limits are explicit optimizer inequalities; component boxes
   alone would not bound their Euclidean magnitudes.
4. Evaluate with the existing forward predictor. Finer-timestep replay checks
   objective consistency and geometry **before a candidate is retained**.
   Immediately return a valid candidate meeting every target tolerance, even
   if another candidate has lower aggregate loss but misses a tolerance. Until
   success, retain the lowest-cost feasible fine-replayed candidate, not simply
   the last optimizer output. Both SLSQP and experimental projected gradient
   descent use this shared policy. Verification uses only the solver predictor,
   never MuJoCo or feedback from world evaluation. A converged optimizer alone
   is not proof of target success or global optimality.

**Pure flight is the default (table=None): gravity and aerodynamics only.**
No table/net/floor collision detection, rejection, bounce or clearance constraint
participates in the current solver/demo/audit. Legacy geometry is opt-in via an
explicit TableGeometry argument and is outside the current task. With geometry enabled, net hits and contacts before arrival
are rejected; arrival at the first table contact is allowed and is pre-impact.
The geometry replay never propagates a bounce. A minimum net clearance applies
at detected in-span net-plane crossings. Crossing the net or landing on a chosen
half is not mandatory for a generic 3D target.

**Geometry is a candidate filter, not an obstacle-avoidance optimizer.** SLSQP
optimizes the free-flight objective with speed/spin bounds; it receives no smooth
geometry constraints. It can pursue an invalid shot, while the retained feasible
candidate is worse or absent. Multiple seeds help but cannot guarantee discovery
of feasible shots. Geometry inherits the forward predictor's net-plane,
table-footprint, grazing-contact, and unresolved within-step event limitations;
it does not certify table-tennis legality or arbitrary-geometry collision safety.
No across-bounce or racket-contact accuracy claim is made.

## Use

    from ping_pong_sim.planning.inverse_shot import (
        PositionGoal, ScalarGoal, ShotTarget, search_shot,
    )

    target = ShotTarget(
        position=PositionGoal([0.8, 0.2, 1.0], scale=0.02),
        speed=ScalarGoal(7.0, scale=0.5),
        arrival_time=ScalarGoal(0.30, scale=0.02),
    )
    result = search_shot([-0.8, 0.0, 1.2], target)
    if result.candidate is not None:
        print(result.candidate.launch.velocity)
        print(result.candidate.launch.spin)
        print(result.candidate.duration)
        print(result.candidate.errors)
    print(result.status, result.termination)

Install the project dependencies (including SciPy), then run the same example:

    python -m ping_pong_sim.experiments.flight.inverse_shot_demo

## Output and stopping

SearchResult exposes status, candidate (or None), termination reason,
coarse objective-evaluation count, elapsed wall seconds, completed local-search
attempts, rejected replay count, per-attempt optimizer success/status/message
reports, and an explanatory message. Candidate includes
launch/arrival states, duration, fine-replay cost, individual raw and normalized
errors, minimum observed net clearance (None if no in-span crossing), and maximum
normalized-error change between coarse and fine replay.

Statuses: target_met, best_effort, no_valid_candidate, unsupported_regime.
The latter requires all evaluated candidates to hit an unsupported model regime.
No valid candidate found is **not proof that the request is infeasible**.

Successful early termination is `target_met`: skip all remaining optimizer
work and starting guesses. The interrupted attempt is not counted as completed
and has no completed-optimizer report. The successful evaluation is retained
in instrumentation traces. Budget termination is evaluation_budget or
time_budget; otherwise finished. finished means the allotted local attempts
returned, not that SLSQP converged or all targets were reached. Iteration limits
apply per attempt. Wall budgets are cooperative, checked between objective evaluations. Fine replay and geometry
checks belong to an evaluation; one in-progress evaluation can overrun the wall
budget. This is not a hard real-time implementation. Verification rollouts are
additional work, not counted as separate coarse objective evaluations.

## Observed development-host example (2026-11-30)

Under the earlier, deliberately loose configuration (not the current default),
the example above exhausted its 10-second search budget after 1,481 coarse
evaluations (10.009 s including the in-progress evaluation). It returned
best_effort: 5.53 mm position error, -1.114 m/s speed error, and -32.49 ms
arrival-time error, with 0.313 m observed net clearance. These are one run
with competing objectives, not global-optimum evidence, a latency guarantee,
or a target-hardware benchmark. Host load changes budget-limited results.

## Verification and remaining work

Observed on 2026-11-30: the inverse-shot suite passed **30 tests**; the full
repository suite passed **119 tests**, with **2 skipped** opt-in rendering tests
and **1 expected failure** for the existing unresolved high-slip bounce mismatch.
Syntax compilation and git diff --check passed. Docker execution remains
unverified because this host has no Docker executable.

Run:

    python -m pytest -q tests/integration/simulation/test_inverse_shot.py

The tests cover normalization, scale-driven tradeoffs, angular/spin signs,
invalid inputs, analytical gravity recovery with all six objectives, an
aerodynamic position/time recovery with finer forward replay, contradictory
requests, budget interruption, warm starts, net clearance, geometry rejection,
and unsupported models. Three varied aerodynamic targets use an independent
generic RK4 implementation; one searched shot is replayed contact-free in
MuJoCo. These matched-force-law comparisons test numerical consistency, not
independent real-world accuracy. Gravity cases provide an analytical oracle.
Extreme finite direction inputs and a deadline before the first evaluation
have regression coverage from independent code review.

This is a baseline, not a completed engineering gate. Broader varied-shot
recovery, target-hardware latency statistics, broader independent MuJoCo replay
of searched shots, more robust constraint steering, and acceptance limits agreed
with the project owner remain future work. Existing forward-flight model
limitations and unresolved bounce mismatch remain unchanged.

## Statistical validation

See [the pure-flight randomized audit](../research/pure-flight-audit.md) for paired timing/quality
measurements, reproduced defects, and the remaining short-budget search limitations.
