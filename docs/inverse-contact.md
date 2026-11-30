# Analytical inverse contact

## Scope

Fixed contact point/time, isotropic rigid sphere, frozen prescribed surface
motion, explicit constant restitution and Coulomb friction. This inverts
surface_contact.predict_contact; it does not integrate flight or search arm
motions. The returned surface normal and local contact-point velocity are in
world coordinates. No calibrated rubber accuracy, MuJoCo agreement, collision
detection, arm execution, or real-time acceptance gate is claimed.

## Shot-adapted internal frame

J = m (v_target - v_in). For nonzero J, first axis follows J. The second follows
the component of v_in transverse to J; the third completes a right-handed basis.
This spans the incoming/outgoing shot plane when well-conditioned. Parallel,
antiparallel, stationary and near-collinear cases use the least-aligned Cartesian
axis as a stable reference. Changing that reference must not change the physical
answer. Columns of the returned frame are world-frame axes; local = frame.T @ x.
The basis itself is not invariant under boosts; the physical solution is.

## Direct inversion

Let dw = w_target - w_in. The point-contact torque identity is
n cross J = -(I/R) dw. In the internal frame J = (j,0,0), hence:

    dw1 = 0
    n2 = I dw3 / (R j)
    n3 = -I dw2 / (R j)
    n1 = sqrt(1 - n2^2 - n3^2)

Select the positive root because a nonzero impact requires Jn = J dot n > 0.
Reject torque incompatibility, excessive lever arm, zero normal impulse or
|Jt| > mu Jn. For a nonzero exact feasible target this fixes the normal uniquely;
it does not fix all possible racket velocities.

For fixed e, normal approach speed is a = Jn/[m(1+e)]. Let r = -R n and
Kt = 1/m + R^2/I. A canonical contact-point velocity is:

    u = v_in + w_in cross r + Kt Jt + a n

It produces incoming slip -Kt Jt and zero exit slip: sliding-to-sticking,
including the threshold case, or sticking for zero tangential impulse. At the
friction-cone boundary, continued-sliding velocities also exist. With mu = 0,
tangential velocity is unconstrained by impulse; the canonical zero-slip choice
is only one representative. We do not enumerate or optimize these families.
It is not generally valid to reject all arm motions because this representative
exceeds a speed limit. Limits are deliberately outside this API.

## API and runnable example

    PYTHONPATH=src .venv/bin/python - <<'PY'
    from ping_pong_sim.inverse_contact import solve_contact
    from ping_pong_sim.surface_contact import ContactLaw
    r = solve_contact([0,0,-5], [0,0,0], [0,0,4], [0,0,0], ContactLaw(.8,0))
    print(r.status, r.surface.normal, r.surface.point_velocity)
    print(r.velocity_error, r.spin_error)
    PY

Expected: solved, normal [0,0,1], stationary surface, negligible replay errors.
Coefficients here are synthetic, not fitted racket hardware.

Every 'solved' result has passed the existing forward predictor with separate
absolute SI velocity and spin tolerances (defaults 1e-8 m/s and 1e-6 rad/s).
Inputs/results are copied; returned vector arrays are read-only.

Statuses:
- solved: constructed impact meets both output tolerances in forward replay.
- no_impact: target is unchanged within both tolerances; no fictitious surface
  orientation is returned. This is not an executed strike.
- incompatible: exact target fails a model condition, with numerical slack.
  This is NOT proof that no nearby target satisfies tolerances, nor a statement
  of real-world impossibility.
- verification_failed: numerical construction did not pass replay, not an
  infeasibility certificate.
Invalid/nonfinite inputs or floating-point range failures raise ValueError.

The current API accepts ContactLaw, not RubberRacketContact. Speed-dependent
restitution needs a separately bounded scalar inversion respecting the material
fit domain; it must not be silently frozen at an arbitrary speed. Approximate
outgoing targets, interception time, velocity-family selection and arm feasibility
are follow-up work, not hidden optimizer fallbacks.

## Verification

    .venv/bin/python -m pytest -q tests/test_inverse_contact.py tests/test_surface_contact.py tests/test_contact_models.py

The final focused run passed **84 tests** (1.78 s). The inverse module includes 960 seeded
forward/inverse impact round trips across restitution 0/.8/1 and friction
0/.1/.7/3, plus normal analytical rebound, custom inertia, rotating-surface source,
rotation/boost covariance, degenerate frames, invalid inputs and impossible
velocity/spin pairs. Review-driven regressions cover the exact torque boundary,
inside/outside the friction cone, zero-friction violations, output tolerance
semantics, replay acceptance/rejection, input nonmutation and finite-range guards.
An independent read-only mathematics/code review confirmed the inversion signs
and canonical slip construction; its boundary-coverage and finite-range concerns
were addressed. The reviewer did not execute tests.

Round trips establish inversion consistency with our own contact model, not
independent experimental validation. The initial full regression run passed
288 tests, with 9 skipped and 1 expected failure (108.59 s). The final full run
after the review-driven additions passed **298 tests, 9 skipped, 1 expected
failure** (110.66 s), based on main f00142d plus this change. Native-render/browser
checks were not explicitly enabled for this change; skips are not render successes.
Docker execution remains unverified.
