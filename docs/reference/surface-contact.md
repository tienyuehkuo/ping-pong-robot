# Shared forward contact prediction

## Status and scope

This is a mechanically tested **rigid sphere / local plane impact map**, not
experimentally validated rubber physics. It predicts outgoing ball velocity and
spin from incoming state, surface motion, and explicit response coefficients.
It does not locate impacts, integrate a trajectory, predict contact duration or
force peaks, plan a racket hit, or check robot-arm feasibility. The pure-flight
solver, replay collision settings, and MuJoCo contact defaults are unchanged.

The ball has isotropic inertia. The local surface normal and contact-point
velocity are frozen during impact. The table is stationary; a racket may have
prescribed translation/rotation but does not recoil. That approximation requires
the effective racket/arm inertia to be sufficiently large; it is not a claim
that every robot configuration behaves as an infinite-mass surface.

## Mechanics, step by step

All vectors use the world frame; lengths are m, mass kg, linear velocity m/s,
angular velocity rad/s, inertia kg m^2 and impulse N s. The unit normal n points
from the plane toward the ball center. Ball center-to-contact vector r = -R n.

1. **Surface motion.** At the contact point, u = U + Omega cross offset.
   U is velocity of a chosen surface reference point; offset goes from that
   reference point to contact. Omega is surface angular velocity.
2. **Relative contact velocity.** c = v - u + omega cross r.
   Normal approach velocity c_n = (v-u) dot n; tangential slip s = c - (c dot n)n.
   A translating and spinning ball can have zero s without being stationary.
3. **Normal impulse.** For approach (c_n < 0), J_n = -m(1+e)c_n.
   For c_n >= 0, return no_impact with unchanged state. e is restitution in the
   moving surface's normal direction, restricted to [0,1]. This is not a model
   of a ball resting on a table; e=0 still requires subsequent support handling.
4. **Tangential impulse.** The contact slip response has inverse effective mass
   K_t = 1/m + R^2/I. The impulse needed to stop slip has magnitude |s|/K_t.
   While sliding, Coulomb friction supplies up to mu J_n opposite s. Use the
   smaller of those magnitudes, stopping at zero slip rather than reversing it.
5. **Momentum updates.** J = J_n n + J_t;
   v_out = v + J/m; omega_out = omega + (r cross J)/I.

For our thin-shell approximation I = (2/3)mR^2, K_t = 2.5/m.
The default ball is 2.7 g with radius 20 mm. Other isotropic ball properties can
be supplied explicitly; mass/radius/inertia are independent inputs, so changing
mass or radius alone does not automatically update the specified inertia.

### Static versus kinetic friction: an intentional simplification

This is not an endpoint test that uses a large static-friction cone to erase
slip that kinetic friction could not actually remove. For this isotropic sphere,
normal impulse produces no tangential acceleration or torque. While slip is
nonzero, integrate kinetic Coulomb friction in normal-impulse space. Slip stops
when accumulated tangential impulse reaches |s|/K_t. Once stopped, the rigid,
frozen-plane model needs **zero additional tangential force** to remain stuck.
Consequently an independent static-friction coefficient has no effect here;
we do not invent a fitted value for it.

Results distinguish no_impact, sticking (no initial slip), sliding, and
sliding_to_sticking. At the exact stopping threshold, the last label means zero
exit slip; it does not guarantee a finite interval of sticking during impact.
A one-point impulse cannot generate torsional friction about n, so axial spin
is unchanged. Rubber tangential elasticity, finite contact patch, normal/tangent
coupling, changing normal/motion, or a finite-mass recoiling racket require a
richer model and can invalidate this simple no-slip evolution.

## API and separate surface laws

Shared implementation: src/ping_pong_sim/surface_contact.py.

- BallProperties: mass, radius, scalar inertia (defaults from ball_physics).
- SurfaceContact: unit normal, reference-point velocity, angular velocity,
  contact offset. Defaults describe a stationary upward-facing table plane.
- ContactLaw: explicit e and mu for one impact. No universal material defaults.
- predict_contact: returns outgoing velocity/spin, total and tangential impulses,
  normal velocities, pre/post slip, local surface velocity, regime and energy
  changes. Inputs are copied; result vector arrays are read-only by default.

Separate material adapters in contact_models.py:

- **InabaTableContact** keeps its existing parameters/rebound API, source
  metadata, and restrictive planar-backspin/speed support. Its rebound now calls
  the shared mechanics and returns independent writable arrays for compatibility.
  This refactor does not extend its empirical validity to arbitrary topspin,
  sidespin or speeds. Outgoing spin remains a mechanical interpretation, not an
  independently calibrated measurement from that source.
- **RubberRacketContact** accepts a RubberNormalRestitution instance (explicit
  blade rigidity) and explicitly supplied friction. It evaluates the normal fit
  using approach speed relative to the moving surface, preserving the existing
  3–25 m/s restriction. The source fit is normal, zero-spin, center-impact data;
  applying it to oblique/spinning impacts is a baseline modeling assumption,
  **not** an empirically supported extension. Tangential friction/spin transfer
  is not calibrated by that fit. The adapter is not installed into the world.

For improved models, retain common state/result conventions but allow a different
impact solver when simple e/mu mechanics no longer apply. Do not force rubber
compliance into a misleading pair of universal constants.

## Runnable examples

From the repository root, with the project environment installed:

    PYTHONPATH=src .venv/bin/python - <<'PY'
    from ping_pong_sim.surface_contact import ContactLaw, SurfaceContact, predict_contact
    from ping_pong_sim.physics.contact_models import InabaTableContact, RubberNormalRestitution, RubberRacketContact

    # Synthetic coefficients: demonstrate mechanics, NOT a calibrated table.
    r = predict_contact([1, 0, -5], [0, 0, 0], SurfaceContact(), ContactLaw(.8, 1.))
    print('synthetic sticking:', r.velocity, r.spin, r.regime)
    # [0.6, 0, 4], [0, 30, 0], sliding_to_sticking

    # Source-specific table example, within its declared support.
    v, w, metadata = InabaTableContact().rebound([5, 0, -5], [0, -200, 0])
    print('source-specific table:', v, w, metadata['restitution'])

    # Synthetic blade rigidity/friction: demonstrate API, NOT identified hardware.
    racket = RubberRacketContact(RubberNormalRestitution(1.), friction=.1)
    r = racket.predict([4, 0, -5], [0, 0, 0], SurfaceContact(velocity=(0, 0, 2)))
    print('moving racket:', r.velocity, r.spin, r.regime)
    PY

## Verification and what it does not establish

Run targeted tests:

    .venv/bin/python -m pytest -q tests/unit/physics/test_surface_contact.py tests/integration/simulation/test_contact_models.py

Tests cover analytical normal/sliding/stopping cases, transition boundaries,
rolling contact, spin-assisted tangential acceleration, zero friction,
nonapproaching states, e=0, custom inertia, moving/rotating surfaces, Galilean
and rotation covariance, legacy table behavior and unsupported material inputs.
A 500-case seeded sweep checks impulse/momentum, torque/spin, restitution,
friction bounds, relative passivity and lack of slip reversal. An independently
time-integrated half-sine normal-force pulse checks the all-sliding result.
These demonstrate mechanical/numerical consistency, **not real-world accuracy**.
The existing MuJoCo empirical-normal-response tests still run; no agreement of
this new tangential map with MuJoCo or experimental spin transfer is claimed.

For the frozen local surface velocity u, relative kinetic energy cannot increase
for e in [0,1] and mu >= 0. The diagnostic uses a frame *translating* at u, not a
rotating-frame energy or total ball/racket energy. Ball energy in the world frame
can increase because a moving surface does work; that is not a passivity bug.

### Verification record (2026-11-30)

- Targeted contact suite: **47 passed** (1.20 s).
- Full suite: **227 passed, 7 skipped, 1 expected failure** (112.91 s), using
  the default MuJoCo backend. The new module contributes 38 passing cases;
  the pre-existing contact suite contributes 9.
- The independent read-only physics review found no impulse-equation defect;
  its numerical-range concern and suggested coverage were addressed with guards
  and regression tests. The reviewer could not execute tests in its environment;
  the runs above were performed in the main checkout's project environment.
- The three documented examples were executed. Whitespace checks passed.
- An attempted OSMesa-configured run failed during collection because its OpenGL
  backend was unavailable on this host; default-backend tests passed afterward.
  The 7 skips remain skips, not rendering verification. Docker was not built.

Next validation gate: obtain independent incoming/outgoing velocity **and spin**
records for table impacts; split fitting/validation by experiment, report the
supported regimes and errors separately, then evaluate racket contacts using
specified blade/rubber data. Current source-backed fits are not substitutes for
those measurements. No inverse-contact, rally, real-time or calibration gate is
claimed passed by this implementation.
