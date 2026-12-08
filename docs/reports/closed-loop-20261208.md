# Physical closed-loop correction — 2026-12-08

The previous point-only timing replay did not execute the promised return. This
revision adds camera-derived inverse contact planning, an actual moving finite
racket in continuous MuJoCo physics, and independently rendered outgoing RGB
observation. See [run instructions](../../README.closed-loop.md).

## Measured default run

Frozen installed-wheel browser export is summarized in the adjacent JSON.
Measured computation is charged to virtual time, so different host load can
change queued/dropped frames, chosen updates and contact errors. These numbers
are an observed run, not invariant performance guarantees.

- Compensated execution: one physical racket contact at **450.2 ms**.
- Requested outgoing velocity: **[-5, 0, 3] m/s**.
- Actual post-separation velocity: **[-5.4149, 0.0151, 3.2486] m/s**;
  vector error **0.4839 m/s**. No ball-state substitution at contact.
- Outgoing RGB: **19 accepted detections per camera**. Estimated velocity at
  capture epoch 475 ms: **[-5.2888, 0.0114, 2.9704] m/s**. Fit available at
  **722.1 ms**, status `weak_spin`, angular RMS **0.0002372 rad**.
  Velocity is at a later epoch than the separation diagnostic; spin is not
  claimed accurately recovered.
- Ignoring timestamps: **no racket contact**; table bounce at 505 ms, floor
  collision at 1009.9 ms. Retained, not resampled into a success. Its fixed
  observation window includes a bounce: the single-flight fit is invalid as a
  clean outgoing-return estimate (angular RMS 0.02610 rad).

## Verification

Installed wheel tested outside the checkout with native OSMesa rendering:
**66 passed in 283.19 s**, exit 0. Chromium acceptance passed requested/actual
paths, physical contact, independent ignored miss, outgoing RGB estimate, causal
visibility, animation/pause/scrub/replay/speed and JSON export (no browser errors).
With 500 ms command delay, both executions retained **zero contact and no
committed command**. Blank RGB native test retained zero detections, no plan,
no contact and no outgoing estimate. Failed cases were not resampled.
The browser artifact was visually inspected: same-side native camera views,
physical red racket, actual versus requested paths and outgoing RGB evidence
are present. This is a development-browser inspection, not delivery proof on
the user's computer.

## Boundaries

- Fixed preparation cutoff; no joint/reach/speed/acceleration constraints.
- Velocity-goal return, **not landing-target success or net-clearance proof**.
- Existing detector, calibration adapter, aerodynamic estimator and original
  native table scene unchanged. Truth is diagnostic only, not controller input.
- Outgoing observer is passive after the incoming worker drains; fit visibility
  respects actual virtual availability. It does not replan the executed strike.
- Native simulation/rendering may run slower than real time without stretching
  the modeled ball time. Actual measured controller work is not made free.
- **Actual Docker build/run remains unverified**: no Docker runtime on this host.
  Native installed-wheel rendering and browser checks do not substitute for it.
