# Docker build portability repair — 2026-12-08

## Observed failure

Joseph’s Mac Docker build reached the native test step: 55 passed, one failed.
The failure was `ignored.contact_count == 0`, but the independent simulation
reported one contact. That is a valid possible outcome, not evidence that the
physics or Docker dependency installation failed. The prior Linux default run
missed; its measured result was incorrectly turned into a universal test rule.

A finite-radius racket can still hit with an incorrect contact position. Both
policies use the same camera-derived plan timing, and measured detector/solver
costs change queue drops, selected estimates and placement errors across hosts.
Even a true timing error is not a mathematical guarantee of a miss.

## Repair

- Functional RGB→fit→plan→physical-contact testing uses test-only modeled
  detection/solve costs of 2/5 ms. Actual RGB processing, inverse planning and
  MuJoCo execution still run. The production demo continues to charge measured
  wall durations; no runtime behavior or physics is changed.
- The integration test still requires a real compensated hit and reversed
  camera-observed outgoing flight for that controlled timing scenario. It checks
  each policy’s actual contact diagnostics, not an always-miss assumption.
- A new physical regression explicitly verifies that the ignored policy can
  hit with a 20 mm placement error. Existing controlled displaced-plan miss and
  absent/late-plan tests remain. Tests are not disabled or skipped to build.
- The browser helper likewise checks independently recorded diagnostics instead
  of requiring every measured-host ignored execution to miss.

## Verification scope

Exact Docker-selected installed-wheel tests rerun outside the checkout with
native OSMesa: **57 passed in 236.73 s**, exit 0. Focused physical/native
regressions: **6 passed in 175.36 s**, exit 0. Browser helper syntax check and
`git diff --check` passed. Runtime source is unchanged from the installed wheel. Actual Docker image build/run on the development host remains
unverified because no Docker runtime is installed. Joseph’s failed build is
container evidence of the original assertion problem, not proof of the repair.
