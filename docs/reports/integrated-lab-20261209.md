# Shared table physics and integrated Lab — 2026-12-09

## Correction

The RGB scene previously relied on MuJoCo's default damped ball/table contact,
while a bounce-detector fixture supplied a special elastic pair and older demos
overrode solver coefficients. That did not define one consistent experiment.

Production RGB, physical-return and legacy playground table contacts now use
immutable `WORLD_PROFILE` (table-world-v1) and the shared 15.625 us contact step.
No per-shot coefficient fitting, ball-state substitution, net removal, or change
to the frozen racket calibration was made. The old launcher no longer overrides
either table solver coefficients or contact-resolution timestep.

The Lab calls existing numerical/native modules directly in one server. Its five
modes are table-contact measurement, RGB estimation, timing diagnostics, physical
camera return and historical simultaneous solver comparison. It shares controls,
records input configuration and actual backend deviations, and exports per-run
provenance/hash data. Eight runs are retained in memory. Historical comparison
keeps its paired native views and explicitly different world-frame/profile;
older unintegrated studies are archived references, not recommended launches.

## Observed verification

- Broad source-checkout regression, excluding the two dedicated production
  contact/table-hit files: **912 passed, 22 skipped, 1 expected failure** in
  515.17 s. The new Lab tests were added separately after this run began.
- Production contact/profile checks: **11 passed** in 65.73 s. Shared-profile
  drift, vertical drop, oblique no-spin, topspin/backspin, dissipative energy,
  and full/half-step convergence. See tests/test_world_profile.py.
- Table-hit detection: **9 passed** in 22.70 s, including actual native RGB
  images of the production rebound (no elastic test override). Native onset
  0.261250 s; camera confirmation 0.261613 s in the declared fixture.
- Independently installed reviewed-wheel app + world-profile tests outside the
  source checkout: **21 passed** in 87.76 s.
- After the final navigation/playback/report correction, final installed-wheel native
  Lab tests outside the checkout: **10 passed** in 20.97 s. These overlap the
  preceding 21 tests; counts must not be summed as distinct tests.

Final installed-wheel Chromium acceptance: **exit 0 in 4m39s**, all five
experiment modes. Checks passed visible navigation, preserved seed/case/image
stress and numeric 2x playback rate, native frame progression, pause/scrub/replay,
JSON download, simultaneous synchronized solver views, actual selected-solver
metrics against immutable run exports, and focus retention on camera reload.
No page errors. Final table and comparison screenshots were visually inspected;
the common header is above the native views, with both comparison panes visible.

Native rendering used Xvfb/GLFW with software Mesa, not a mocked canvas.
Final runtime wheel SHA-256:

f21565dad45f59e961548c3b477923520cb22504918969a9633e45c594f1a7d1

The source assets were compared with installed package assets before browser
acceptance. Generated buffers and screenshots are kept under ignored results/,
not required by installed runtime packages.

## Acceptance-driven integration corrections

Visual review moved shared navigation above component reports. Playback-rate
restoration now compares numeric rates and supports the same rate across
different experiment option lists. The historical report focus selects the
actual recorded solver report, not another solver's metrics with a renamed
method field, and survives camera reload. The browser regression checks exact
selected flight metrics against the immutable run export after asynchronous
completion; a collapsed report panel is not read as if it were visible text.

## Numerical behavior is not physical calibration

A 0.30 m center-height vertical drop in the production scene rebounds with
measured effective restitution about 0.8543. An oblique no-spin fixture measures
about 0.8579. These are numerical observations, not calibrated real-table values.
The analytic spring/damper normal reference is 0.85447; rigid instantaneous
friction/spin response can disagree materially with compliant MuJoCo contact.
The Table mode displays and exports that disagreement rather than tuning it away.

## Remaining boundaries

Docker is unavailable on this development host; container build/run remains
unverified. Native installed-wheel tests are not container execution proof.
No validation on Joseph's computer or real cameras/materials is claimed.
Single-threaded native generation can be slow and is not a hard-real-time service.
Arm limits, full legal-rally sequencing and continuous two-robot play remain
outside this correction. The main return experiment uses a specified 3D
position/time target, not a guarantee of legal table landing.

## Packaging consolidation follow-up

Removed the eight legacy Dockerfiles and eight standalone Compose definitions instead of retaining duplicate launchers under an “archived” label. The only supported pair is now `Dockerfile` and `compose.yaml`; the recipe and localhost port mapping are unchanged. Historical Python studies and numerical evidence remain intact; old packaging is recoverable in Git history. Guides no longer advertise deleted launch commands. Layout regressions enforce exactly one pair and audit Docker build/Compose commands across every Markdown guide/report.

Focused layout, repository, package-entrypoint and Lab regression: **140 passed, 1 skipped in 9.13 s**. The skip is the opt-in native renderer; this packaging-only follow-up does not claim another native/browser run or container execution. Docker is still unavailable on this host.

### Root-level launch simplification

Moved the actual sole recipe/definition to repository-root `Dockerfile` and `compose.yaml`, with build context `.` and no wrappers or aliases. Launch is now `docker compose up --build`; URL remains http://localhost:8776. Root-layout/package/app checks: **140 passed, 1 opt-in native-render skip in 9.25 s**. Dockerfile contents and runtime code are unchanged; container execution remains unverified.
