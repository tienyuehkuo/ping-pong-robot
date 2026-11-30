# Interactive contact prediction versus MuJoCo

A browser viewer compares the instantaneous sphere-plane contact predictor with
an **independently stepped MuJoCo compliant-contact simulation** of the same shot.
Both panes draw recorded 3D states using a shared browser canvas renderer; they
are not MuJoCo-rendered camera images. MuJoCo is a comparison simulator, **not
experimental ground truth**.

## Run with Docker

Use the updated PR #11 checkout until it is merged. From the repository root:

    docker build -t ping-pong-demo .
    docker run --rm -p 127.0.0.1:8080:8080 --entrypoint python ping-pong-demo -m ping_pong_sim.contact_comparison --host 0.0.0.0 --port 8080

Open **http://localhost:8080**. Unlike the GIF exporter, this starts a live HTTP
viewer and remains running; no output-volume mount is required. Stop it with
Ctrl+C. Override the Docker ENTRYPOINT as shown: the existing default still
launches the older random-ball world demo. Docker execution is unverified on the
development host because Docker is not installed.

Local installed-environment alternative:

    PYTHONPATH=src .venv/bin/python -m ping_pong_sim.contact_comparison --port 8080

The viewer requires no external JS/CDN, browser WebGL, or MuJoCo OpenGL renderer.
MuJoCo still runs the actual dynamics on the server CPU. In Docker the existing
OSMesa packages/environment remain present for the other demos.

## Comparison setup

- A 2.7 g, radius 20 mm ball with isotropic thin-shell inertia strikes an infinite,
  stationary plane near the marked origin. Incident velocity and spin use the
  same seeded random sampling as the contact GIF demo.
- Both trajectories begin with the same approach state. The predictor receives
  the **measured contact-onset velocity and world-frame spin**. It does not
  overwrite the MuJoCo state or forces at any point.
- At measured onset, the predictor makes an instantaneous impulse update while
  MuJoCo evolves through its finite-duration compliant contact. Position and
  orientation are aligned at onset; timestep-scale onset penetration is reported.
  The recorder checks that no active-contact integration step has yet run and
  that measured velocity/spin still equal the seeded incoming state; otherwise
  it rejects the clip rather than treating a partial rebound as incoming state.
- MuJoCo uses an explicit contact pair with direct numerical solref=(-1e8,-1000),
  constant high impedance from the existing accuracy-first baseline, and an
  elliptic friction cone. Contact dimension is 3 (sliding friction only), or 1
  when friction=0 to avoid MuJoCo's minimum-friction floor.
- Predictor normal restitution is the underdamped spring/damper approximation
  exp(-pi*zeta/sqrt(1-zeta^2)), zeta=1000/(2*sqrt(1e8)), about 0.8545. This value
  is not fitted from each displayed rebound. Numerical MuJoCo restitution need
  not match it exactly; the observed ratio is shown independently.
- Friction is the same explicit input to each model, not a parameter adjusted
  to conceal discrepancies. A shared numerical coefficient does not guarantee
  identical tangential response between rigid impulses and soft constraints.
- **Gravity and aerodynamics are disabled** to isolate contact. Flight portions
  are straight in this comparison; this is intentionally separate from the
  gravity-only GIF and the full ball-world demo.
- Baseline timestep is 15.625 microseconds (64 kHz); the optional half step is
  7.8125 microseconds. Every contact step is retained, with 1 ms flight samples.
  Velocity and spin are recorded in the world frame; quaternions are w,x,y,z.

## Reading the results

Both panes share physical time, camera, scale and controls. Velocity arrows use
0.06 m per m/s; spin arrows use 0.001 m per rad/s. Arrows are projected in the
selected 3D camera, not normalized or rotated decoratively. A separate enlarged
orientation inset applies the recorded quaternion to painted-ball stripes. Pause, replay, scrub
and change playback speed without rerunning the simulation. Previous/next-sample
buttons and contact-onset/separation jumps let you inspect every contact step.
Apply friction or timestep changes to the same seed before comparing a new shot. Replay uses the
same clip; new-ball generation changes the seed. Scrub through the dense contact
samples to inspect the finite-duration response rather than assuming a display
frame rate resolves it in real time. Fast rotation can alias at display refresh
rates: spin vectors and numeric rates are authoritative.

Outgoing errors compare the predictor's velocity/spin with MuJoCo at its first
observed post-contact separation, not each model's most favorable instant.
The predicted friction regime is a **predictor label**, not a classification of
MuJoCo's friction state. Reference e and measured e are different quantities.
Contact duration is observed contact-onset to separation; penetration is measured
from the ball center relative to the plane and the physical ball radius.

The 100 ms physical clip is prepared on request and then played locally in the
browser. Preparation latency and smooth playback are not a real-time controller
benchmark. Requests are bounded to one simulation per server instance; a second
concurrent preparation receives an explicit busy error. The existing clip remains
visible during preparation or failure. Neither failure nor disagreement is
replaced with a fabricated matching trajectory.

## Limits and verification

This is an isolated static-plane contact experiment, not a full robot arm,
racket rubber calibration, table-material validation, camera observation system,
or autonomous rally. No normal force-time history is inferred from the impulse
predictor. Shared geometry and parameters do not make either model physically
validated. Numerical differences should be investigated, not automatically
attributed to experimental material behavior.

    .venv/bin/python -m pytest -q tests/test_contact_comparison.py tests/test_surface_contact.py tests/test_contact_models.py

Tests verify actual observed contact/separation, quaternion norms, consistent
world-frame metrics, a frictionless mechanical reference, half-step measurements,
and HTTP input/busy/error handling. A deliberately changed predictor must leave
**all recorded MuJoCo trajectory states unchanged**. This protects the essential
independence of the right-hand pane.

## Verification record (2026-11-30)

- Full repository suite with Chromium tests enabled: **260 passed, 6 skipped,
  1 expected failure** in 108.66 s. No OpenGL-rendering verification is inferred
  from the 6 skips.
- Focused comparison suite including actual Chromium integration: **21 passed**
  in 9.15 s. Desktop/mobile screenshots were inspected. Tests exercised replay,
  pause, sample stepping, onset/separation jumps, camera changes, same-shot
  friction changes, new seeds, and preservation of the prior clip on server error.
- Independent review confirmed world/predictor independence and correct
  world-frame spin. Its contact-onset concern was addressed with a runtime
  check of zero previous contact integration steps and unchanged seeded
  velocity/spin, plus a regression assertion of that check.
- Seed 7 at the nominal timestep shows **1.8799 m/s velocity error** and
  **141.324 rad/s spin error** at separation. Reference restitution is 0.8545;
  measured restitution is 0.8689. These are intentionally visible discrepancies,
  not a claim that contact prediction is validated. Half-step and zero-friction
  controls permit targeted investigation.
- Docker configuration and commands are supplied; the image itself was not
  built on this host (Docker unavailable). No physical reference measurements,
  remote-viewer rendering proof, or real-time performance claim is made.
