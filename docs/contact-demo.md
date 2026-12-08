# Random impacts at one fixed point

For browser controls and a side-by-side actual MuJoCo dynamics comparison, use
[the interactive contact viewer](contact-comparison.md). This page describes
the standalone GIF exporter.

Export a directly viewable slow-motion GIF without MuJoCo/OpenGL, browser services,
or additional dependencies (NumPy and Pillow are already project dependencies):

    PYTHONPATH=src .venv/bin/python -m ping_pong_sim.demos.contact_demo --output results/contact-demo.gif --seed 7 --balls 6

A neighboring JSON file records every incident/outgoing vector, regime, impulse,
slip vector, seed and display scale. Change --seed for a different reproducible
sequence. Optional --restitution and --friction specify **generic assumed**
coefficients; the defaults e=0.8 and mu=0.3 are not calibrated table or rubber data.

## Docker (Linux/macOS shell)

Use a checkout containing the contact-demo module (the PR #11 branch until it
is merged). From the repository root:

    docker build -f docker/Dockerfile -t ping-pong-demo .
    mkdir -p results
    docker run --rm --entrypoint python -v "$PWD/results:/app/results" ping-pong-demo -m ping_pong_sim.demos.contact_demo --output /app/results/contact-demo.gif --seed 7 --balls 6

Open results/contact-demo.gif in a browser or image viewer. The JSON metrics
are in results/contact-demo.json. No port mapping is needed: this command exports
files and exits; it does not start the older browser/MJPEG launcher. Override the
image ENTRYPOINT as shown, otherwise module arguments go to the wrong program.
Change --seed to get another sequence. Docker Desktop must be running when using
Docker Desktop. For PowerShell, replace the mount with:

    -v "${PWD}/results:/app/results"

Docker itself has not been built or run on this development host because the
Docker executable is absent. The module export and contact tests run locally.

## What you see

- Every sphere touches the same marked surface point (0,0,0); its center at impact
  is (0,0,R), not incorrectly placed inside the plane.
- Tangential approach speed is uniform over 0.5–7 m/s with uniform azimuth;
  normal approach speed is uniform over 2–8 m/s. Spin has a random isotropic axis
  and uniform magnitude over 0–350 rad/s. Cases are not selected by outcome.
- Cyan is incoming; amber is outgoing. Both complete local arcs are visible for
  comparison. The moving ball follows the corresponding arc through the contact.
- Velocity arrows show instantaneous velocity; purple arrows show oriented spin.
  Fixed lengths are 0.035 m per m/s and 0.0008 m per rad/s, not normalized arrows.
- A separate 6x ball-orientation inset makes the actual spin easier to see. It is
  a visual magnification, not a larger ball used in contact physics.
- The numeric panel gives vectors immediately before and after impact, not the
  gravity-modified instantaneous vectors at other times. Slip and impulse values
  are computed by the same shared contact predictor as the outgoing state.
- Default playback is 0.10x flight speed, with a 450 ms hold at impact and a 550 ms
  hold at the end. The hold does not represent a long physical contact duration.
  The six-ball seed-7 export contains 246 frames and lasts 17.7 seconds, looping.

## Scope

This is a **contact-predictor illustration**, not actual MuJoCo replay or a
validated simulation of contact-force history. Incoming states are sampled at a
known impact and the neighboring arcs are anchored there analytically. They use
only gravity; there is no drag, Magnus force, spin decay, event detection or second
bounce. Orientation is continuous across the impact and integrates the actual
pre/post angular velocity. Velocity and spin jump at the instantaneous impulse.

For the fixed +/-100 ms display window and sampled normal speeds, restitution is
restricted to 0.3–1 to keep the outgoing ball above the plane until the clip ends.
The underlying contact API still supports e=0; resting contact is outside this
demo. --balls accepts 1–50. GIF --fps accepts 5,10,20,25,50 so GIF's 10 ms timing
quantization does not silently change the stated flight speed. Fast spin can still
alias in discrete video frames; numeric spin and its axis are authoritative.

## Tests

    .venv/bin/python -m pytest -q tests/test_contact_demo.py tests/test_surface_contact.py tests/test_contact_models.py

Tests cover reproducible randomness, a fixed contact point, correct one-sided
velocity/spin, no plane penetration in the display window, orientation continuity,
proper rotation matrices, distinct rendered phases, valid GIF frame timing, JSON
metrics and input bounds. The underlying contact solver is unchanged by the demo.
