# Interactive contact prediction versus MuJoCo

Both panes are **native MuJoCo-rendered scenes**, with matching geometry and
camera. Left: the contact predictor's visual replay. Right: the independently
recorded MuJoCo compliant-contact dynamics. No browser-canvas substitute is used.
MuJoCo is a comparison simulator, **not experimental physical ground truth**.

## Native research launch

> Historical standalone study: its dedicated Docker packaging was removed. Use [Ping-Pong Lab](../demos/lab.md) for the supported application; this study remains available through native Python with project dependencies and a working MuJoCo graphics backend.

```sh
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 python -m ping_pong_sim.demos.contact_comparison --port 8080
```

Open http://localhost:8080. Ctrl-C stops the server and rendering worker. Headless rendering needs system OSMesa, or GLFW with a display such as Xvfb; failures are not replaced with schematic views.

## Seeing approach and rebound

- **Cyan tubes:** the entire incoming trajectory, visible from the first frame.
- **Orange tubes:** the entire outgoing trajectory, also visible while paused.
- The painted sphere moves along its own recorded position and quaternion in
  each pane. The white cross marks the nominal impact point. Both path color
  boundaries use measured MuJoCo onset, the shared predictor impulse instant.
- The checkerboard surface, ball, lighting and trajectory tubes are all drawn
  by MuJoCo. Both models use a shared camera fit so framing cannot hide errors.
- Clips include **100 ms before nominal collision and 160 ms afterward**.
  Playback starts after preparation at 0.1x and holds the last frame.
- Pause, replay and scrub locally without recomputing. Previous/next sample and
  onset/separation jumps expose every contact integration step.
- New-ball changes the seed. Apply-to-same-shot changes friction or timestep.
  Camera changes re-render the **same cached numerical dynamics**.

The replay renderer uses non-colliding visual bodies and scene-only trajectory
markers. This does **not** disable contact in the independent dynamics model:
that collision is computed first and recorded. Rendering never calls mj_step,
feeds predictor states into the simulated world, or changes the source clip.
The full trajectories are precomputed debug overlays, not forces or controller
camera observations. Fast spin may alias at display refresh rates; numeric spin
is authoritative.

## Contact comparison setup

A 2.7 g ball with radius 20 mm and isotropic thin-shell inertia strikes a fixed
infinite plane near (0,0,0). Random approach velocity and spin use the same seeded
sampling as the GIF demo. **Gravity and aerodynamics are disabled** here to
isolate contact response; the trajectories are intentionally straight away from
collision, not a full gravity/bounce/rally environment.

Both models share the measured onset state. The recorder checks that no
active-contact step has yet been integrated and that measured velocity/spin
still equal the seeded incoming state; otherwise the clip is rejected. Onset
may have timestep-scale penetration, which is measured rather than concealed.
The predictor makes an instantaneous impulse update; MuJoCo evolves through
finite-duration compliant contact. Initial position/orientation are aligned.

MuJoCo uses an explicit pair with direct solref=(-1e8,-1000), the baseline
high constant impedance, and an elliptic friction cone. Sliding friction is the
explicit common input. Contact dimension is 3, or 1 for friction=0 to avoid
MuJoCo's numerical minimum-friction floor. There is no rolling/torsional friction.

The predictor's reference restitution is the underdamped numerical spring/damper
approximation exp(-pi*zeta/sqrt(1-zeta^2)), zeta=1000/(2*sqrt(1e8)), about 0.8545.
It is **not fitted from the displayed rebound**. Measured restitution is reported
separately. Matching nominal friction does not imply identical behavior between
rigid impulse mechanics and MuJoCo's soft constraints. Visible disagreement is
not tuned away and does not establish which model matches a physical ball.

Baseline timestep is 15.625 microseconds; half-step is 7.8125 microseconds.
Every contact step is retained, with 4 ms flight samples. All velocities/spins
are world-frame; recorded quaternions use w,x,y,z. Outgoing errors compare the
prediction with MuJoCo at its first observed separation, not the most favorable
instant along either trajectory. The regime label belongs to the predictor.

## Preparation, responsiveness and limits

A physical 260 ms clip is simulated and rendered on request, then buffered JPEG
images play locally in the browser. CPU preparation for a new shot or camera can
take tens of seconds; loading is explicit and the prior clip remains visible.
Reported clip-build time includes simulation and native rendering. Image and
numeric caches in the worker are bounded. One compute request is accepted at a
time; excess requests get a busy error instead of an unbounded compute queue.
A response-wait timeout does not terminate a native render: admission remains
occupied until the worker finishes. Graceful shutdown also waits for an active
render; it is not guaranteed to exit immediately during preparation.
Playback FPS is not a real-time dynamics/controller performance claim.

This remains a static-plane contact experiment: no robot-arm execution, flexible
rubber calibration, measured-material validation, camera estimation or rally.
The impulse predictor does not supply a physical contact-force history.

## Verification

Numeric tests:

    .venv/bin/python -m pytest -q tests/integration/demos/test_contact_scene.py tests/integration/demos/test_contact_comparison.py tests/unit/physics/test_surface_contact.py tests/integration/simulation/test_contact_models.py

Native rendering and actual Chromium interaction (select a working backend):

    TEST_NATIVE_RENDER=1 TEST_BROWSER=1 python -m pytest -q tests/integration/demos/test_contact_scene.py tests/integration/demos/test_contact_comparison.py

Tests verify independent MuJoCo recording, no physics stepping in the replay
renderer, non-colliding replay bodies, preservation of source states, both full
trajectory phases, identical numerical states across camera changes, JPEG output,
input/error/busy handling and actual browser controls. Desktop/mobile screenshots
are visually inspected. The development host uses software Mesa/GLFW on Xvfb;
Docker's OSMesa execution remains unverified here.

### Verification record (2026-11-30, native-scene revision)

- Native renderer + actual Chromium focused run: **24 passed** (75.35 s).
- Final full suite with native rendering and browser checks enabled: **264 passed,
  6 skipped, 1 expected failure** (184.22 s).
- Full approach/rebound scenes and desktop/mobile native-image viewer screenshots
  were visually inspected. The browser receives genuine MuJoCo JPEG frames.
- Independent read-only review confirmed native image provenance, per-mode path
  overlays, non-colliding replay bodies, unchanged source dynamics, and camera
  reuse. The shared onset color convention and active-render shutdown wait are
  explicitly documented. Timeout admission has a regression test preventing
  additional queued renders while a timed-out render is still active.
- Host rendering used software Mesa/GLFW on Xvfb; Docker/OSMesa execution remains
  unverified. The 6 skips are not claimed as rendering successes.
