# Docker RGB perception demo

Use the [unified Lab](lab.md). With Docker running, from repository root:

```sh
docker compose -f docker/compose/compose.lab.yaml up --build
```

Open **http://localhost:8776/lab/camera/**. Stop with Ctrl+C, then
```sh
docker compose -f docker/compose/compose.lab.yaml down
```

No GPU is required: native MuJoCo rendering uses CPU OSMesa. The build installs
and tests a wheel outside the source directory; startup is lazy and generation
begins when the browser opens. The first image batch can take several seconds,
especially for false-detection cases. This is a local single-user shared batch,
not a public server. The Compose port binds to **127.0.0.1**, not all interfaces.

Archived standalone alternative (deprecated for integrated use):

```sh
docker build -f docker/Dockerfile.rgb -t ping-pong-rgb .
docker run --rm --init -p 127.0.0.1:8774:8080 ping-pong-rgb
```

## Table scene and flight direction

The revised viewer uses a regulation-size native MuJoCo table (2.74 × 1.525 m),
white boundary/center lines, legs, floor, and a 15.25 cm net. Table surface is Z=0,
floor Z=-0.76 m. Both calibrated sensors are on the **+X end** at
(2.25, -0.6, 0.85) and (2.25, +0.6, 0.85) m, aimed over the table.
The overview shows their dark camera bodies and the full table.

Choose **Incoming toward cameras** or **Outgoing away from cameras**, plus an
explicit **Flight type**: standard drive, fast low drive, high slow lob, wide
diagonals in either direction, high descending flight, strong topspin, or strong
sidespin. Nominal longitudinal speeds range from 3 to 9 m/s, launch heights from
0.25 to 1.25 m above the table, lateral speeds from -2.8 to +2.8 m/s and spin up
to 240 rad/s. Each family has seeded position/velocity variation, not a different
name for the same path. Initial parameters are shown on screen and in JSON.

Even launch IDs are incoming, odd IDs outgoing; Next launch advances by two and
cycles the eight flight families. Case IDs 0/1 are standard, 2/3 fast, 4/5 lob,
6/7 diagonal left-to-right, 8/9 reverse diagonal, 10/11 descending, 12/13 topspin,
14/15 sidespin. Larger IDs repeat these families with new seeded perturbations.
Switching Flight type selects that family directly, preserving direction. These are
separate free-flight launches, not an incoming-to-outgoing racket strike. Actual
MuJoCo stepping uses gravity, drag, Magnus force and spin decay in the table/net
scene; any contact in this flight window fails generation instead of fitting
across a bounce with a collision-free solver. No bounce/racket realism is claimed.

The native 3D overview animates the independently simulated ball. The **yellow**
full path is diagnostic actual-flight data (including future positions), never
solver input. The **cyan** full path is the current fit from RGB-derived bearings;
it remains visible while paused. Extreme early estimates outside the 5 m overview
bounds are clipped for display, not corrected. Both camera panels retain their
actual captured RGB images, with detection/path overlays added only afterward.
The mask and empty/distractor stress modes affect sensor input, not the diagnostic
world overview; a visible overview ball is NOT evidence of a sensor detection.

## What you can test

- Both actual native MuJoCo RGB camera views, captured asynchronously at 30 Hz
  each with phase, jitter and drops; each view holds its last acquired image.
- Pause, scrub, replay, playback speed, seed and launch navigation.
- Orange-pixel mask and overlays on/off; green crosses are accepted centroids,
  not certified circles. Images are processed before any overlays are drawn.
- Cyan paths are predictions from the current prefix fit, projected onto each
  camera for display; the last ring is its 450 ms forecast. These overlays never
  become sensor observations. Paths can be absent/off-screen for early bad fits.
- Per-image wall and process CPU time, separate solver wall/CPU time, and gap to
  the next scheduled image. CPU time is process-wide, not an isolated thread timer.
- Solver runs a full cold refit after each image once each camera has at least
  two valid detections. Early fits can be ill-conditioned or wildly inaccurate.
- Clean, pixel noise, Gaussian blur, occlusion, two-orange-object ambiguity,
  black frames, and lone orange clutter that fools the current detector.
- JSON export contains every arrival, bearing, calibration, prefix fit status,
  forecast and timing. Export accuracy is simulator-only scoring after fitting;
  no-ball images deliberately have no accuracy score.

Hard cases are not resampled until the solver succeeds. Fast, high or wide
flights can leave a camera view, produce too few detections, or give poor fits.
The gallery is for investigating those failures, not claiming reliable tracking
across this entire range. The full world path remains diagnostic only.

Reproduce all sixteen clean family/direction cases with:

```sh
MUJOCO_GL=osmesa python -m ping_pong_sim.experiments.rgb_flight_gallery
```

It writes per-case outcomes and a contact sheet under reports/rgb-flight-gallery/.
The frozen seed-20261207 run covered all sixteen clean family/direction cases: all
returned 450 ms forecasts within 10 cm; fifteen retained weak_spin status and one
was ok. Six images were rejected in the descending outgoing case. This small
synthetic gallery is not evidence of real-camera robustness or accurate spin.
All outcomes are archived in docs/reports/rgb-flight-gallery-20261207.json.

## Timing interpretation

This is **offline generation followed by buffered replay**, not a paced streaming
benchmark. Detection timing includes the existing RGB component detector and
calibrated pixel-to-bearing adapter. Solver timing excludes prediction. Both
exclude rendering/acquisition, image degradation, PNG encoding, overlays, network
transfer and browser playback. Wall includes scheduling interruptions; CPU does
not isolate stages from other process threads. No hard real-time deadline,
queue behavior, dropped-late-image policy or target-hardware speed is certified.
The next-arrival gap is shown for comparison, not proof of successful scheduling.

This native table free-flight scene is not real footage, an arm/racket rally
or an experimentally validated physical camera model. Known calibration and clock offsets are required;
white balls, real lighting/backgrounds, motion exposure and reliable clutter
rejection remain unvalidated. The accepted numerical solver is unchanged.

## Verification

Expanded-gallery revision: 49 source tests and 49 installed-wheel tests passed
with native rendering. All eight families in both directions were stepped in
the native table scene for three fixed seeds (48 launches) without table/net
contact. Chromium verified direct family selection, materially higher lob paths,
wide-diagonal parameters, all prior controls/stress modes and JSON export with
no page errors. This is functional coverage, not a tracking-accuracy guarantee.

Native rendering, API/invalid-input checks, per-arrival prefix processing, timing
fields, no-ball/ambiguous modes and unchanged solver regressions have automated
coverage in tests/test_rgb_demo.py and the existing perception/solver tests.
Browser acceptance is in tools/validation/verify_rgb_demo.cjs (Playwright/Chromium).

Verified locally: 48 tests passed from source and the same 48 passed against an
installed wheel outside the checkout, with native rendering enabled. Chromium
verified distinct animated camera frames, pause/scrub/replay/speed, mask/overlay
toggles, next launch, regeneration, ambiguous/missing/lone-clutter modes and JSON
download, with no page errors. The revised native-table scene also passed the
same 48 source and 48 installed-wheel tests; Chromium verified animated 3D
overview frames, both incoming/outgoing choices and same-side camera calibration. Evidence is retained locally in reports/rgb-demo/.

**Docker build/run itself is unverified on the development host because Docker is
not installed.** macOS, Windows, ARM and your computer's performance are likewise
unverified; local native tests are not a claim that those executions passed.

For a native installed-Python launch with OSMesa available:

```sh
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 python -m ping_pong_sim.demos.rgb_demo --port 8774
```

See docs/rgb-bearing-pipeline.md for detector/calibration conventions, and
[multiview guide](multiview.md) for the earlier ideal-bearing old/new solver viewer (separate
service on port 8773, not the RGB demo).
