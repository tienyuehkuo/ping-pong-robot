# Docker RGB perception demo

With Docker Desktop (or Docker Engine + Compose) running, from this directory:

```sh
docker compose -f compose.rgb.yaml up --build
```

Open **http://localhost:8774**. Stop with Ctrl+C, then
```sh
docker compose -f compose.rgb.yaml down
```

No GPU is required: native MuJoCo rendering uses CPU OSMesa. The build installs
and tests a wheel outside the source directory; startup is lazy and generation
begins when the browser opens. The first image batch can take several seconds,
especially for false-detection cases. This is a local single-user shared batch,
not a public server. The Compose port binds to **127.0.0.1**, not all interfaces.

Alternative without Compose:

```sh
docker build -f Dockerfile.rgb -t ping-pong-rgb .
docker run --rm --init -p 127.0.0.1:8774:8080 ping-pong-rgb
```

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

## Timing interpretation

This is **offline generation followed by buffered replay**, not a paced streaming
benchmark. Detection timing includes the existing RGB component detector and
calibrated pixel-to-bearing adapter. Solver timing excludes prediction. Both
exclude rendering/acquisition, image degradation, PNG encoding, overlays, network
transfer and browser playback. Wall includes scheduling interruptions; CPU does
not isolate stages from other process threads. No hard real-time deadline,
queue behavior, dropped-late-image policy or target-hardware speed is certified.
The next-arrival gap is shown for comparison, not proof of successful scheduling.

This simple synthetic free-flight scene is not real footage, a table/racket/arm
rally or a physical camera model. Known calibration and clock offsets are required;
white balls, real lighting/backgrounds, motion exposure and reliable clutter
rejection remain unvalidated. The accepted numerical solver is unchanged.

## Verification

Native rendering, API/invalid-input checks, per-arrival prefix processing, timing
fields, no-ball/ambiguous modes and unchanged solver regressions have automated
coverage in tests/test_rgb_demo.py and the existing perception/solver tests.
Browser acceptance is in tools/validation/verify_rgb_demo.cjs (Playwright/Chromium).

Verified locally: 48 tests passed from source and the same 48 passed against an
installed wheel outside the checkout, with native rendering enabled. Chromium
verified distinct animated camera frames, pause/scrub/replay/speed, mask/overlay
toggles, next launch, regeneration, ambiguous/missing/lone-clutter modes and JSON
download, with no page errors. Evidence is retained locally in reports/rgb-demo/.

**Docker build/run itself is unverified on the development host because Docker is
not installed.** macOS, Windows, ARM and your computer's performance are likewise
unverified; local native tests are not a claim that those executions passed.

For a native installed-Python launch with OSMesa available:

```sh
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 python -m ping_pong_sim.rgb_demo --port 8774
```

See docs/rgb-bearing-pipeline.md for detector/calibration conventions, and
README.multiview.md for the earlier ideal-bearing old/new solver viewer (separate
service on port 8773, not the RGB demo).
