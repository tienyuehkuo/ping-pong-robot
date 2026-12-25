# Current project demo

From the repository root:

```sh
docker compose up --build
```

Open http://localhost:8776. The white page contains **Generate random demo**,
a generation progress bar (hidden until generation starts), one native-rendered viewport, a **Play/Pause** button and a time slider. It starts idle. Click the button to generate a
new random rally; playback starts automatically and stops on the final recorded
frame. Click Generate again for another random run. Drag the slider to seek
backward or forward; scrubbing pauses playback. Play resumes from the selected
time, or restarts from the beginning after the final frame. Pause holds the
current frame. Both controls are disabled before a recording is ready and while
generating. The slider supports keyboard adjustment. There are no settings
panels or lab navigation. Two controller-processing timelines appear below the
playback controls once a recording is ready.

Generation can take several minutes. The button shows `Generating…` and stays
disabled until the simulation and all frames are ready. The progress bar displays
live stage labels and completed/total counts streamed from the server (camera
frames, arms, rendering frames) followed by browser frame loading. If generation or image
loading fails, the same button shows a retry label; its tooltip gives the error.
No automatic retries select a more successful outcome.

## Display options

Use **Show ball path** to show or hide the yellow recorded flight trail, and
**Show target position** to show or hide the pink target marker. These independent
checkboxes start enabled and work before generation, during playback, while
paused and at the final frame. Switching redraws the current frame immediately;
it preserves playback time, play/pause state and the controller playhead.
Selections remain in effect for the next generated rally on the same page.

All four native display combinations are rendered and buffered for each timestamp.
This increases generation/rendering time, image transfer and playback memory use;
progress counts completed timestamps (each includes four display variants).
Toggling does not request a new simulation, change target selection, or affect
camera/controller inputs, ball physics or the recorded outcome. The ball itself
and the robot arms remain visible. The newest target is shown from the start of
each controller flight, and a struck ball's target stays until just after landing.

### Velocity, spin, estimates and plans

Further checkboxes start disabled. The page draws them over the native
frame from data saved with the recording, so they add no rendered variants, and
nothing hides them: they can appear in front of an arm or the table.

- **Show ball velocity and spin** (white): the simulated ball's actual motion. A
  solid arrow is velocity and a dashed arrow is the spin axis; longer means faster.
  Targets carry no such arrows, because the rally planner is given only a target
  position and flight time.
- **Show estimated ball path, velocity and spin** (green): the receiving
  controller's newest camera-based estimate, including its forecast bounce, up to
  the next surface. Arrows at the ball's estimated current position use the same
  style as the white ones, so both options together show the estimation error.
  Spin is the least certain part: cameras see it only through the curve of the
  flight. The estimate changes when a new one finishes computing, not when its
  frames were captured, and disappears while the controller has no trusted one.
- **Show planned racket path, velocity and normal** (violet): the motion each
  racket is currently commanded to follow. Before commitment the path leads to a
  waiting pose; the strike, braking and return to ready appear once the swing is
  committed. At the planned contact point, a solid arrow is the racket velocity
  and a dashed arrow of fixed length is the direction its face points. These are
  the planner's actual result; they change with each new plan and end at the hit.
- **Show camera views and detected ball** (cyan): the pictures from each robot's two
  cameras, below the main view. A circle marks where that robot's own detector found
  the ball; a view says so when it found none. Nothing here uses the simulated ball's
  true position. Each picture appears once its detection has finished, typically
  about 25 ms after it was taken. The pictures are compressed copies of the ones the
  controllers received. The TX60 arms are missing from them because the arms are
  added after the rally.
- **Show directions measured by controller +X** and **−X**, one option for each robot:
  every direction its cameras have measured since it last hit the ball. A camera turns
  each detected ball into two angles, which is a direction but not a distance. Both
  robots measure all the time, whichever way the ball flies; that is how each one
  notices a ball coming in. In the main view, each line starts at a camera, follows
  the measured direction and ends beside the simulated ball's position when the
  picture was taken. Only that length comes from the simulation, to keep the view
  clear; the robot never receives it. The camera views show the same measurements as
  dots.
  - **Green** lines and dots are the ones the robot's current estimate was fitted to,
    the same estimate as the green path. Before the bounce these are pictures from
    safely before it. The first few from after the bounce correct that forecast, so both
    count. Once there are enough for a fit of their own, only those count.
  - **Cyan** ones were measured but not used: while the ball flies away, before the
    first estimate, close to the bounce, or replaced by pictures from after the bounce.

  Two cameras' lines need not meet: they take pictures at different times, and the ball
  keeps moving. The estimator therefore fits a whole flight instead of crossing pairs
  of lines. The newest line trails the ball because it appears after processing.

Bright lines lie ahead of the shown time and faint ones behind it. These overlays
are computed after the rally ends and never reach a controller.

## Controller processing timelines

Controller +X and Controller −X each have three lanes: detection (blue),
estimation (purple) and planning (orange). Blocks use the existing continuous
peer trace’s absolute simulation start/end times, preserving overlap across
lanes and controllers. Empty space indicates no recorded job in that lane;
no arm-motion or command-execution stage is inferred. Hover over a block for
its start, end and duration in milliseconds.

Click or drag directly on any processing lane to scrub with a mouse or touch.
Scrubbing pauses playback and updates the video, time slider and shared playhead
together. Dragging beyond either end clamps to the start or final frame; releasing
keeps playback paused. Use Play to resume. The existing time slider retains
keyboard adjustment.

One shared playhead follows both lane scrubbing and the playback slider, including
pause, forward/backward scrubbing, resume and endpoint restart. These are recorded simulation-clock
intervals using measured callback costs on modeled parallel lanes, not
OS-thread timings or generation progress. Jobs extending beyond the recording
are clipped visually and identified in their tooltips; their original timings
remain in metadata. A new generation hides the previous traces until the new
recording is ready.

## Reused simulation

The page calls the existing camera-only rally backend unchanged, with a fresh
random seed and a random receive-gallery case (all twelve families and both
directions). It uses clean RGB, a six-second controller window (plus the existing
outgoing-flight recording tail) and the existing eight-command budget. Controller timing, physics, persistent rackets and offline
[TX60 arm rendering](rally-arms.md) are the same as in the Lab rally. Random scenarios can
miss or stop exchanging; continuous multi-round success and 50 mm return accuracy
remain unresolved. See the [rally scope and evidence](rally.md).

Rendered frames are buffered before playback and displayed with
`requestAnimationFrame` at recorded timestamps. Generation runs on the server's
single native graphics thread. The latest successful run is retained in memory;
the next successful generation replaces it. Restarting the server clears it.
This is a local demo, not a multi-user service.

## Launchers and routes

The active demo uses `ping-pong-app --port 8776` or
`python -m ping_pong_sim.demos.demo_app --port 8776`. The Compose service is
`ping-pong-app`. The old Lab alone is deprecated. Native Linux execution
requires OSMesa and `MUJOCO_GL=osmesa`. The Docker image configures these.

- `GET /`: button and viewport, without automatic generation.
- `POST /generate`: one random existing-backend rally; returns its run ID,
  settings, duration, frame timestamps and `controller_timelines` (side, label and
  recorded stage/start_s/end_s intervals for each controller) and `overlays` (camera
  projection, ball motion, and timed estimates, planned strikes and racket paths). When the client sends
  `Accept: application/x-ndjson`, the server streams newline-delimited JSON
  `progress` events followed by `complete` (or `error`).
- `GET /frame?revision=<run-id>&index=<frame-index>`: immutable recorded PNG.
- `GET /health`: `ok`, preserving the container health check.

The frame route also accepts `show_path=true|false` and `show_target=true|false`
(both default to true); these select an already-rendered image from the same run.
Invalid visibility values return 404.

The default server does not mount `/lab/` or the full Lab API. The deprecated lab
and its full rally viewer remain available through the
[explicit lab launcher](lab.md#running-the-retained-application). Stop the default
server first to free port 8776.

## Verification

```sh
python -m pytest -q tests/integration/demos/test_demo_app.py tests/integration/demos/test_generation_progress.py
npm --prefix tools/validation run test:unit
DEMO_URL=http://127.0.0.1:8776 node tools/validation/browser/verify_minimal_rally.cjs
```

The browser check requires Playwright/Chromium (see
[browser setup](../architecture/repository-layout.md#optional-browser-validation)).
It clicks once, checks the minimal interface, verifies live streamed progress
during native generation, and checks pause, forward/backward and keyboard scrubbing, resume, end-of-recording
restart, distinct displayed frames through the exact final frame, image changes,
no page errors and narrow-screen layout. It also checks both controllers’
recorded interval counts, six processing lanes, direct mouse/touch scrubbing,
outside-lane drag release and playhead synchronization. It saves metadata and screenshots under
ignored `results/minimal-rally-acceptance/`. It checks playback, not sustained
physical rally success. Existing physical rally gates are unchanged.

To recheck UI playback without generating another outcome, keep the same server
and its retained run alive and set
`RECORDED_RUN=results/minimal-rally-acceptance/recording.json`; use a different
`OUTPUT_DIR` to preserve earlier evidence. This intercepts only generation in the
browser and reuses that run's original native frames. Alternatively, set
`RECORDED_RUN` to a full exported rally recording and `RECORDED_FRAMES` to its
saved native PNG directory (`0000.png`, `0001.png`, …). The directory must also
contain `display-true-false/`, `display-false-true/` and `display-false-false/`
subdirectories with matching timestamp-indexed native frames for each display
combination; older single-variant exports must be rendered again. No retained server run is
needed in that mode. Neither replay mode establishes fresh generation or a new
physical result.

Verification on 2026-12-22: focused rally tests passed (32 passed, two native
opt-in skips); minimal/Lab/packaging checks passed (75 passed, one native skip);
installed-wheel minimal HTTP tests passed (15 passed). A fresh random native run
produced 361 frames over six seconds. Final-page playback of that unchanged run
displayed 331 distinct frames and the exact final frame, with no page errors;
desktop and narrow screenshots were inspected. The clock/regeneration/error
checks and existing shared-control JavaScript checks passed. Docker build/run
was not verified.
