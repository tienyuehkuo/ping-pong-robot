# Camera → physical racket → observed return

This corrects the scope gap in the point-only timing demo: a finite moving racket
now collides with the ball in continuously stepped MuJoCo. It is not a point
marker, outgoing-state substitution, or a playback of the requested trajectory.

```sh
docker compose -f compose.closed-loop.yaml up --build
```

Open **http://localhost:8776**. Stop with Ctrl+C, then
`docker compose -f compose.closed-loop.yaml down`. Localhost-only, CPU OSMesa,
non-root image; no GPU required. **Actual Docker build/run is unverified** on
the development host because Docker is unavailable. First generation may take
a minute or more; generation speed is not the modeled real-time clock. Joseph
confirmed a successful Mac Docker build and server startup on 2026-12-08;
the subsequent disconnected-response repair still needs a Mac rebuild.

A reload/navigation may close a connection before generation finishes. The HTTP
server now treats broken pipes/resets as disconnected clients, not generation
failures, and does not try to send a second response. Overlapping identical
generation requests share one computation; a later explicit Generate still
starts a fresh measured run. Keep the tab open while the first run generates.

## Closed loop

1. Two same-side cameras produce asynchronous RGB captures of the actual incoming
   launch, through 300 ms. Calibration/clock offsets are supplied.
2. Existing orange component detector → calibrated bearings → accepted multi-view
   aerodynamic estimator. No depth, true position/velocity/spin or simulator
   rollouts enter the controller.
3. Predict the estimated state at the fixed hit deadline. The existing analytical
   `inverse_contact.solve_contact` finds a racket normal/point velocity for a
   requested outgoing velocity **[-5, 0, 3] m/s**, mirrored in X for reversed
   incoming direction, retaining estimated spin. This is a velocity-goal return,
   **not a landing-target optimizer** or a promise of table/net clearance.
4. Detection + fit + incoming curve + inverse planning wall durations are charged
   1:1 on the serialized virtual worker. Image delivery/jitter, backlog, command
   and fixed reaction delay remain modeled. Rendering, simulation stepping, PNG
   encoding and web playback are excluded. Physics may execute slower than real
   time without slowing the modeled ball or making controller work free.
5. Commit the newest command whose effective time is at most
   **max(310 ms, hit deadline−40 ms)**. This fixed preparation window is a demo
   policy, not an inferred hardware reaction time. If no command is ready, the
   racket stays parked and the ball continues; late commands cannot rescue it.
6. At commit, place the unlimited prescribed racket at its planned approach
   position, then translate it continuously through contact. The initial
   placement is unconstrained; joint/reach/speed/acceleration limits are excluded
   as requested. They are **not** silently treated as verified robot feasibility.
7. MuJoCo alone computes the actual contact impulse. The ball state is assigned
   only once at launch, never at the planned hit or outgoing velocity. The native
   table/net/cameras and aerodynamic world remain unchanged; a finite 120 mm
   radius, 8 mm half-thickness, high-mass prescribed racket and its existing
   compliant contact pair are added. MuJoCo is a simulation, not experimentally
   validated physical truth.
8. Render the independently recorded outgoing world through the same cameras.
   Apply the same image stress, detector and bearing adapter. A passive outgoing
   observer uses the same virtual worker **after incoming work drains**, FIFO
   delivery order. It charges detector and estimator time. This does not feed
   privileged state back into the hit or alter the just-executed return.

Outgoing RGB capture is fixed from deadline+25 ms onward, independently of true
contact/miss. Its single-flight fit uses deadline+25..160 ms captures, never
truth-selected separation/bounce timestamps. A collision/bounce or missed hit
inside that window can invalidate the fit; angular residual/status are exported.
Ignoring timestamps does **not** guarantee a miss: a finite-radius racket can
still contact the ball, and measured host timings change the chosen plan. The
comparison reports both actual outcomes instead of requiring one to fail.
No accepted detections means no fabricated estimate. Spin remains weakly
observable. These are limitations, not suppressed failed trials.

## What the viewer shows

- One main native camera-driven return execution: full actual incoming/outgoing
  path, moving red racket, incoming fitted curve and green controller-requested
  outgoing path. Requested paths are predictor-only, not substitutions for physics.
  The unrequested delay-ignored comparison is removed from the main viewer and
  visible summary. Existing internal audit traces remain in JSON for regression
  compatibility; they are not an additional requested feature.
- Incoming delivered camera images and separate outgoing RGB camera panels for
  the compensated execution, with capture/delivery/processing timestamps and
  camera-derived outgoing state only after computation completes.
- Pause, scrub, replay, speed, latency/image controls and full JSON export. Both
  executions and both outgoing observers are exported; missing/late plans remain.
- Complete-run summary is explicitly diagnostic and contains true contact and
  post-separation state for scoring, separately labeled from camera estimates.
  Full yellow trajectories include future diagnostic states, never planner input.

The original point-only demo (`compose.timing.yaml`, port 8775) remains available
as a diagnostic baseline, **not completion of physical closed-loop execution**.

Native launch after installing the project and OSMesa:

```sh
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 OPENBLAS_NUM_THREADS=1 \
python -m ping_pong_sim.closed_loop_demo --port 8776
```

Functional RGB-to-contact build tests inject fixed modeled detection/solve costs
(2/5 ms) so host speed does not decide pass/fail; real image processing, fitting,
planning and contact still run. This is a test-only fixture: the running demo
still charges actual measured wall time. Separate controlled physical tests cover
both small-error hits and deliberately displaced misses, plus absent/late plans.

Physical and causal tests: `tests/test_timing_return.py`,
`tests/test_closed_loop_demo.py`; browser acceptance:
`tools/validation/verify_closed_loop_demo.cjs`. Rendering tests require
`TEST_NATIVE_RENDER=1`. Installed-wheel and browser outcomes are recorded in the
[curated physical audit](docs/reports/closed-loop-20261208.md): 66 installed-wheel
tests passed and browser acceptance passed. Docker execution is not inferred
from them.
