# Camera → physical racket → observed return

**Scheduling update (2026-12-12):** the physical-return demo uses independent perception, flight-estimation and return-planning lanes. Planning consumes a private estimate snapshot; estimation continues while planning is busy. The timing-only diagnostic still uses perception and a combined estimation/curve lane. See [current scheduling and timing semantics](../reference/concurrent-scheduling.md). This supersedes serialized-worker descriptions below; older verification sections are historical. Warm-starting, fixed hit/commit policy and physics are unchanged.

This corrects the scope gap in the point-only timing demo: a finite moving racket
now collides with the ball in continuously stepped MuJoCo. It is not a point
marker, outgoing-state substitution, or a playback of the requested trajectory.

```sh
docker compose up --build
```

Open **http://localhost:8776**. Stop with Ctrl+C, then
`docker compose down`. Localhost-only, CPU OSMesa,
non-root image; no GPU required. **Actual Docker build/run is unverified** on
the development host because Docker is unavailable. First generation may take
a minute or more; generation speed is not the modeled real-time clock. Joseph
confirmed a successful Mac build/server startup of the now-removed standalone recipe on 2026-12-08;
the subsequent HTTP and specified-target corrections still need a Mac rebuild.

A reload/navigation may close a connection before generation finishes. The HTTP
server now treats broken pipes/resets as disconnected clients, not generation
failures, and does not try to send a second response. Overlapping identical
generation requests share one computation; a later explicit Generate still
starts a fresh measured run. Keep the tab open while the first run generates.

## Scenario return targets

The return viewer now defaults to **Target → Varied tabletop targets**. Next scenario
varies the requested return as well as the incoming ball. Target gallery v2_tabletop uses
a separate seed/case random stream, without changing incoming draws or filtering
by solver/world success. For the selected receiving half, targets lie on the
opposite half: depth 0.45–1.20 m, lateral position ±0.60 m, and arrival
0.32–0.50 s after the scheduled hit. Target height is the canonical table surface
plus ball radius (currently 0.02 m), so the ball bottom touches the tabletop at
the requested point. X/Y remain at least 160 mm inside outer edges. Tolerance
remains 50 mm. The old v1 gallery used airborne heights; saved explicit targets
remain unchanged.

The unchanged solver still optimizes a ball-centre position at a specified time.
These tabletop aims do not guarantee net clearance, a descending arrival or a
legal first outgoing bounce. Existing point/time error scoring remains separate
from landing-in acceptance; reaching the target tolerance alone is not proof of
a legal return. World/net physics and calibration are unchanged.

The displayed target values update to the server-selected target after generation.
Choose **Fixed / manual** to edit and preserve a target across scenarios. Existing
API requests with explicit target coordinates and no `target_mode` remain fixed;
`target_mode=varied` explicitly requests the scenario target even if stale displayed
coordinates accompany it. New physical API requests without target fields default
to varied. Lab provenance records the resolved target, selection mode and gallery
version; the standalone viewer records the same mode/version. Existing recordings
and low-level physical fixtures retain their explicitly supplied targets.

## Default predict-ahead receive prototype

**Incoming scenarios:** receive mode now uses a dedicated table-receive gallery
with 12 visibly varied families: standard, fast low, high arc, two crosscourt
directions, high descending, strong topspin/sidespin, short backspin, deep drive,
and two wide lanes. Forward speed centers span 3.1–5.1 m/s, launch heights
0.30–1.15 m, and crosscourt lateral speed reaches ±1.5 m/s. Within each family,
position varies by up to ±80 mm laterally and ±35 mm vertically, forward speed
by ±7%, lateral/vertical velocity by ±0.16/0.12 m/s, and spin magnitude by ±30%
plus ±10 rad/s per axis. Seed/case variations are deterministic and drawn once,
with no outcome-based rejection or resampling. **Next scenario** advances to the
next family; after twelve clicks, families repeat with fresh variations.
The old eight-family gallery is retained as **Legacy table receives (replay)**
(`launch_set=receive_v1`). Old recorded detections require that version when
replayed against native execution; their original `auto` referred to v1.
New exports include `flight.gallery_version`; curated old fixtures explicitly
select v1 without changing their measurements or quality assertions.
The original fast/wide/off-table stress gallery remains available under
**Advanced settings → Incoming shots → Original stress gallery**
(`launch_set=stress`). Fixed-hit and other diagnostic scenes retain their old
launches. Captures, execution and exported flight metadata use the same selected
launch definition. Changing the input gallery does not change table/net physics,
racket calibration, controller search, or guarantee a successful return.

Physical return now opens in **Predict ahead / confirm rebound** mode. In Advanced
settings, select the receiving half (+X or −X), or explicitly choose **Fixed-hit
diagnostic** to reproduce the older demo. Existing saved Lab settings migrate once
to the new default; subsequent explicit selections are retained. Receive mode defaults to a
1.2 s planning horizon (850–1400 ms); this is a maximum, not a fixed hit time.
The backend query is `receive_after_bounce=true&receiving_side=1`.

- While the ball is incoming, the camera fit predicts a table impact and applies
  the existing rigid bounce model using the static production-profile reference
  restitution and friction 0.3. These are provisional simulation assumptions,
  not measured physical material calibration. No MuJoCo search rollouts occur.
- Planning starts before confirmation. The unchanged accepted return solver
  receives the predicted post-bounce flight. During impact quarantine, the frozen
  trusted prefit can still prepare plans. Confirmed camera postfits replace the
  bounce-model extrapolation and allow corrected plans. Before a full postfit is
  observable, every unique bearing beyond the impact uncertainty window can
  update a rebound MAP estimate, even from one camera. Each snapshot refits its
  complete post-window history against the same predicted bounce prior, avoiding
  repeated counting of an earlier posterior. Position/velocity corrections and
  weakly observed spin uncertainty are exported. The prior scales (15/15/5 mm
  position, 1 m/s velocity, 30 rad/s spin) and 1.5 mrad bearing noise are explicit
  engineering assumptions, not calibrated statistical guarantees.
- Prefer an interception region 250 mm inside to 350 mm beyond the receiving
  end edge, at 80–750 mm height and after bounce +80 ms. Sample the predicted
  trajectory every 5 ms and choose the feasible point closest to the edge; its
  arrival determines the contact time. If the region is no longer feasible, use
  the closest feasible point on the remaining receiving-half trajectory before
  the next modeled table/net/floor event. Reserve the observed last planning cost
  ×1.25 (minimum 10 ms, initial estimate 40 ms ×1.25), command/reaction/extra-plan
  delays, and the 40 ms stroke buffer. Actual completion/command availability
  still gates execution. The reserve is an engineering estimate, not a latency
  or actuator guarantee.
- At its own hit time −40 ms, commit the latest valid completed plan, including
  a prediction-based plan with no camera-confirmed bounce. Newer available
  rebound estimates must agree within 50 mm contact position and 0.5 m/s incoming
  velocity, and must place contact before the next surface event. Estimates incur
  command/reaction delay too. Explicit rejection/holds invalidate pending plans;
  missing confirmation alone does not. A coherent pending plan survives an
  incoherent replacement; later updates cannot rewrite an earlier committed hit.
  Exports distinguish `prediction_based_plan` from `camera_confirmed_matching_plan`.
- Incoming RGB acquisition has a maximum 750 ms horizon and closes earlier at
  stroke commitment. The scheduler selects commitment from completed controller
  work, never world contact truth. Prerecorded no-racket frames at/after that
  boundary are not acquired, processed, or exported; earlier captured frames
  retain their timestamps and drain even if delivery occurs after commitment.
  The same boundary is enforced in virtual, process-isolated and serial lanes.
  Exports identify not-acquired frame IDs separately from frame drops. Missing
  camera confirmation still permits a prediction-based attempt.
- Physical execution initializes the ball only at launch and independently steps
  table, net and moving-racket contacts. Exported `legal_receive` requires exactly
  one preceding table contact on the chosen half. Contact records score the
  result; they never gate control. The racket starts 80 mm retracted from its
  solved linear stroke and follows a cubic normal approach that joins the solved
  pose, velocity and zero normal acceleration at contact. Placement/reach/speed
  remain unconstrained. This is prediction-only clearance, not a guarantee against
  arbitrary unknown ball-state errors. Exported activation overlap and maximum
  penetration are evaluator diagnostics, never controller feedback.
  This is a one-receive prototype, not a complete
  serve/rally rules engine. Net contact and missed/late plans remain visible.
- Outgoing acquisition and target scoring use the selected hit time, not the
  maximum horizon or truth-selected actual contact. An intercepted return may
  still miss the target or net; inverse search and flight remain unchanged. The
  requested outgoing overlay now samples relative to the solver launch epoch,
  starting exactly at the planned contact point.

Recorded-bearing audit (no rendering or production-throughput claim):

```bash
python -m ping_pong_sim.experiments.control.receive_recording_audit recording.json --output results/receive-audit.json
```

Add `--process-lanes` to measure the production process-isolated scheduler;
`--trace-output results/receive-trace.json` writes compact completion diagnostics.
This reuses exported RGB detections and capture timestamps, measures new
estimation/planning costs, then independently executes the selected racket.
It reports actual target error separately from predictor error; a clean contact
alone does not establish target success.

Receive mode preserves process-isolated finish-then-latest scheduling and cold
return solves; experimental anytime/rail/refresh modes cannot be combined with
it. Other Lab components retain the configuration as provenance without applying
receive mode; the timing-only diagnostic uses its fixed 450 ms horizon.

## Closed loop (optional fixed-hit diagnostic)

1. Two same-side cameras produce asynchronous RGB captures of the actual incoming
   launch, through 300 ms. Calibration/clock offsets are supplied.
2. Existing orange component detector → calibrated bearings → accepted multi-view
   aerodynamic estimator. No depth, true position/velocity/spin or simulator
   rollouts enter the controller.
3. Predict the estimated incoming state at the delay-aware hit deadline. The
   existing **direct_contact.search_direct_contact** solver optimizes racket
   normal and point velocity against your **original world-space hit target**,
   using the existing frozen calibrated-contact.json controller model (no new
   calibration and no per-shot world feedback).
   Edit target X/Y/Z, elapsed post-hit time and position tolerance before Generate.
   Default: (-0.8, 0.2, 0.35) m, 0.4 s after the scheduled hit, tolerance 0.05 m.
   This is a 3D position/time target, **not a required landing on the table**.
   The demo adapter exposes position/time; the underlying accepted solver also
   supports other final-state objectives. It no longer uses a fixed outgoing
   velocity. Search uses a cooperative 80 ms budget, 120 evaluations, one start
   and one fine verification; full actual computation is charged, including
   verification and requested-path construction. No candidate means no command;
   a best-effort candidate is explicitly reported, not relabeled target_met.
   Existing solver numerical search bounds are not actuator-feasibility claims.
4. Detection + fit + incoming curve + inverse planning wall durations are charged
   1:1 on the concurrent processing lanes. Image delivery/jitter, backlog, command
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
   table/net/cameras, materials and aerodynamic model remain unchanged; a finite 120 mm
   radius, 8 mm half-thickness, high-mass prescribed racket and its existing
   compliant contact pair are added. MuJoCo is a simulation, not experimentally
   validated physical truth. The incoming camera-scene timestep stays 100 us
   until commit; the added stiff racket contact is then resolved at the existing
   accepted contact TIMESTEP (15.625 us), also for no-command runs. This is
   numerical refinement, not material/geometry retuning; a half-step convergence
   regression checks the resulting position and outgoing velocity.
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

## Camera-only table-hit detection

Incoming physical-demo observations also feed a prediction-led segment detector.
The current pre-impact fit predicts a descending ball-center crossing one radius
above the calibrated tabletop, inside its boundaries. A bounded impact-time
window protects that estimate: captures around/after the window are kept separate,
not appended to the original free-flight fit. A separate post-impact fit must
supply consistent camera evidence before a hit is confirmed. Classification uses
corrected capture timestamps, not arrival/processing order. Prediction alone is
not confirmation. This is a one-impact detector, not a full rally state machine.
The initial engineering bounds are ±35 ms around predicted contact, 6 mrad
pre-fit observation gating, 4 mrad fit RMS, and 80 mm impact-position agreement.
These are not calibrated confidence intervals. At least four captures per camera
and a clean early segment are required; otherwise the detector withholds a fit.

The viewer exposes only decisions whose measured estimation has finished. Its
timeline shows the predicted impact window and detection state; the exported
trace preserves the decision history. Detection work is inside the charged
incoming-estimation block. Unconfirmed cross-impact extrapolation cannot create
a new racket plan; a causally effective segmentation hold invalidates older
plans until a later usable segment is available.

**Scope:** the existing short capture sequence and hit fixture are unchanged.
They may contain no table bounce; the display must not invent a confirmation.
Adding detection is not a claim that the present return demo enforces the
one-own-half-bounce rule or handles an entire rally. Simulator contact records
are diagnostic test references only, never detector inputs.

The native camera test includes both the unchanged scene's settling table contact
(which must remain unconfirmed) and a separately declared, test-only elastic
contact fixture (which must confirm from rendered ball observations). That
fixture is not a calibration of a real table and does not change production
contact materials. Synthetic tests also cover uninterrupted flight, off-table
crossings, missing views, delayed old captures, and immutable pre-impact fits.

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
- Processing time blocks directly under the main animation: image processing,
  incoming-flight estimation (including trajectory prediction), return-hit solving
  (including verification/requested path), configured extras, command/reaction and
  the reserved stroke buffer. Hover for job/start/end/duration; the cursor follows
  playback, pause and scrubbing. Faint future blocks are explicitly complete-run
  diagnostics, not estimates already available to the controller. Substage wall
  durations are measured and exported in each solver job; they partition the
  existing charged solve, not additional synthetic compute time.
- Pause, scrub, replay, speed, latency/image controls and full JSON export. Both
  executions and both outgoing observers are exported; missing/late plans remain.
- Complete-run summary is explicitly diagnostic and contains true contact and
  post-separation state for scoring, separately labeled from camera estimates.
  Full yellow trajectories include future diagnostic states, never planner input.

The point-only experiment is available in the Lab at `/lab/timing/`
as a diagnostic baseline, **not completion of physical closed-loop execution**.

Native launch after installing the project and OSMesa:

```sh
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 OPENBLAS_NUM_THREADS=1 \
python -m ping_pong_sim.demos.closed_loop_demo --port 8776
```

Functional RGB-to-contact build tests inject fixed modeled detection/solve costs
(2/5 ms) so host speed does not decide pass/fail; real image processing, fitting,
planning and contact still run. Functional tests also use a generous 1 s / 300
evaluation search budget rather than asserting accuracy under build-host timing.
This is a test-only fixture: the running demo
still charges actual measured wall time. Separate controlled physical tests cover
both small-error hits and deliberately displaced misses, plus absent/late plans.

Physical and causal tests: `tests/integration/demos/test_timing_return.py`,
`tests/integration/demos/test_closed_loop_demo.py`; browser acceptance:
`tools/validation/browser/verify_closed_loop_demo.cjs`. Rendering tests require
`TEST_NATIVE_RENDER=1`. Installed-wheel and browser outcomes are recorded in the
[earlier velocity-goal audit](../reports/closed-loop-20261208.md). The
[target correction audit](../reports/closed-loop-target-20261208.md) supersedes
those outcomes: 90 installed-wheel tests passed, and browser target/marker/physical
return checks passed. The recorded production camera-driven run had 16.36 mm
physical target error within its 50 mm tolerance. Docker execution is not inferred from them.

An intermediate adapter exposed a 389 mm physical miss despite a close predictor
result. That exposed both bypassed existing contact calibration and under-resolved
stiff contact. The adapter now reuses the frozen controller model and accepted
contact timestep. The target audit preserves that failure and records the final
physical result separately. Solver success alone is never counted as successful
actual targeting; arbitrary targets and loaded-host deadline failures remain.

## Specified target correction

Magenta cross/sphere marks the specified target in the native overview. Cyan
sphere marks the interception point only after a command becomes effective;
the latest eligible point freezes with the committed stroke. Neither marker is
inserted into sensor RGB. Green is predicted outgoing flight; yellow is actual
world flight. The solver receives only the camera-derived predicted intercept
and the original requested target, never world rollout feedback.

The audit separately reports solver status, predictor target error, actual
position/error at **scheduled hit deadline + requested post-hit duration**, and
physical_target_met. This fixed scoring time is not moved to the closest pass
or actual impact. Misses and deadline failures remain in the report. The world
retains table and net, while the accepted flight solver is collision-free: net/
table collisions and contact/estimation mismatch can make physical error larger
than predicted. This correction wires the requested pipeline; it is not a claim
of guaranteed target accuracy or experimentally validated racket physics.
