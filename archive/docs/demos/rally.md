# Camera-only two-sided rally demo

The default `docker compose up --build` now provides the [current project demo](minimal-rally.md) at http://localhost:8776, with a generate button, viewport, Play/Pause button and time slider.

For the full viewer described below, use the [explicit deprecated lab launcher](lab.md#running-the-retained-application) and open http://localhost:8776/lab/rally/. Both peers watch continuously. Recording lasts
2–30 seconds (default six); the command budget is 1–24 (default eight).
The initial ball uses the existing receive-gallery launch and is never reset.
Pause, scrub, replay and speed controls display recorded native frames.

## Controller boundary

Two identical private return controllers receive only their own rendered RGB,
calibration and capture timestamps. A short asynchronous multi-camera bearing
window estimates signed motion. Repeated approaching observations start a
private flight segment; camera-observed outgoing motion rearms recognition.
After committing a swing, a controller also ignores any apparent incoming ball seen
before its own planned shot is due to land, because the ball cannot return sooner. The
landing time comes from its own plan, never from the simulated ball.
Missing frames cannot confirm repeated old evidence. Calibrated RGB cameras
use pixel-derived angular precision to reject uncertain fitted velocity signs;
ideal observer-only synthetic bearings can specify their precision explicitly.
No opponent command, hit time, contact event, score or ball state starts or
stops a receive cycle. Recognizing approach does not require a net crossing or
a confirmed bounce. Legal reception remains a separate prediction.

Each segment uses the existing RGB bearing detector, table-hit estimator,
predicted rebound and sparse correction, spatial edge interception, direct
contact return solver and prediction-only stroke. Targets vary on the opposite
tabletop. World physics, net, aerodynamics and frozen contact calibration remain
unchanged. Truth is scored only after control execution; it never selects a
successful retry. The post-run recording tail includes the last outgoing contact.

## Scheduling and timing

Each peer has independently busy detection, estimation and planning logical
lanes. Every acquired image delivers and processes, including after commitment.
Keep original capture times and chronological completed observation history.
Each solver finishes its immutable snapshot, then takes the newest accumulated
pending snapshot; only solver requests coalesce. A new segment bootstraps from
completed own-camera history with camera-derived local time. Committed segments
exclude later captures while continuous perception retains them.

Callback wall durations and configured delivery/command delays consume modeled
time. Late commands cannot execute retrospectively. The recording clock and
command budget bound the demo without activating the opposite peer. These are
modeled concurrent lanes, **not measured six-process throughput or IPC timing**.
The single-return process demo is unchanged. Clean RGB only; experimental modes
and shared manual-target overrides are disabled and recorded in provenance.

## Persistent racket motion (2026-12-19)

The rally now keeps both rackets present from the first frame through the final
recording tail. They begin at fixed off-table ready poses; neither initial pose
uses incoming ball truth. Ball-racket contact pairs stay active during ready,
preparation, strike, braking and recovery. There is no arm model.

When the existing camera-only controller commits a hit, the motion planner starts
from the current commanded position, velocity, acceleration, orientation, angular
velocity and angular acceleration. It connects to the predicted contact-time
racket centre, matching the solved surface velocity and zero acceleration.
The centre is aware_point - (RADIUS + .008)*normal. The deadline and target remain
the existing controller's prediction; no world trial, contact notification or
truth-dependent repositioning is used.

Translation uses quintic Hermite polynomials. Orientation uses a local SO(3)
rotation-vector quintic with the left Jacobian and its derivative to match
world-frame angular velocity and acceleration. At the planned contact the
orientation has zero angular velocity and acceleration, preserving the existing
translating-surface contact model. MuJoCo free-joint angular velocity is converted
to body-local coordinates. Tests compare it with native world-frame body velocity.

The constant-velocity strike segment begins before nominal contact by the smaller
of 15 ms or one quarter of the available command-to-hit time, and continues for
35 ms after nominal contact. This preserves the solved surface velocity across
a contact window rather than at just one instant. The preparation segment ends
at the corresponding earlier position on that same straight strike path. A
180 ms quintic brakes to rest, followed by a 450 ms quintic recovery to ready.
All segment joins are C2 in position/orientation motion. A new command replaces
future motion from the current state, including when preparation or recovery is
already underway. Post-contact segments are scheduled by the predicted deadline,
not by observed contact. Actual incidental contacts remain in physical results.

This is unbounded prescribed kinematics with native ball contact, not actuator
simulation or collision-free planning. Existing collision exclusions for the
racket versus table/net/other racket remain unchanged; ball-racket and existing
ball-environment contacts remain active. No arm, torque, speed/acceleration limits,
obstacle avoidance or trajectory feasibility guarantee is added. In particular,
the existing roughly 40 ms pre-hit commitment can produce extreme preparation
speeds. Per-command sampled peak speed/acceleration/angular speed and per-frame
racket motion state are exported under racket_motion and samples[].rackets.
Peak diagnostics sample each segment; they are not certified extrema.

Scope: this change applies to **/lab/rally/**. The single-return viewer retains
its older short-strike execution; the ten-arm kinematic gallery is unchanged.
Camera acquisition, recognition, immutable-snapshot solve scheduling, ball/world
parameters, net geometry and frozen contact calibration are unchanged.

## Early preparation from solver updates

Before final commitment, every completed solution becomes a preparation candidate
only after its command/reaction delay. The existing receive selector applies the
same side, predicted-bounce validity, interception lifetime, evidence matching and
invalidation rules; preparation does not require camera bounce confirmation.
It can return an eligible pending plan before the 40 ms commit cutoff without
committing it. Solver snapshot/finish-then-latest scheduling is unchanged.

A separate preparation-command channel moves the persistent racket toward a rest
pose behind the beginning of the planned strike. For the nominal 40 ms final
buffer and 10 ms contact lead, the staging centre is the planned contact centre
minus 0.025 seconds times the solved surface velocity. This matches the travel
of a nominal rest-to-strike acceleration segment plus its contact lead. It is a
geometric staging heuristic, not a collision-free placement guarantee.

Each preposition uses the current full pose/motion state, a C2 transition lasting
at most 180 ms and ending no later than commitment, then holds at rest if early.
New effective eligible solution IDs smoothly retarget this motion; duplicate
notifications do not restart it. Updates leaving 10 ms or less before cutoff do
not start a new preposition. At commitment the existing selector freezes the
hit, and the final stroke starts from the current staged or still-moving state.

Invalidating evidence, expiration without commitment or camera-only segment
closure cancels preparation via a 250 ms C2 return to ready. Camera-triggered
cancellation includes command/reaction delay. Cancellation tokens identify the
specific segment and prepared update; delayed old cancellations cannot interrupt
new preparation or a committed strike. Preparation commands do not spend the
recording hit budget, start opponent cycles or read world/ball/contact truth.

Accepted and rejected preparation commands are exported under execution;
racket_motion.preparations records movement diagnostics. Both ball-racket contact
pairs remain active throughout preposition/wait and cancellation, so incidental
physical contacts are not hidden. No arm mechanics, motor limits, obstacle
avoidance or guaranteed speed/acceleration bounds are added. The single-return
viewer remains outside this change's scope.

## TX60 arms

Stäubli TX60 arms follow both rackets during the rally and appear in the controllers'
camera pictures, where they can hide the ball. Reach, singularity and joint range/speed
warnings are shown in playback without changing ball physics or swings. There are no
collision checks or actuator dynamics. See [TX60 arms in the rally demo](rally-arms.md).

## Evaluation and acceptance

Legal receives, alternating physical hits, first outgoing opponent-table landings,
actual target error, activation overlap and penetration are separate scores.
An aim on the table does not establish a legal return or the requested 50 mm
accuracy. A miss does not terminate camera acquisition. Rendering/playback
completion is separate from sustained physical rally acceptance.

Tests cover independent mirrored peers, capture retention, modeled lane timing,
camera-only activation, truth-access rejection, recording bounds and playback.
Native rendering uses TEST_NATIVE_RENDER=1 and MUJOCO_GL=osmesa. The development
host uses an unprivileged libosmesa6 package staged under ignored reports for
individual test processes; installed system configuration was not changed.
Docker execution remains unverified.

Run the clock regression with `node tools/validation/browser/verify_rally_playback_clock.cjs`.
The strict browser gate `tools/validation/browser/verify_rally_demo.cjs` requires at least
four alternating hits, four legal receives, three opponent-table landings and
full progression through the final outcome. Do not weaken it for a missed shot.

## Historical external-handoff prototype (superseded)

Earlier published results used commanded finite windows and do not validate
camera-only autonomy. One native run produced three hits and two table returns,
with 119.6/126.1 mm landing errors, then missed long. Another timing-dependent
browser run produced eight hits. After correcting playback truncation, the
strict default-run gate failed with three hits and two returns; playback-only
verification of that unchanged recording passed through the final floor contact.
Sustained reproducible rally behavior and 50 mm target accuracy remain unresolved.

For playback-only diagnosis of an existing unchanged recording, run

```sh
DEMO_URL=http://127.0.0.1:18785 node tools/validation/browser/verify_rally_recorded_playback.cjs
```

Set `RALLY_RUN_ID` if the server contains multiple rally recordings and
`PLAYWRIGHT_MODULE` when Playwright is not on the default module path. This
checker intercepts generation and reuses the recorded batch and native frames;
it cannot establish physical multi-round success.

## Autonomous validation (2026-12-18)

The final default six-second browser-generated recording (seed 20261207, case 0)
produced **three alternating legal physical hits and two opponent-table returns**,
then a long return hit the floor. Five incoming segments were recognized and
three commands executed. Both sides processed all 319/320 acquired frames.
Landing errors were **123.1 mm and 142.7 mm**, neither within 50 mm. Activation
overlaps were zero; maximum racket penetration was 0.635/0.578 mm. Generation
used measured callback costs and took about 232 seconds on this host.

The unchanged strict multiple-round browser gate **failed**, requiring at least
four alternating hits. This recording establishes camera-only alternating
returns, not sustained rally reliability or target-accuracy acceptance. Initial
integration also exposed repeated recognition of ambiguous post-miss camera
fits; freshness and calibrated velocity-sign uncertainty guards were added and
covered by regression tests. Recognition still does not establish legal reception.

Focused regression: 33 passed, two native opt-in skips. The actual page-script
stall/replay clock regression passed. The installed wheel includes byte-matched
autonomous modules and UI assets; canonical imports and Lab CLI were checked.

Playback-only verification reused that unchanged recording: **330 distinct
displayed frames out of 361**, all hit/outcome neighborhoods, pause/scrub/replay,
and the exact 6.000-second final frame passed with no page errors. The final
screenshot was inspected. This does not change the failed physical rally gate.

The broader suite reported 1,197 passed, 24 skipped, one expected failure and
three failures. Its cutoff test loaded the earlier implementation while that
boundary fix was in progress; the final focused rerun passes it. The other two
failures were reproduced unchanged on published HEAD 6cfbe4f: the historical
three-way direct-frame comparison forwards an unsupported callback keyword,
and the rail-loop UI test expects an outdated contiguous field sequence. Those
unrelated tests and implementation files were not changed to manufacture a pass.

## Persistent-motion verification before early preparation (2026-12-19)

Final focused regression: **54 passed, 3 skipped** (native opt-ins). This includes
quintic endpoint/derivative tests, SO(3) angular derivative checks, C2 segment
joins and moving-state replans, native free-joint angular-frame verification,
persistent idle-racket physical ball contact, and camera-only/routing regressions.
The playback clock/stall regression passed. Final wheel build passed five exact
module/asset byte checks plus installed-wheel imports, contact-window pose,
canonical page and two-racket world checks outside the source checkout. Full
repository regression and Docker execution were not rerun for this change.

An initial native recording (5150ea2d3d954d53a72b05f399ef3d3a) had one legal hit
and no opponent-table return. Physical contact was 2.727 ms before the nominal
instant, while approach velocity differed from the solved velocity by 2.265 m/s.
The implementation was corrected to provide the constant-velocity contact window
described above. This is a general trajectory correction; no per-shot world
parameter fitting, ball-state feedback or case-selection retry was added. The
initial recording and all 361 native frames remain under ignored reports.
Its original browser generation check timed out at 300 seconds; the server
completed the same run in 381.9 seconds. Playback of that recording passed.

The final default recording **566ec2d0e8314b5c945bfb15b7672e15** (seed 20261207,
case 0, six seconds) produced **one legal hit and one opponent-table return**.
The opponent recognized another incoming segment but issued no hit command.
Actual landing error was **120.8 mm**, so the 50 mm target was not met. The
unchanged physical rally count criteria (at least four legal alternating hits
and three opponent-table returns) remain **unmet**. Callback timings and plans
vary between runs; these recordings are not a controlled performance comparison.

Final native contact occurred 1.682 ms after nominal contact, inside the
constant-velocity window. Recorded strike samples match the solved velocity.
Activation overlap was zero and maximum racket penetration was 0.433 mm.
Both rackets' recorded states were finite, unit-quaternion poses agreed with
native qpos, and neither disappeared. All five motion phases were observed on
the hitting side; the opposite racket remained ready. Both ended at ready.

Generation completed once in 334.5 seconds with a longer HTTP recording deadline;
it was not regenerated for playback. Playback-only browser acceptance passed:
**193 distinct displayed frames out of 361**, pause/scrub/replay, the hit and
outgoing landing neighborhoods, exact 6.000-second endpoint, and no page errors.
Native screenshots and start/strike/recovery frames were visually inspected.
The existing full physical acceptance verifier was not weakened.

The current 40 ms command-to-hit interval remains a major practical limitation:
only 30 ms remains for preparation after reserving the 10 ms contact lead-in.
Sampled peaks in this final command were **43.9 m/s**, **4,481 m/s²**, and
**22.7 rad/s**. Smoothness does not establish realistic speed or actuator feasibility.
This was the baseline before the early preparation change below. Bounded late correction remains future work.

Local evidence is under reports/persistent-racket/: final-recorded.json,
tests-final.log, playback-final.log, final-frames/ and wheel-final/. The GIF
rally.gif tiles no geometry: it directly encodes all 361 recorded native frames
at 480 x 300 (8,218,044 bytes). It illustrates this single-return recording,
not a successful sustained rally. The preview service may remain running;
requesting-viewer reachability is separate from worker-browser verification.

## Early-preparation verification (2026-12-19)

Final focused regression: **71 passed, 2 skipped** (native opt-ins), including
C2 staging/retarget/cancellation, effective-solution validity and deduplication,
unchanged final cutoff, delayed camera cancellation, stale cancellation rejection,
late-update token preservation, independent peers, frame retention and Lab routes.
The actual page-script clock/stall/replay check passed. The installed wheel passed
eight exact module/asset comparisons and out-of-checkout early-stage/wait,
canonical-page, peer-import and two-racket-world checks. Full repository tests
and Docker execution were not rerun.

The single default native recording **feb57588ab104050bc5394f7c47754d1** (seed
20261207, case 0, six seconds) took 363.3 seconds to generate. It executed **10
preposition/retarget commands and 3 cancellations**, all from the same side's
effective eligible camera solutions. The first movement began at 0.294580 s,
**517.1 ms before** its final commitment at 0.811668 s. The other side began at
1.159792 s and committed at 1.450999 s. No preparation command was rejected or
executed after its segment's final commitment. Both sides kept retargeting up to
commitment, so this recording contains no sampled waiting interval; rest/wait
when there is enough uninterrupted time is established by the focused tests.

All 361 samples contain both rackets, finite motion states, unit quaternions and
pose agreement with native qpos. Actual preposition, cancellation, final approach,
strike, braking and recovery phases were observed. Final-motion diagnostic peaks
were **3.79 m/s, 135.6 m/s² and 1.48 rad/s**; early-preposition diagnostics reached
**9.53 m/s and 182.8 m/s²**. These are sampled trajectory diagnostics, not certified
bounds or hardware feasibility. Some planned prepositions were interrupted before
their reported full-segment peak. The earlier 43.9 m/s final-motion result used
different measured callback timings and solutions, so this is descriptive evidence,
not a controlled solver/performance comparison.

Physical result: **two legal receives, one opponent-table return**, with **57.5 mm**
error on that return. The second contact occurred **26.77 ms before** nominal hit,
during final approach and before its constant-velocity strike window; its return
hit the net. The first contact was 2.98 ms before nominal, inside its strike window.
Keeping contact active exposes these early-contact failures. Activation overlaps
were zero; maximum racket penetration was 0.420/0.388 mm. Sustained rally and
50 mm actual-return accuracy remain unmet. No world/contact model was tuned and
the strict physical acceptance criteria were not changed.

Playback-only verification reused this exact recording: **303 distinct displayed
frames out of 361**, pause/scrub/replay, both hit/outcome neighborhoods, the exact
6.000-second endpoint and no page errors passed. The server was started before
the final guard that ignores preparations with 10 ms or less before cutoff. An
exported audit independently reselected every preparation from recorded camera
updates and verified all passed that guard, with no preparation rejections; the
guard does not change this recording's executed motion. Final tests and wheel
checks include the guard.

Ignored local evidence is under reports/early-preparation/: recorded.json,
audit.json, tests-final.log, playback.log, wheel/, all 361 native PNGs in frames/
and rally.gif. The GIF directly encodes those native frames at 480 x 300 with
centisecond-rounded recorded timing, retaining identical frames. Preview service
and worker playback verification do not establish requesting-viewer reachability.

## Camera-calibrated table bounce (2026-12-25)

Replaying recorded failures showed one shared cause. Before the cameras could see
a bounce, the controller forecast it with a rigid model that removed too much
forward speed: about **0.6 m/s** too slow across 73 recorded bounces. The ball
arrived before the planned hit, the first post-bounce frames contradicted the
plan, the swing was cancelled, and the ball struck the retreating racket.

The receive forecast now uses the existing partial-slip contact law with one
frozen table calibration, `data/models/calibrated-table-bounce.json`. The
calibration uses only what a real robot has: camera poses, table geometry and
timestamped ball bearings. The production `TableHitDetector` finds each bounce and
fits the flight on both sides. It found 23 usable bounces in 16 rallies (seeds
31000+case, cases 0-15). No simulator state or contact time is an input. The
simulated world, net and racket calibration are unchanged, and nothing is refitted
during a rally. To reproduce it:

```sh
python -m ping_pong_sim.experiments.contact.calibrate_table_bounce tests/fixtures/table_bounce_camera_recordings.json reports/table-bounce.json
```

Scored afterwards against simulator records, detected bounce times were off by
0.27 ms at the median (2.4 ms at worst). A fit to the even rallies cut median
bounce-velocity error on the odd ones from **0.67 to 0.03 m/s**. Restitution and
slip removal are stable between fits; friction is only weakly identified (0.14
from all bounces, 0.8 from the even half), because few bounces reach that limit.

Paired two-second rallies, seeds 52000+case, cases 0, 3, ..., 21 (not used for
calibration), with fixed modeled compute costs:

| Compute cost | Version | Good returns / racket contacts | Median landing error |
| --- | --- | --- | --- |
| Typical (4.3 / 18.9 / 58.9 ms) | before | 17 / 17 | 85 mm |
| Typical | after | **20 / 20** | **29 mm** |
| Double | before | 10 / 10, and two rallies with no contact | 96.5 mm |
| Double | after | **19 / 19** | **15 mm** |

Costs are per detection, estimation and planning step. A good return first
touches the opponent's table, allowing a net-tape touch on the way. The
difference between 29 and 15 mm reflects the small sample, not a benefit of
slower computation.

An earlier fit, nearly identical but split using simulator bounce times, was run
on eight rallies chosen because they previously failed or touched the net. Over
2.5 seconds with measured compute costs they gave 25 good returns from 26 contacts.
In the remaining one (case 7, third ball) the racket was struck without a
committed swing.

Limits: these are short simulated rallies with an idealized racket and clean
images. The law describes the simulated table, so real hardware needs its own
calibration. Net clearance is still not planned. One recorded low, fast ball
passed through the simulated net; that world defect is not changed here.
