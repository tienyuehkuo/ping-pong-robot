# Simple two-sided rally prototype

Start the canonical app with docker compose up --build and open
http://localhost:8776/lab/rally/ (or select **Rally demo** in the navigation).
Use seed/case and a maximum of 1–24 receives; the default cap is eight. The
initial launch is the existing v2 receive-gallery launch, not a modeled serve.
Replay, pause, scrub and speed controls share one native world view. Recorded
runs export through the Lab tools.

## Reuse and physical independence

Each side uses the same controller callback factory, RGB bearing detector,
table-hit estimator, predicted rebound / sparse correction policy, spatial edge
interception, accepted direct-contact return solver and prediction-only stroke.
Only receiving-side sign and mirrored camera calibrations differ. Each peer owns
private flight-segment state and history. No estimate, incoming state, outgoing
velocity or future path is transferred between peers. Targets vary on the
opponent tabletop using the existing deterministic gallery.

One MuJoCo model contains two identical finite rackets and one ball. The ball
is initialized once; all subsequent motion/collisions use the canonical contact
timestep/profile. Table, net, aerodynamics and frozen racket calibration remain
unchanged. Playback assignments reconstruct recorded poses only, after execution.

## Causal finite-window scheduling

The existing finish-then-latest scheduler accepts a live capture provider in
modeled timing mode. Each capture event steps the shared world to its timestamp
and renders actual RGB pixels before delivery. No no-racket future is precomputed.
Completed controller work closes acquisition at commitment and installs the same
solved racket stroke. Earlier acquired frames retain timestamps and drain;
newer captures are not acquired. Contact truth never chooses/moves a racket.

The prototype alternates finite receive windows: maximum 750 ms acquisition and
1.2 s local planning horizon. The next peer starts a fresh flight segment at the
previous *commanded* deadline +60 ms, not from detected world contact/velocity.
Racket follow-through/hiding after that interval is prescribed. A peer still
draining its previous segment waits before starting another owner; the physical
world continues during that wait. This is not simultaneous indefinite sensing
by six persistent worker processes.

Costs are measured callback wall durations applied to modeled concurrent lanes;
rendering/world stepping are excluded. This preserves snapshot/coalescing policy
but is **not measured process-isolated throughput, IPC or contention acceptance**.
The default single-return process demo is unchanged. Clean RGB only; experimental
modes and manual/shared target overrides are not applied. Provenance records these
deviations.

## Outcomes

Missing/invalid strokes, net/environment contacts, wrong receive bounces and
repeated contacts end a rally. Legal receives and actual outgoing landings are
reported separately. An opponent-table return requires the first outgoing
environment contact to be on the top of the opposite half inside its bounds;
landing XY error and requested 50 mm tolerance are independent scores. Activation
overlap and maximum penetration are included. A tabletop aim is not proof of a
legal return. Existing estimation/contact errors may end the first attempt.
No retries, state substitution or per-shot tuning manufacture exchanges.

## Verification

Tests cover live capture/cutoff ordering, delayed earlier-frame drainage,
mirrored independent peers, continuous world data, evaluator failures, landing
scores, routing and provenance. Native RGB / alternating-contact acceptance
requires a host with OSMesa/EGL. The development host initially lacked it; an
unprivileged libosmesa6 package was staged under ignored reports for native test
processes only, without changing installed system packages. Native outcome and
browser acceptance results must be reported separately from unit checks. Docker
execution remains unverified.

### Observed native result (2026-12-18)

Seed 20261207, case 0, four-receive cap: **three alternating physical
racket contacts**, two opponent-table landings, then the third outgoing return
went long and hit the floor. Four receives were attempted. The two in-table
landing errors were 119.6 mm and 126.1 mm; neither met the requested 50 mm
tolerance. Observed post-contact X velocities alternated approximately
−5.66, +7.72, −8.12 m/s. All three activation overlaps were zero; maximum
racket penetration was 0.641 mm and 0.574 mm for the two rackets.

The focused regression suite passed 70 tests with three opt-in skips. A final
run of all seven rally tests, including real native RGB recording, passed.
Native tests use measured costs, so exact rally length can vary with host load.
This result establishes a short exchange; sustained rally and 50 mm targeting
remain unresolved.

The standalone strict browser verifier subsequently **passed** with the same
seed/case and the default eight-receive cap: eight alternating physical hits,
eight legal receives, seven observed opponent-table landings, stopping at the
turn limit. It checked zero activation overlap, sub-millimetre racket
penetration, causal capture bounds, continuous distinct-frame progression,
pause and scrub, with no page errors (291 frames). Generation took about
149 seconds. This is a separate measured-timing run; its longer exchange does
not replace the earlier four-cap run or establish seed-only reproducibility.
That initial version used a fixed 300 ms tail and could truncate the final
outgoing landing. The correction records through the last shot’s first
environment contact plus 250 ms (bounded by a two-second outcome wait), includes
the exact final native frame, and resets/caps the playback clock across
generation, replay, resume and browser stalls. These recording-only changes do
not change controller commands or improve a physically missed shot. The revised
browser gate requires four alternating contacts, three table returns, and
visible progression around every contact/landing through the final frame. The first managed-browser generation request was aborted; standalone
Playwright acceptance completed successfully against the same healthy server.

### Playback correction validation

The stricter multiple-round gate failed on the corrected default seeded run:
three legal hits, two opponent-table returns, then the third shot went long.
The final floor contact was recorded at 2.802 s rather than truncating its
flight. The third committed plan had zero post-bounce observations and
estimated incoming X velocity 3.85 m/s; recorded impact X velocity was 4.51 m/s.
This is an unresolved prediction/return-accuracy limitation. Playback completion
and physical multi-round reliability are separate acceptance conditions.
A playback-only browser check reused this unchanged native recording and passed:
200 distinct displayed frames out of 205, visible progression near every hit
and environment contact, exact final frame reached, and no page errors.
It did not regenerate, filter or substitute a successful physical rally.

The recording/route suite passed 23 tests with two opt-in skips. A separate
final run of all nine rally tests with native RGB enabled passed in 60.36 s. The actual
page-script clock regression (including a 60-second browser stall and replay
reset) passes with `node tools/validation/verify_rally_playback_clock.cjs`.

Native rendering tests require TEST_NATIVE_RENDER=1 and MUJOCO_GL=osmesa.
The optional browser verifier is tools/validation/verify_rally_demo.cjs. It
requires at least two alternating physical racket contacts and fails if the
seeded controller cannot sustain that rally. A first-shot miss must not pass
rally acceptance. Set DEMO_URL to the app's base URL, and optionally RALLY_CASE.
