# Camera-only two-sided rally demo

Start `docker compose up --build` and open
http://localhost:8776/lab/rally/. Both peers watch continuously. Recording lasts
2–30 seconds (default six); the command budget is 1–24 (default eight).
The initial ball uses the existing receive-gallery launch and is never reset.
Pause, scrub, replay and speed controls display recorded native frames.

## Controller boundary

Two identical private return controllers receive only their own rendered RGB,
calibration and capture timestamps. A short asynchronous multi-camera bearing
window estimates signed motion. Repeated approaching observations start a
private flight segment; camera-observed outgoing motion rearms recognition.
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

Run the clock regression with `node tools/validation/verify_rally_playback_clock.cjs`.
The strict browser gate `tools/validation/verify_rally_demo.cjs` requires at least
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
DEMO_URL=http://127.0.0.1:18785 node tools/validation/verify_rally_recorded_playback.cjs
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
