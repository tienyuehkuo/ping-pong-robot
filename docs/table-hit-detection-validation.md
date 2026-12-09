# Prediction-led table-hit detection validation

Scope: one camera-associated ball and one table impact, calibrated poses/clocks, clean early observable flight. Not a full rally state machine or certification of the one-own-half-bounce rule.

## Method

The accepted aerodynamic bearing estimator predicts a descending center crossing at tabletop height plus ball radius. Captures within ±35 ms of that predicted event are quarantined. Later captures receive a separate free-flight fit. A rising, in-bounds post-flight back-projection must agree with the predicted impact within 35 ms and 80 mm. Prediction alone cannot confirm an impact.

Rows are classified by corrected capture timestamp; arrival order cannot move delayed old captures into the post-flight fit or mutate a frozen pre-flight estimate. Observations proposed for an updated pre-flight fit are first gated against the trusted previous estimate (6 mrad). Accepted fit RMS must not exceed 4 mrad. Bounds are engineering settings, not calibrated probabilities.

## Fresh installed-wheel regression

2026-12-08: 101 passed in 231.50 s, including native rendering. The selected suite matches docker/Dockerfile.closed-loop; Docker itself was not available/executed here.

Coverage includes prediction-not-confirmation, quarantine, distinct post-fit and byte-unchanged frozen pre-fit, uninterrupted-flight rejection, off-table rejection, post-view occlusion, delayed old captures with clock offsets, bad-frame protection, and causal invalidation of earlier plans.

## Independent native camera evidence

The test receives only rendered RGB-derived bearing rows and calibrated observers. Native contact records are used afterward for test scoring, not supplied to the detector. Two 60 Hz cameras have 7 ms phase and 23 ms clock offset; 31 detections per camera.

A separately declared test-only elastic table contact produces a rebound:
- Native contact onset: 0.261300 s.
- Camera-predicted impact: 0.261341 s.
- Camera-confirmed impact: 0.261956 s.
- Confirmed XY: (0.600881, 0.025789) m.
- Native contact XY: (0.600993, 0.025285) m.
- Confirmation time error: approximately 0.66 ms; XY error approximately 0.52 mm in this fixture.
- Frozen pre-fit retained 28 rows, all before the quarantine window; separate post-fit retained 26.

The unchanged production scene instead settles on contact; the detector must withhold confirmation there. No production table materials were changed to manufacture a successful bounce. These fixtures do not establish real-camera accuracy or real-table restitution.

## Browser verification

Installed-wheel HTTP server + Chromium validator passed all 23 checks with no page errors. Checks include causal table-hit decisions, detection text following pause/scrub, processing timeline synchronization, target edits, physical target tolerance, outgoing RGB evidence, JSON export, and late-command rejection. The full-page viewer screenshot was inspected. This is automated local-browser verification, not proof of rendering on Joseph’s Mac.

## Demo limitation

The existing demo captures only the early incoming interval. Its launch, cameras, materials, and hit deadline remain unchanged. Consequently it may show a predicted event without post-bounce evidence. The interface/export must not label that a confirmed table hit or claim a legal return. Detection decisions appear only after their measured processing completes and follow animation pause/scrub.

## Production table-contact profile

RGB-scene bounce validation now steps the same explicit ball/table pair used by
that production scene; it no longer injects a test-only elastic pair. The
profile identifier `mujoco-direct-acceleration-v1` is centralized in
`ping_pong_sim.ball_physics.CONTACT_PROFILE` and used by the RGB scene. The
playground uses the same shared solver coefficients through its existing
constants; the random-launch viewer no longer silently overwrites them. Its
4 kHz timestep remains a lower-fidelity rendering/playback setting, so contact
outcomes can differ numerically from the 64 kHz profile. This provisional
MuJoCo contact law is not experimentally validated and is not a material
calibration. Flight prediction still models table impact analytically; it is
not asserted to match MuJoCo's finite-step compliant contact at impact.
