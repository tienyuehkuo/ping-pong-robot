# Prediction-led table-hit detection validation

Scope: one camera-associated ball and one table impact, calibrated poses/clocks, clean early observable flight. Not a full rally state machine or certification of the one-own-half-bounce rule.

## Method

The accepted aerodynamic bearing estimator predicts a descending center crossing at tabletop height plus ball radius. Captures within ±35 ms of that predicted event are quarantined. Later captures receive a separate free-flight fit. A rising, in-bounds post-flight back-projection must agree with the predicted impact within 35 ms and 80 mm. Prediction alone cannot confirm an impact.

Rows are classified by corrected capture timestamp; arrival order cannot move delayed old captures into the post-flight fit or mutate a frozen pre-flight estimate. Observations proposed for an updated pre-flight fit are first gated against the trusted previous estimate (6 mrad). Accepted fit RMS must not exceed 4 mrad. Bounds are engineering settings, not calibrated probabilities.

## Fresh installed-wheel regression

2026-12-08: 101 passed in 231.50 s, including native rendering. The selected suite matches docker/Dockerfile.closed-loop; Docker itself was not available/executed here.

Coverage includes prediction-not-confirmation, quarantine, distinct post-fit and byte-unchanged frozen pre-fit, uninterrupted-flight rejection, off-table rejection, post-view occlusion, delayed old captures with clock offsets, bad-frame protection, and causal invalidation of earlier plans.

## Historical native camera evidence (2026-12-08; superseded)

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

The existing demo captures only the early incoming interval. Its launch, cameras and hit deadline remain unchanged; the table-contact correction below supersedes the original default material behavior. Consequently it may show a predicted event without post-bounce evidence. The interface/export must not label that a confirmed table hit or claim a legal return. Detection decisions appear only after their measured processing completes and follow animation pause/scrub.

## Production table-contact correction (2026-12-09)

The shared immutable `world_profile.WORLD_PROFILE` (`table-world-v1`) now
defines the ball/table pair and contact-resolution timestep. RGB, physical-return,
playground and legacy random-launch paths share the contact coefficients; the
random launcher no longer overrides either contact parameters or timestep.
Historical playground geometry uses a translated table-height coordinate frame;
the integrated application uses table-surface z=0 throughout its production modes.

Fresh source-checkout native GL/Mesa regression: **9 passed in 22.70 s**.
The rendered-camera test now uses the actual production pair, no test-only
elastic material. Native onset: **0.261250 s**; camera prediction: **0.261441 s**;
camera confirmation: **0.261613 s**, about **0.36 ms** after native onset.
Both cameras accepted 31 detections; frozen pre-fit retained 28 rows and
post-fit 26. These are fixture measurements, not general accuracy claims.

An additional **11 production contact/profile tests passed in 65.73 s**:
vertical drop, oblique no-spin, topspin/backspin, energy non-increase,
full/half-step velocity and restitution agreement, and profile drift checks
across production scene constructors. The profile is a provisional numerical
model, not real-table calibration. The table-contact experiment exports the
independently measured rebound and the analytical approximation discrepancy;
it never adjusts world coefficients to match the controller.

Actual Docker execution remains unverified on this host. The main return
sequence still has a short incoming capture window and is not a legal-rally
state machine.
