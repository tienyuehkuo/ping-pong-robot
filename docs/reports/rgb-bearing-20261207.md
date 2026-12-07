# RGB bearing foundation — 2026-12-07

## Scope and independence

Actual native MuJoCo RGB pixels -> color/shape components -> calibrated optical
ray -> unchanged asynchronous multi-view aerodynamic solver. No depth,
segmentation IDs, projected truth centers, state hints or solver predictions enter
the detector. Static camera calibration is supplied; world truth is used only
for image generation and scoring after observations are returned.

This is a simple free-flight scene, not table/racket/player footage, a physical
camera validation or a real-time control demonstration. It is a perception
foundation, **not production-ready ball tracking**. The solver accepted in PR #24
is preserved byte-for-byte by this change.

## Protocol

- Independent seeds 20261207 and 20261208, 12 launches each; no detector retuning
  between seeds. Launch distribution is the existing multiview comparison's
  launch function, not selected successful examples.
- Two 640x480 RGB cameras, 1.2 m baseline, 30 Hz each; 7 ms asynchronous phase,
  +/-0.5 ms timestamp jitter, 10% scheduled frame loss, known 23 ms clock offset.
- 300 ms scheduled observation window; evaluate predicted position at 450 ms.
  Forecast is 150 ms beyond that window, potentially farther beyond the final
  retained detection. No impact is modeled in this free-flight scene.
- 201 and 188 native base frames respectively; seven paired image conditions
  reuse those base images: **389 native views and 2,723 processed variants**,
  not 2,723 independent camera captures. 168 launch/condition outcomes total.
- Explicit fixed angular noise scale .0015 rad and spin prior 100 rad/s; neither
  is inferred detector confidence. RGB noise is sigma 8/255; blur is Gaussian
  radius 2 pixels, not physical exposure or motion blur. Other stresses are a
  fixed central image occluder, extra compact orange patch, black frame, and
  orange patch alone with no ball image.

## Outcomes

Counts below are seed 20261207 / seed 20261208. Position errors are evaluated
only when a target is present and a fit is returned; failures remain in the
launch denominators. No-ball inputs have false-positive counts instead of
meaningless errors against an invisible trajectory.

| Condition | Detected frames | Returned fits / 12 | Within 10 cm / 12 | Forecast median / maximum, cm |
|---|---:|---:|---:|---:|
| Clean | 201/201; 188/188 | 12; 12 | 12; 12 | 0.74 / 2.00; 1.09 / 2.04 |
| RGB noise | 201/201; 188/188 | 12; 12 | 12; 12 | 0.75 / 1.91; 1.14 / 2.15 |
| Gaussian blur | 195/201; 182/188 | 12; 12 | 12; 12 | 0.68 / 2.38; 1.16 / 2.06 |
| Fixed occluder | 39/201; 79/188 | 2; 7 | 2; 7 | 0.49 / 0.79; 2.12 / 8.14 |
| Ball + orange distractor | 0/201; 0/188 | 0; 0 | 0; 0 | Not available: all ambiguous |
| Black frame | 0/201; 0/188 | 0; 0 | Not applicable | All missing |
| Orange distractor alone | 201/201; 188/188 false positives | 12; 12 bogus fits | Not applicable | No ball: no forecast score |

Clean centroid median/p95/max errors: 0.141/0.322/0.412 pixels and
0.148/0.296/0.427 pixels. Clean angular p95 errors: 0.689 and 0.633 mrad.
These errors are conditional on accepted detections, not full detector accuracy.

All clean/noise/blur fits report **weak_spin**, not ok. Occlusion returns eight
weak_spin and one ill_conditioned fit; 15/24 occluded launches are not fitted.
Even the false distractor-only fits report weak_spin and optimizer convergence:
**neither fit convergence nor this status proves ball identity**. There are no
strictly ok fit statuses in these runs. The code exports optimizer convergence,
strictly ok status counts and the full status histogram separately.

Clean detector+adapter timing median/p95/max: 3.19/4.17/6.13 ms and
3.78/6.04/12.41 ms. Clean fit median/p95/max: 11.11/12.34/12.41 ms and
11.53/25.85/28.06 ms. Processing timing excludes acquisition, rendering,
degradation, downstream solver and planning; fit timing excludes forecast
prediction. Across stresses, one detector call took 63.14 ms and a bogus
clutter fit took 1,104.94 ms. No hard real-time guarantee is supported.

## Verification and artifacts

- 49 focused source tests passed before the final reporting-only metric update.
- **49 tests passed against the final installed wheel outside the checkout**, with
  native rendering enabled, including camera geometry/distortion, invalid inputs,
  RGB-only imports, missing/ambiguous timestamp handling, no-ball false-positive
  characterization, unchanged solver regressions and the existing demo tests.
- Two final native audits executed from that installed wheel, not source imports.
- Independent read-only review found no apparent geometry, clock or truth-leakage
  defect. Its convergence-label issue was addressed with separate metrics.
- Existing Docker recipe and browser interface were not changed or retested;
  this milestone adds a CLI audit and annotated images, not an RGB browser demo.

Compact source-controlled metrics: [JSON](rgb-bearing-summary-20261207.json).
Full local raw records, calibration and per-camera previews:
reports/rgb-bearing-v2-20261207/ and reports/rgb-bearing-v2-20261208/.
[Reproduction and API documentation](../rgb-bearing-pipeline.md).

SHA-256:

| Artifact | SHA-256 |
|---|---|
| Seed 20261207 summary.json | bd96ff9f08bb76e4b0889d9745801490af21ae60755a4612c6f7680e0b4bfeac |
| Seed 20261207 measurements.json | ed90ee622a59d6385baefdcae8e94cd9860da52fd9deda889060e544cc55ea37 |
| Seed 20261208 summary.json | a9e3af9f75034b0ec57c5850b06ecb085db6dc1ca1ab0d6b18cbbfa8780e9a5f |
| Seed 20261208 measurements.json | e583ef08dd4c7ae171b30efc482402bfd0cce20eee62759730f2abe235299df0 |
| Both calibration.json | e9005c5de20491ff54a15dc75f72adfc33d509a41803e99fd3b4cb40838fdde1 |
| Installed wheel | 51a591d042b103035f11e4073112f89dc3cdb39d01e5339fa5eba3ab112e7efc |

## Remaining engineering work

Temporal association and false-positive rejection are essential before deployment.
Then evaluate real recorded footage, calibration and exposure/rolling-shutter
errors, white balls, genuine motion blur and varied backgrounds. Distortion
inversion has a numerical round-trip test; the native images are undistorted.
Unknown clock offset/drift, per-frame confidence calibration, covariance-aware
likelihood and real-time end-to-end throughput remain unimplemented/unvalidated.
