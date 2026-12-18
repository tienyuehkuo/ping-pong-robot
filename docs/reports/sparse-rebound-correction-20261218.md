# Sparse rebound correction and clean stroke approach — 2026-12-18

## Failure being addressed

The second user recording (seed 20261207, case 20, clean RGB detections) exposed three independent defects. A model-only rebound put the intercept about 232 mm behind the no-racket native flight; post-bounce camera measurements were ignored until a full two-camera postfit could be confirmed. The racket was placed with about 6.7 mm initial face penetration, producing a roughly 61 m/s launch and an 8.04 m target miss. The requested-path overlay also mixed the inverse solver's contact-relative launch epoch with absolute incoming time. The previous regression established contact count, not a clean or accurate return.

## Changes

- `correct_sparse_rebound` updates the predicted rebound from every unique asynchronous bearing beyond the detector uncertainty window, including a single observation from one camera. It fits position, velocity and spin with the existing aerodynamic sensitivities and a Gaussian prior: 15/15/5 mm position, 1 m/s velocity, 30 rad/s spin, and 1.5 mrad bearing noise. These are engineering assumptions, not physical calibration or certified confidence. Local prior-conditional posterior standard deviations are exported; weak spin observability remains explicit.
- Each immutable snapshot refits its whole post-window history against the original rebound prediction. A previous posterior is never counted again as an independent prior. Repeated identical observations are deduplicated; conflicting same-camera/same-time bearings and rejected fits are explicit errors/holds. Complete postfits can still supersede this provisional correction.
- Sparse updates feed the existing completed-estimate agreement checks and unchanged accepted return solver. Mandatory camera confirmation remains removed. Finish-then-latest scheduling, cold solves, every delivered image, capture timestamps and measured controller costs are preserved.
- Stroke initialization has an 80 mm normal retraction relative to the solved linear stroke. A cubic normal approach joins its solved pose/velocity and zero extra acceleration at the nominal contact time. Placement, speed and reach remain unconstrained. This is prediction-only clearance, not a guarantee for arbitrary unknown ball errors. Native activation overlap and maximum penetration are evaluator-only diagnostics; there is no world-truth repositioning or ball-state substitution.
- Outgoing overlays are sampled from the solver launch epoch at elapsed times 0..650 ms, starting exactly at the planned contact point. World/table/net/aerodynamics and frozen racket calibration are unchanged.

## Evidence

`tests/fixtures/receive_case20_bearings.json` retains all 35 original recorded detections/capture timestamps and scenario inputs, with no world trajectory or successful contact supplied to control. The reproducible domain audit is:

```bash
python -m ping_pong_sim.experiments.receive_recording_audit recording.json --output results/receive-audit.json
```

It reuses RGB-derived bearings, measures new controller compute, and executes the selected command in independently stepped native physics. It does not rerender RGB or establish process-isolated host throughput.

Latest final-source measured replay (`reports/receive-sparse-final-audit.json`): four sparse post-window bearings, still unconfirmed; commitment at 911.413 ms, nominal hit at 951.413 ms, actual contact at 952.663 ms. One legal receiving-half post-bounce contact, zero activation overlap, maximum penetration 0.374 mm. Requested outgoing velocity approximately [-5.385, 0.509, 1.694] m/s; actual [-5.386, 0.510, 1.649] m/s. Actual target error **54.34 mm**, versus predictor error about 0.0012 mm. **The requested 50 mm tolerance is not met.**

An earlier measured replay with the same correction produced a 59.74 mm error. Another concurrent-load replay selected an old uncorrected 800 ms plan before its correction became available: zero activation overlap, but roughly 10.5 m/s outgoing speed and 1.85 m target error. That timing-sensitive failure is not hidden or counted as a successful return. These changes improve sparse correction and eliminate the recorded initialization impulse; they do not establish reliable target accuracy across host runtimes or camera noise. A direct six-observation correction profile took about 12 ms wall/CPU on this host; full estimation completion in another replay was about 30 ms/update. These are observed samples, not latency bounds.

The deterministic functional regression uses explicitly modeled 10 ms estimation / 40 ms planning costs, separate from measured audit execution. It requires intercept error below 30 mm, no activation overlap, maximum penetration below 1 mm, contact well after activation, negative outgoing X, speed below 10 m/s, requested/actual velocity error below 1 m/s, and target error below a clearly labeled 150 mm engineering regression bound. That bound rejects the original gross failure and does not replace the user's 50 mm target scoring.

Initial existing return tests passed unchanged: 39 passed, 2 skipped. New sparse/trajectory/quality tests: 7 passed in 15.36 s. An initial broader run had 139 passed, 4 skipped and one audit-wrapper initialization failure (unpacking the expected empty-bootstrap result); the wrapper was fixed and the quality tests rerun. A second audit serialization issue (NumPy bool) was also fixed. Final focused suite: **140 passed, 4 skipped in 199.13 s** (`reports/receive-sparse-final-regressions.log`), covering sparse rebound, bounce receive, table-hit detection, gallery, closed-loop demo, Lab, virtual time, return timing, rail loops and process lanes.

Final wheel/source/UI byte agreement, JavaScript syntax, pip check and diff check passed. Full-suite, newly rendered RGB-to-return/outgoing-RGB, browser animation/control and Docker acceptance remain unverified.
