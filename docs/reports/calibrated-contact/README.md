# Calibrated contact: curated experiment evidence

- [Visual report](calibrated-contact-report.pdf): original four-page report.
- [Independent evaluation](evaluation.json): 1,000 contact observations summarized by common/stress domain.
- [Robustness](robustness.json): assumed measurement-noise sensitivity and parameter identifiability.

Original frozen model: `src/ping_pong_sim/data/calibrated-contact.json`. The 36 calibration and 12 validation observations are retained in `tests/fixtures/contact-calibration/`. Scientific values and the frozen law were not changed by repository cleanup. Historical source hashes in this original evidence refer to the pre-cleanup layout.

Median outgoing-velocity error improved from 1.35 to 0.047 m/s. In 81 paired controller scenarios, clean returns improved from 38 to 66 and returns within 10 cm from 3 to 64. Net-before-landing outcomes worsened from 9 to 15. Friction was not uniquely identified. These are simulation results, not physical-robot or real-time certification.

Full trajectories, duplicate figure formats, page screenshots, logs and the failed preliminary harness run are not source files. They remain locally preserved in ignored `reports/` and the previously delivered raw-data archive. See [reproduction and artifact policy](../../repository-layout.md).
