# Covariance-aware AR(1) bearing prewhitening study

Hypothesis: stationary AR(1) prewhitening (`bearing_ar1_rho=0.8`) of the chord residual and Jacobian can recover accuracy lost under temporally correlated angular errors (`rho=0.8`), without adding sensors or changing aerodynamics.

## Frozen diagnostic protocol

- Fresh seed `20261227`, 30 launches, windows `300 ms / 37` and `500 ms / 61`, forecast horizon `200 ms`.
- Two noise scenarios per launch/window: `iid` (`rho_true=0`) and `correlated` (`rho_true=0.8`, same stationary world-axis AR(1) before tangent projection as `bearing-robustness-study.md`).
- Paired comparison of `rho0` (unchanged baseline) vs `rho08` (`bearing_ar1_rho=0.8`), rotating execution order per case, single-threaded BLAS. Total 240 fits.
- Same selected adaptive solver (`rtol=1e-5, atol=1e-7`), `spin_sigma_rad_s=100`, `max_nfev=100` per stage.
- Known `rho=0.8` is a hypothetical diagnostic assumption, not camera calibration.
- Decision gate: reject universal replacement if `iid` accuracy or error tails regress. Advance to independent seed `20261228` (100 launches) only if correlated accuracy materially improves without unacceptable `iid` regression, or document as a correlated-noise-only opt-in.

## Results (frozen source 5469505)

All 240 fits completed (120 paired input groups, zero exceptions, all source hashes verified). Artifacts: `docs/reports/bearing-ar1-20261207`.

- **Correlated noise (`rho_true=0.8`):**
  - 300 ms / 37 bearings: `rho0 → rho08` within 10 cm `5/30 → 8/30` (paired bootstrap 95% `[-0.03, +0.27]`), median error `40.5 → 21.6 cm`, p95 `2.02 → 1.14 m`, median fit time `52.8 → 32.8 ms`.
  - 500 ms / 61 bearings: `21/30 → 25/30` (paired bootstrap 95% `[0.00, +0.27]`), median error `5.54 → 5.31 cm`, p95 `20.2 → 16.9 cm`, median fit time `80.6 → 49.1 ms`.
- **Independent noise (`rho_true=0.0`):**
  - 300 ms / 37 bearings: **regressed** `6/30 → 3/30`, median error `22.8 → 48.4 cm`, p95 `0.92 → 1.54 m`.
  - 500 ms / 61 bearings: **regressed** `27/30 → 21/30` (paired bootstrap 95% `[-0.37, -0.03]`), p95 error `15.8 → 29.4 cm`.

**Decision:** Rejected as a universal default under the frozen gate because it significantly degrades i.i.d. accuracy. Retained only as an opt-in `bearing_ar1_rho` parameter when temporal noise correlation is known. Even with known `rho=0.8`, 300 ms remains `8/30` (p95 1.14 m).
