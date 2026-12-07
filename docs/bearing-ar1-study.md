# Covariance-aware AR(1) bearing prewhitening study

Hypothesis: stationary AR(1) prewhitening (`bearing_ar1_rho=0.8`) of the chord residual and Jacobian can recover accuracy lost under temporally correlated angular errors (`rho=0.8`), without adding sensors or changing aerodynamics.

## Frozen diagnostic protocol

- Fresh seed `20261227`, 30 launches, windows `300 ms / 37` and `500 ms / 61`, forecast horizon `200 ms`.
- Two noise scenarios per launch/window: `iid` (`rho_true=0`) and `correlated` (`rho_true=0.8`, same stationary world-axis AR(1) before tangent projection as `bearing-robustness-study.md`).
- Paired comparison of `rho0` (unchanged baseline) vs `rho08` (`bearing_ar1_rho=0.8`), rotating execution order per case, single-threaded BLAS. Total 240 fits.
- Same selected adaptive solver (`rtol=1e-5, atol=1e-7`), `spin_sigma_rad_s=100`, `max_nfev=100` per stage.
- Known `rho=0.8` is a hypothetical diagnostic assumption, not camera calibration.
- Decision gate: reject universal replacement if `iid` accuracy or error tails regress. Advance to independent seed `20261228` (100 launches) only if correlated accuracy materially improves without unacceptable `iid` regression, or document as a correlated-noise-only opt-in.
