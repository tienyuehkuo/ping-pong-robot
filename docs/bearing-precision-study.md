# Bearing solver precision envelope (2026-12-07)

A frozen-configuration, synthetic diagnostic tested whether lower angular noise can rescue bearing-only predictions. It is not a camera calibration or hardware result. The same 50 launch cases were evaluated at 100, 300 and 500 ms observation windows and at 0, 0.1, 0.3 and 1.0 mrad bearing noise (600 fits). Predictions were scored 200 ms beyond the last observation; all failures remain in the 10 cm success denominator. No truth/depth entered the estimator. Configuration and source hashes are in `meta.json`; per-fit records and summaries are retained beside it.

| Observation window | 0 mrad | 0.1 mrad | 0.3 mrad | 1.0 mrad |
|---|---:|---:|---:|---:|
| 100 ms | 11/50 (22%) | 4/50 (8%) | 3/50 (6%) | 3/50 (6%) |
| 300 ms | 37/50 (74%) | 24/50 (48%) | 19/50 (38%) | 10/50 (20%) |
| 500 ms | 49/50 (98%) | 48/50 (96%) | 41/50 (82%) | 31/50 (62%) |

At 500 ms, p95 future error among returned predictions was 8.6 cm at 0.1 mrad, 24.0 cm at 0.3 mrad, and 23.6 cm at 1 mrad; failures are still separately counted above. At 300 ms/1 mrad, p95 error was 3.27 m. At 100 ms even noiseless observations produced only 22% within 10 cm (42/50 did not converge), demonstrating that sensor precision alone does not cure the short-window problem. The success counts at longer windows are consistent with the independent 100-launch holdout at 1 mrad; these 50 cases are a new diagnostic, not validation of camera noise assumptions.

Interpretation: for this selected synthetic launch distribution and frozen estimator, materially lower bearing noise can improve long-window performance, but practical noise feasibility is unknown, early-window ambiguity/convergence remains severe, and 500 ms may be too late operationally. This is progress, not a solution or impossibility proof. Do not retune on this diagnostic; next work should test temporal/sample-rate budgeting or independently verified initialization/update strategies while preserving disjoint validation and baseline behavior.
