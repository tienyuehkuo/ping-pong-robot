# Range-floor ablation

User requested fix 1 only: prevent near-origin collapse during fitting. No position measurement or spin regularization is added. Defaults remain unchanged.

## Frozen exploratory protocol

- First 100 launch cases from seed 20261207, matching the previous large study.
- Four conditions: 100 ms/7 bearings and 500 ms/16 bearings, exact and 0.001 rad noise.
- Explicit-sensitivity Jacobian; 100 evaluations per fitting stage; dt 10 ms.
- Three variants, each freshly rerun: default, signed-range floor 0.25 m, floor 0.5 m.
- Hinge residual max(0, floor - dot(predicted_position, measured_ray))/0.001 m at every observation. This is a quadratic soft penalty, not hard feasibility during the solve.
- Rotate variant order per launch case. Sequential timing includes initialization/diagnostics, excludes offline future scoring. All failures stay in denominators.
- 1,200 requested fits, future prediction evaluated 200 ms after the observation window.
- No truth used in initialization, fitting, parameter selection or solver termination.

There is no calibrated physical camera-exclusion volume in this synthetic benchmark. The two floors are explicitly exploratory assumptions, not established hardware constraints. They were specified before the offline admissibility audit. That audit found minimum true signed ranges of 1.810 m for short windows and 0.360 m for long windows; the 0.5 m floor excludes two of the 100 long-window true trajectories, while 0.25 m excludes none. Thus the 0.5 m variant is an intentionally retained assumption-sensitivity test, not a universally valid bound. Do not silently remove those cases.

Run from src with the project interpreter:

    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python -m ping_pong_sim.experiments.bearing.bearing_range_study --cases 100 --output ../reports/bearing-range-100-20261207

Raw per-fit JSONL, metadata/source hashes, completion marker and failure-aware summaries are preserved in that ignored directory. Compare paired success and absolute prediction errors; a lower rejection count alone does not establish recovery of true depth/spin.
