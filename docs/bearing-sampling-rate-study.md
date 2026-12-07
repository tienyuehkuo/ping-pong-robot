# Bearing sampling-rate sensitivity study

Frozen source: 490c57f. Pilot seed20261223,30launches,180fits; same launch state across six conditions, independent 1mrad tangent-Gaussian noise per frame/count. Selected adaptive solver, prior100, unchanged estimator. Future position scored200ms after final observation. No truth initialization, added sensor, or default change.

Pilot successes within10cm (failures retained):
-300ms:60Hz6/30(one failure),120Hz9/30,240Hz8/30.
-500ms:60Hz17/30,120Hz20/30,240Hz23/30.
500ms median errors9.37/5.10/3.74cm; p95errors32.2/21.1/25.2cm. Higher rate is not uniformly better on tails;30cases are not adequate evidence of a reliability improvement.

Timing caveat: legacy field `fit_ms` in this experiment includes estimation, operational forecast, and offline error scoring. It is NOT fit-only latency. At500ms medians54/56/74ms and p95about112ms across rates on this host, not smartphone evidence. Independent-frame noise may be optimistic for real cameras; camera rate/precision feasibility is not established.

All180unique input hashes, six30case groups, and source hashes at frozen commit verified. Artifacts: docs/reports/bearing-sampling-rate-pilot-20261207.

## Frozen independent replication (before execution)

Use unchanged490c57f experiment module with SEED overridden to20261224,100newlaunches, same six conditions and600totalfits. No estimator or rate selection from validation. Report all conditions, failures, Wilson intervals and tail errors; do not pool with pilot. The purpose is to test whether added temporal samples materially improve the longer-window regime without curing the shorter-window information deficit. Do not claim goal achieved regardless of this replication: quantitative robot/device requirements remain open. If higher-rate tails remain inadequate, stop rate tuning rather than searching rates/seeds; next assess robustness of the frozen best estimator to stated physics/sensor-model uncertainty.

This study does not model blur, exposure, correlated detection errors, dropped frames, or camera bandwidth. Its sampling-rate benefit is conditional on independent per-frame errors.

## Independent replication completed

All600planned fits completed using frozen source490c57f with recorded runtime seed20261224. Verified600unique case/condition rows and fingerprints, disjoint from pilot, six100case groups, and all recorded source hashes against the frozen commit. No exceptions/failures; non-converged or weak-spin returns remain in the scoring denominator. Artifacts and paired bootstrap summaries: docs/reports/bearing-sampling-rate-validation-20261207.

Within10cm at300ms:13/19/18 of100 at60/120/240Hz. At500ms:63/65/62 of100. The pilot's monotonic500ms improvement did NOT replicate. Paired success-difference95% bootstrap intervals all include zero (exploratory, unadjusted comparisons); e.g.500ms120to240Hz:-3percentage points, interval[-14,+8]. More samples may reduce some errors but there is no established overall reliability improvement.

At500ms, median errors6.81/7.15/7.41cm; p95errors38.0/31.3/26.3cm; worst errors2.97/3.20/4.43m. Legacy measured-total medians49.8/53.6/66.8ms, p95145/135/189ms; these include forecast and offline scoring, not pure estimator latency or hardware certification.300ms tail errors remain meter-scale.

Conclusion: close the sampling-rate sweep; do not select240Hz or tune further rates/seeds from this evidence. Best solver is faster but still not a reliable all-shot estimator. Proceed with a bounded robustness diagnostic of the unchanged solver, not another rate grid.
