# Small-data contact calibration experiment

## What was identified
A controller-owned passive impulse map with restitution e, partial slip-removal
beta, and friction cap mu. Fit36 recorded contacts with inexpensive bounded
Huber least squares;12 acquisition-budget holdouts;1000 independently simulated
contacts after freezing the law. The earlier1200 study is exploratory context,
not training data. MuJoCo contact/flight/world/net constants unchanged.

frozen-model.json contains the exact law and rank diagnostics. IMPORTANT:mu is
not uniquely identified: the fit has local rank2/3. Do not treat0.8 as a measured
friction coefficient. The selected point in the flat loss range remains frozen
for all independent evaluation and controller trials. A future revised design
must use new heldout tests rather than tune this candidate against its tests.

## Commands (repository root)
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python calibrate_contact_study.py
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python analyze_calibration_robustness.py
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python run_calibrated_controller.py
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python report_calibrated_contact.py
node export_contact_report.cjs reports/calibrated-contact-2026-12-01 calibrated-contact-report.pdf
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python -m pytest -q

The acquisition script caches recorded rows; preserve frozen-model.json and raw
pairs when reproducing. Initial coefficients freeze before validation/test
acquisition. Do not change condition generation and reuse old caches. Use a new
experiment directory/version for any model/design revisions. Noise refits are
sensitivity analyses only and never feed controller trials.

## Controller use
from ping_pong_sim.calibrated_contact import CalibratedContactLaw
law=CalibratedContactLaw(restitution=0.8584291774817728,
                         friction=0.8,slip_removal=0.25642760272748494)
Pass law explicitly to search_direct_contact(incoming,target,law,...).
The default remains the original ContactLaw. No calibration data or world
execution is queried by search. Two-stage analytic inversion is NOT integrated
with this candidate: its rigid fast-path assumptions require separate work.

## Evidence and limitations
calibration.jsonl:36 fit executions (27unique states,9 extra executions).
validation.jsonl:12 moderate independently seeded contacts, never fit.
test.jsonl:1000 independent contacts;errors.jsonl stores per-model errors.
evaluation.json:common800 and stress200 results, same input pairs.
robustness.json:assumed measurement-noise sensitivity and fixed-e/beta mu profile.
preregistered-targets.json:targets and coverage set before acquisition.
unit-tests.txt/regression.txt:actual verification logs; skips are not passes.
final-audit.json:recomputed summary checks,world hashes,paired statistics.
Physical protocol:docs/contact-calibration-protocol.md.
Controller traces/results:reports/calibrated-controller-2026-12-01/.

First paired harness attempt rejected the new law by old type validation before
calibrated execution. It is preserved in calibrated-controller-2026-12-01-harness-error;
these are implementation failures, NOT81 physical misses. Corrected trials use
the same preselected scenario IDs; no outcome-driven selection. Unit regression
now exercises actual fitted-law search. No production world files changed.

No cameras, real rubber, finite-mass robot arm or online state estimator were
validated. All contact-test normals are local+z; centered impacts,no racket
rotation. Synthetic common domain is not an empirical rally distribution.
The81 controller cases reuse an earlier benchmark subset:only requested
speed3–7m/s and axis-aligned-spin replicates;not high requested speeds or
arbitrary-axis replicates. Net avoidance remains deferred per project instructions; contact
accuracy does not imply universal successful returns or real-time performance.
