# Large paired bearing-estimator study

## Frozen protocol

- 1,000 distinct seeded launch states, each evaluated under four conditions:
  100 ms / 7 bearings and 500 ms / 16 bearings, each exact or 0.001 rad tangent noise.
- Both finite-difference and explicit-sensitivity Jacobians receive identical
  observations and initialization; source and input hashes are recorded.
- 8,000 untraced timing fits, sequential, method order alternating by case.
- Separate traced reruns of the first 100 predetermined cases in every condition:
  800 fits, not selected for successful convergence or accuracy.
- Maximum 100 residual evaluations per fitting stage, dt=10 ms, no position prior.
- Future-position error measured 200 ms beyond the observation window.
- Every exception, positive-range rejection and warning retained. Error quantiles
  conditional on returned estimates; target success uses all requests.
- Case-sampling confidence intervals quantify variation across synthetic flights,
  not timing repeatability or physical model uncertainty.

The fitter optionally records accepted iterates via SciPy callbacks (tracing
requires SciPy >=1.16). It records initial state, accepted updates and stage ends;
no extra flight integrations or truth evaluations occur inside callbacks.
Global iteration counts span both stages. Numerical costs change interpretation
at the transition from linear to robust loss, so bearing RMS is the primary
cross-stage fit metric. Future-error/positive-range diagnostics are calculated
offline from saved states, outside recorded clocks; truth never selects a state.
Untraced fitting times include initialization and diagnostics, but not future
prediction. Trace elapsed time includes passive tracing overhead and is reported
separately. The trace clock starts before initialization; before its first saved
state there is no available estimate.

This is matched synthetic free flight, not rendered-image perception, independent
MuJoCo validation or real hardware. A small angular residual is not evidence of
accurate depth/spin or interception. Defaults remain unchanged. No merge requested.

## Run and preserve raw data

From src/ with the project's interpreter (or from an installed package):

    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 python -m ping_pong_sim.experiments.bearing.bearing_study --cases 1000 --trace-cases 100 --output ../reports/bearing-study-1000-20261207
    python -m ping_pong_sim.experiments.bearing.bearing_study_report --input ../reports/bearing-study-1000-20261207

The runner flushes each completed JSONL row. --resume skips completed rows only
when the protocol and solver/runner source hashes match; it does not overwrite
or silently repair truncated checkpoints. Choose a new directory after changing
code or parameters. COMPLETE.json marks runner completion, not report acceptance.
Raw metrics.jsonl, traces.jsonl and meta.json remain in ignored reports/.

Generation uses independent per-case random streams so resume/batching does not
change inputs. Thread environment settings and Python/NumPy/SciPy versions are
stored. Do not compare absolute timing to the earlier 20-case run as though the
host/thread configuration or sample distribution were identical.

## Report interpretation

The report stratifies inference by window/noise condition. Paired speedup is
finite-difference time divided by sensitivity time; values above one favor
sensitivities. Both all-outcome and jointly returned comparisons are retained
to expose fast-failure effects. Success uses every requested fit as denominator;
warning statuses are not failures when their held-out prediction meets 10 cm.

Convergence plots show median and p10-p90 current-iterate errors over the
predetermined traced cohort, including invalid-range states. Finished traces
hold their terminal state; before initialization no estimate is available.
Threshold fractions use all traced requests, are not cumulative best-so-far,
and never count failed terminal fits as hits. Angular-fit thresholds do not
imply accurate physical prediction. No held-out truth selects an iterate.
