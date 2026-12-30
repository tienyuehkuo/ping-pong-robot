# Sequential warm-start pilot: rejected as a standalone improvement

2026-12-07.50 launches, seed20261211, one120Hz stream per launch,1mrad noise. Prefixes end at100/200/300/400/500ms. Predictions200ms past each prefix. All fits use Gaussian spin sigma100rad/s. Compared cold100evaluations/stage with warm5andwarm15. At first prefix all start from gravity estimate; subsequent warm fits use their own previous fitted state at the same initial epoch. No truth or future bearings enter initialization. Orders rotate by case.750unique fits; every paired prefix hash matches. Evaluation caps are NOT wall-clock deadlines; initial gravity fitting has its own budget.

##500ms result

- Cold100:32/50within10cm;median error6.05cm;p95error21.5cm;median fit204ms;p95fit399ms.
- Warm5:20/50;median error15.9cm;p95error17.6m;median fit66.1ms;p95fit104ms.
- Warm15:21/50;median error13.4cm;p95error1.60m;median fit149ms;p95fit191ms.

Cumulative fit time through all five prefixes: median714/234/536ms for cold100/warm5/warm15. This is important: even warm5 uses a large portion of the500ms observation interval, before vision/control costs. These timings exclude future-error evaluation.

At300ms:cold11/50,warm5 13/50,warm15 10/50within10cm;but warm5 tail error17.4m. None is a reliable early predictor. One warm5fit at200ms was rejected; all failed calls remain in success denominator. Returned warning/nonconverged statuses are not the same as physical prediction success.

##Decision

Do not promote simple warm-start+small-iteration-caps. Faster updates can preserve a bad early depth branch and produce catastrophic forecasts. The warm-start control-flow cleanup (skip a gravity optimization whose output would be discarded) remains valid and covered by regression tests, but does not solve tracking. A real streaming implementation also needs state-uncertainty/branch management and to include processing delay in the forecast horizon. This pilot uses the earlier200ms yardstick, not a latency-compensated interception simulation or device certification.

##Next experiment

Decouple computational cost from statistical behavior: independently validate an adaptive dense-output ODE/sensitivity kernel, then compare full fits against the existingRK4baseline with identical observations/priors/initialization. It may integrate once across a flight interval instead of restartingRK4at every observed timestamp. This is an experimental numerical backend, not different aerodynamics. Keep default unchanged until forward/Jacobian and paired forecast checks pass.

Artifacts:docs/reports/bearing-sequential-pilot-20261207/{meta,summary}.json;raw750rows inreports/bearing-sequential-pilot-20261207/metrics.jsonl. Pilot only, not independent confirmatory validation.
