# Adaptive numerical backend protocol

Experimental, default unchanged. We keep the aerodynamic model, spin prior, initialization, robust loss and iteration limit unchanged. Only numerical flight integration changes: adaptive RK45 continuous ODE plus variational sensitivities with dense observation sampling versus original timestamp-segmented RK4. Tolerances fixed at rtol1e-8/atol1e-10. Full forecast scoring uses the common original RK4 predictor, so backend changes cannot choose an easier scoring model. dt remains the RK4 forecast step.

The continuous ODE Jacobian is not the derivative of a particular discrete RK4 schedule. Positions and derivatives must be independently tested against fine RK4 and finite differences, including zero and capped spin, absolute times, duplicates and validation. A profile of one61-bearing baseline fit attributed0.261/0.392profiled seconds to sensitivity integration; profiled times are not latency benchmarks.

## Frozen pilot

Seed20261212,30independent launches, paired original/adaptive:100ms13bearings;300ms37;500ms16;500ms61, all1mrad; plus500ms16noiseless. Prior100, max100evaluations per stage, alternating execution order, one thread, sequential timing.300fits. No truth initialization. This is a pilot, not confirmatory holdout. Compare failed-inclusive10cm-at200ms success, returned error tails, fit timing percentiles and paired speedup bootstrap. Do not infer realtime readiness from a median speedup. The same launch is reused across conditions; no pooling as independent observations.

One-launch smoke completed10fits with matched10cm success classifications. Longer windows were faster on this smoke; the short window was slower. Not enough evidence to promote.

## Pilot results

All300fitsreturned; all10cm success classifications matched within each paired condition. Noisier100ms13bearings:2/30success both, adaptive slower (median53.1vs40.4ms).300ms37bearings:5/30both, median73.8vs110ms but p95adaptive602vs422ms.500ms16noisy:16/30both, median98.2vs142ms, p95205vs258ms.500ms61noisy:20/30both, median139vs225ms; paired median speedup95%bootstrap[1.63,1.79], p95304vs491ms. Clean500ms16:29/30both; median182vs241ms, but maximum latency732vs541ms and worst prediction22.2vs20.0cm. Numerical equality is not exact; no noninferiority conclusion from matching classifications.

Keep default unchanged. Adaptive integration is a useful optional speed improvement for longer arcs, not fast enough for realtime and not a statistical accuracy fix. Curatedmeta/summary:docs/reports/bearing-adaptive-pilot-20261207/.44changed-regressiontests passed before launch.

## Next prespecified tuning

Explore trajectory sharing, less excessive integration precision for1mrad observations, and a direct linear gravity initializer instead of a discarded nonlinear gravity-only optimization. Preserve default paths. Use a new pilot seed, report initialization changes separately and independently validate any selected variant. Native compilation is not currently available in this environment (no gcc/clang, pip, uv, ensurepip or llvmlite found); do not alter the shared scientific environment or downgrade NumPy just to fit an accelerator. This limits present implementation speed experiments, not the mathematics or potential native implementation on another device.

### Speed-profile tuning protocol (frozen before run)

Seed20261213,30cases,same5conditions,5variants:rk4;adaptive(defaulttol);adaptive_shared(defaulttol,cache);adaptive_loose_shared(rtol1e-5/atol1e-7,cache);linear_loose_shared(same loose/cache plus linear gravity initializer).750fits. Every variant still gets100evaluations/stage; no truth seeds. Numerical errors/branch changes are possible, especially clean data. This is tuning, not independent validation.

If selecting a single candidate for independent validation, first require in EVERY condition:success count>=rk4;failures<=rk4;p95 returned prediction error <=max(1.1*baseline_p95,baseline_p95+.01m). Among eligible candidates choose smallest sum of condition median fit times; fixed variant order breaks ties. Baseline is always eligible. Freeze selected options in version control before disjoint seed20261214 validation. Matching finite-sample tuning gates does not prove noninferiority.

## Frozen speed-tuning selection (2026-12-07)

The 30-launch, 750-fit tuning study selected `adaptive_loose_shared`: adaptive
integration, shared position/Jacobian rollout, rtol=1e-5 and atol=1e-7, keeping
the existing gravity initializer and spin prior100. The linear initializer was
not eligible under the prespecified per-condition accuracy gates; its clean-case
gains do not justify choosing it. No estimator default is changed.

Independent validation is frozen before execution: seed20261214,100newlaunches,
the same five conditions, comparing only RK4 and the selected configuration.
Use `--profile validation --selection <committed selection.json> --cases 100`.
The selection bytes and source hashes are recorded in metadata. Do not retune on
this holdout. Report per-condition success, failure, error tails, and paired
speedup; a speed gain alone is not a real-time or accuracy certificate.

## Independent holdout result

Seed20261214:100launches,1000fits;1000unique rows,500paired input hashes,
frozen selection hash and all recorded source hashes verified. Each pair kept
the same10cm success classification. No defaults changed.

Condition | successes /100 (both) | median RK4 -> selected ms | selected p95 ms
---|---|---|---
100ms,13,1mrad |1|53.9 ->36.7|197.3
300ms,37,1mrad |20|110.3 ->40.3|107.3
500ms,16,1mrad |60|147.4 ->47.5|99.1
500ms,61,1mrad |65|219.2 ->59.0|138.9
500ms,16,clean |98|223.0 ->105.1|260.3

Paired median speedup95% intervals:500ms16noisy[3.03,3.34],500ms61noisy
[3.47,3.93]. Noisy500ms61median forecast error6.85cm,p9528.59cm.
Clean errors remain very small typically, but worst error rose15.17->18.35cm.
This passes the frozen tuning gates on holdout as well, not a formal
noninferiority or real-time guarantee. Prediction error, especially early,
is now the main unresolved issue; speedup does not supply missing information.

Next diagnostic (not solver tuning): independently seeded precision envelope,
50launches at seed20261215; windows100/300/500ms at120Hz, tangent noise
0/0.1/0.3/1mrad; same frozen selected solver and prior100. All predictions
scored200ms beyond observations with common RK4. This varies assumed sensor
precision explicitly, not a claimed camera upgrade or a new measurement.
