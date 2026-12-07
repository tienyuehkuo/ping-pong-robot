# Adaptive numerical backend protocol

Experimental, default unchanged. We keep the aerodynamic model, spin prior, initialization, robust loss and iteration limit unchanged. Only numerical flight integration changes: adaptive RK45 continuous ODE plus variational sensitivities with dense observation sampling versus original timestamp-segmented RK4. Tolerances fixed at rtol1e-8/atol1e-10. Full forecast scoring uses the common original RK4 predictor, so backend changes cannot choose an easier scoring model. dt remains the RK4 forecast step.

The continuous ODE Jacobian is not the derivative of a particular discrete RK4 schedule. Positions and derivatives must be independently tested against fine RK4 and finite differences, including zero and capped spin, absolute times, duplicates and validation. A profile of one61-bearing baseline fit attributed0.261/0.392profiled seconds to sensitivity integration; profiled times are not latency benchmarks.

## Frozen pilot

Seed20261212,30independent launches, paired original/adaptive:100ms13bearings;300ms37;500ms16;500ms61, all1mrad; plus500ms16noiseless. Prior100, max100evaluations per stage, alternating execution order, one thread, sequential timing.300fits. No truth initialization. This is a pilot, not confirmatory holdout. Compare failed-inclusive10cm-at200ms success, returned error tails, fit timing percentiles and paired speedup bootstrap. Do not infer realtime readiness from a median speedup. The same launch is reused across conditions; no pooling as independent observations.

One-launch smoke completed10fits with matched10cm success classifications. Longer windows were faster on this smoke; the short window was slower. Not enough evidence to promote.
