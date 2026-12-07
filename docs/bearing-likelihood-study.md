# Gaussian versus robust bearing likelihood

Hypothesis: for the outlier-free normalized tangent Gaussian sensor simulation, robust angular refinement can reduce statistical efficiency and add runtime. Test Gaussian-only versus current robust adaptive fit, plus original RK4 reference; identical prior100, gravity initialization, measurements, and full aerodynamic dynamics. This is not an outlier robustness claim.

Frozen tuning experiment: seed20261216,50launches, existing five conditions (100ms13noisy,300ms37noisy,500ms16noisy,500ms61noisy,500ms16clean),750fits. Rotate method order; one CPU thread; forecast at200ms via commonRK4; fail-inclusive success denominators and all latency/error tails. Default remains robust.

Advance Gaussian-only to independent seed20261217,100launch validation only if it has no lower10cm successes, no more failures, and p95 error <=max(1.1*current,current+.01m) in every condition versus current adaptive fit; require at least one strict improvement in successes or lower median latency. No further parameter search on this dataset. If gates fail, reject as a general replacement and retain only diagnostic findings. Independence does not establish hardware validity.
