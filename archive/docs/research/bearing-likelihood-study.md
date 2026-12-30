# Gaussian versus robust bearing likelihood

Hypothesis: for the outlier-free normalized tangent Gaussian sensor simulation, robust angular refinement can reduce statistical efficiency and add runtime. Test Gaussian-only versus current robust adaptive fit, plus original RK4 reference; identical prior100, gravity initialization, measurements, and full aerodynamic dynamics. This is not an outlier robustness claim.

Frozen tuning experiment: seed20261216,50launches, existing five conditions (100ms13noisy,300ms37noisy,500ms16noisy,500ms61noisy,500ms16clean),750fits. Rotate method order; one CPU thread; forecast at200ms via commonRK4; fail-inclusive success denominators and all latency/error tails. Default remains robust.

Advance Gaussian-only to independent seed20261217,100launch validation only if it has no lower10cm successes, no more failures, and p95 error <=max(1.1*current,current+.01m) in every condition versus current adaptive fit; require at least one strict improvement in successes or lower median latency. No further parameter search on this dataset. If gates fail, reject as a general replacement and retain only diagnostic findings. Independence does not establish hardware validity.

Tuning completed:750 unique fits,250 paired input groups verified. Gaussian-only
passed all frozen gates. Successes current->Gaussian:100ms1->2/50,300ms13->15,
500ms16noisy32->33,500ms61noisy34->36,clean50->50. These small changes
are exploratory, not established accuracy gains. No failed fits. Noisy median
fit times fell61.6->45.0,42.9->32.6,44.2->31.8,57.9->45.4ms respectively.
The independent validation is now locked:profile likelihood_validation,
seed20261217,100newlaunches,1500fits including originalRK4 reference,
currentadaptive andGaussian-only. Same options and conditions; no retuning.

Independent holdout seed20261217 complete:1500 unique fits,500pairedinput
groups verified. Current->Gaussian success counts:100ms2->1/100,300ms28->29,
500ms16noisy58->57,500ms61noisy60->61,clean99->99. Gaussian-only is
REJECTED as a general replacement under frozen no-lost-success gates; its
small tuning accuracy gains did not replicate consistently. Noisy median
latency improved47.1->31.0,36.7->28.9,44.4->32.3,51.8->37.9ms, but that
does not justify an accuracy claim. Defaults unchanged.
