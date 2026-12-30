# Forecast uncertainty and abstention diagnostic

Frozen estimator: selected adaptive/shared1e-5/1e-7, gravityinitializer, robust
refinement, prior100,100evaluations/stage. No extra measurements or inferredtruth
seed. Build correlated9state linearized information from bearingJacobians plus
quadraticspinprior, propagate to200msfuture via fullforwardstate sensitivities.
RMSforecastscale is a heuristic localposterior scale, NOT observability or a
valid nonlinear confidenceinterval by itself. Degenerateinformation abstains.

Freeze seeds20261221calibration and20261222independentvalidation,100launches
per split; windows300ms37,500ms16,500ms61;1mradnoise,600totalfits.
Finish all calibration and save quantiles before validation. Offlinecalibration
score=pointfutureerror/localforecastscale; percondition95% splitconformal
quantile rankceil((n+1)*.95). No retuning on these splits. No guaranteeunder
physics/noise/distribution shift. Marginalexchangeabilitycoverage is not
conditionalcoverage after accepting only radius<=10cm.

Testset output: totalpoint successes includingfailuredenominator, numberaccepted,
acceptedpoint successes withbinomialinterval, abstentions, predictionset
coverage, radiusdistribution, fit+uncertainty+pointforecast fullCPUlatencypercentiles. Failed
fits or undefinedscales returnfull-space sets and NEVERacceptedpointforecasts;
scorezero forfullspacefallbackpreserves setcoverageinterpretation but must
not inflate claimedpoint-success. Returncoverageisnotrobotshotcoverage.
Originalpointestimator unchanged. This onlytests reliabilityselection, not
fullgoalcompletion or a user-agreed latency/accuracythreshold.

## Independent results

Frozen source bddb382; archived600rows in docs/reports/bearing-uncertainty-20261207. All600input fingerprints unique, recorded source hashes verified against frozen commit. All300calibration rows precede all300validation rows; frozen quantiles exactly match96th ordered calibration scores. Six unit tests pass.

Independent100launches per condition: overall point successes22/61/63; accepted0/7/25; accepted successes0/7/23 for300ms37/500ms16/500ms61 respectively. Set coverage94/96/93 of100. At500ms61,23/25accepted succeeds, Wilson95interval75.0–97.8%; this is not evidence of a high-reliability all-shot predictor. Two accepted predictions still missed10cm. At500ms16,7/7accepted has broad64.6–100% interval. Total CPU p95190/88/122ms, separate from300/500ms observation. No hardware latency claim.

Conclusion: calibrated abstention helps expose unreliable cases but accepts too few shots; it does not meet the full goal. No threshold retuning or estimator default change from validation.
