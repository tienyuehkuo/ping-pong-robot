# Exact sensor-law two-flight ambiguity diagnostic

This is an offline information-limit test, not another estimator modification.
Use the frozen150trajectorypairs from bearing-ambiguity-20261207; no new search.
For each previously found pair separated by>20cm at the200ms forecast,
reverify original launchsupport and exactRK4 trajectoryseparation.

Actual sensor: y=normalize(u+sigma P_u z), z isotropicstandardGaussian,
sigma=.001rad independent perframe. Its solid-angle logdensity is
C -tan(angle)^2/(2sigma^2) -3log(cos(angle)), on u.y>0, otherwise minusinfinity.
This follows by mapping tangent-planeGaussian coordinates to solidangle;
normalization, exactsampling, and small-angleGaussianlimit are unit-tested.

For each fixed pair, draw50000IID equal-prior binary-flight trials and classify
using the exact joint sensorlikelihood. Compute one-sided Clopper-Pearson
lowerconfidencebounds with perpairalpha=.05/numberofeligiblepairs. This gives
>=95% simultaneous MonteCarlo coverage conditional on the frozenpairs/model.
Any pointforecast within10cm of the truefuturepoint identifies which pairmember
is true when futurepoints are>20cmapart. Therefore anyforecast failureprobability
is at least optimal binaryclassificationerror under this two-pointprior.

This lowerbound applies even with unlimited compute and knowncandidatepair;
it is NOT a populationfrequency under the original continuouslaunchdistribution,
and is not a general impossibility claim for all angles-only systems, lowernoise,
longerarcs, strongerpriorassumptions, or differenthardware. Zeroeligiblepairs
means no boundfound by thissearch, not uniqueness. No truth enters production.

## Result and independent review

Completed78fixedeligiblepairs x50000IIDtrials=3.9millionwhole-sequence trials.
All78pairs were forward-reverified strictly>20cm, within original launchsupport;
inputhash, uniquepairkeys andalpha=.05/78 verified. Four mathematical/sampling
tests passed. Independent mathematicalreview accepted the density, Bayes
reduction and conditional simultaneouscoverage; requested support, independent
labels, deterministic ties, zero-count CP handling and frozenpairchecks are
implemented. The projectednoise has no axialrandomcomponent: axialcoordinate
before normalization is exactly1. This clarifies a minor extraneous axial
wording in the review, without changing its correct density conclusion.

At100ms7bearings,25/30searchedcases supplied eligiblepairs; median conditional
failurelowerbound41.2%, maximum49.1%. At100ms31bearings,25/30eligible,
median35.6%,maximum48.0%. At250ms16bearings,26/30eligible,median25.2%.
At500ms16bearings,only2/30eligible,conditionalbounds16.1–20.0%;
500ms61bearings had noeligiblepair from this search (not uniquenessproof).

Concrete100ms7example: two candidateflights differ1.356m at the200msfuture
point yet an ideal known-two-candidate classifier stillerrs33.6%; simultaneous
lowerconfidencebound32.9%. Any10cm pointforecast consequentlyfails at least
32.9% under the equalmixture of THESEtwoflights, conditional onmodel/numerics.
This is not a32.9% failurelowerbound for allrealshots or the originalrandom
launchpopulation. It does rule out uniformlyreliable10cm forecasts for that
shortwindow/noise/support regime regardless of optimizer speed.

Stopping implication: stop treating extra optimizeriterations or a scalegrid
as a path to uniformshort-windowaccuracy. Remaining meaningful work is
longer/bettermeasuredwindows and calibrated uncertainty/abstention, with
coverage explicitly distinguished from unconditionalshot-success. Goalremains
active because this does not establish a deadend for every permitted window
or a hardware-qualified operationalsolution.
