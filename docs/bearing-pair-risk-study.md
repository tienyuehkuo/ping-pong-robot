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
