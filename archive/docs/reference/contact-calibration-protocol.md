# Small-data ball–racket calibration: acquisition and acceptance

## Motivation and scope
The existing rigid predictor disagrees with the unchanged MuJoCo plant, especially
in tangential outgoing velocity. Calibrate a controller-owned effective impulse map,
not the world. This initial experiment uses prescribed, centered, nonrotating racket
contacts. Transfer to real rubber, camera tracking, robot compliance, or worn balls
is not demonstrated. The prior 1200-contact study is exploratory evidence only;
none of its observations fit this candidate.

## Model and acceptance targets (set before fitting)
Normal impulse = -m(1+e) vn. Tangential impulse opposes incoming contact-point slip
and has magnitude min(beta * stopping_impulse, mu * normal_impulse).
Update translation and angular momentum from the SAME impulse. Parameters: e,
mu, beta. The model is passive in a frame translating at prescribed surface-point
velocity for e,beta in [0,1]. It is not a finite-mass racket/recoil model.
A 10 cm position budget over a nominal .5 s flight suggests .2 m/s velocity error
as a linearized engineering scale. Provisional common-domain criteria: median
vector error <=.2 m/s, p95 <=.4 m/s (20 cm linearized tail budget). Neither is a
landing guarantee: spin, drag, flight duration and contact timing also matter.
Common domain here means synthetic3–12m/s,0–60rev/s,0–60deg, NOT observed match
frequency. Stress evaluation extends2.5–17m/s,150rev/s,75deg.

## Initial 48-shot acquisition, exactly as implemented
36 calibration executions,12 heldout validation executions. The36 contain:
-6 nearly normal shots: normal speeds3,8,12m/s, each repeated twice.
-18 translation-slip shots: same3 normal speeds, tangent speeds1,5,12m/s,
 two directions (+local x and -local y), no ball spin.
-6 spin-only-slip shots: same3 normal speeds, nominal slip1 or10m/s,
 local y spin giving tangent slip in local x (magnitude7.96 or79.58rev/s).
-6 additional repeats of the first6 normal shots.
Thus36 executions contain27 unique input states and9 repeated executions. This
first design overspends its repeat budget on normal response and does not fully
balance signs or exactly match every translation/spin slip condition. It is a
transparent first design, not an optimized DOE. Maximum calibration ball speed
sqrt(12^2+12^2)=16.97m/s. Surface fixed; impacts centered.12 independently seeded
validation cases use moderate input conditions. All48 can in principle be
launcher/camera shots; exact simultaneous targets need not be reached: record
actual observed states.

## Real-world setup and measurements
Secure a stationary racket, determine its local plane/normal and center with a
calibrated reference. Use synchronized calibrated stereo high-speed cameras and
short exposure; marked balls with multiple asymmetric features permit3D spin
tracking. Choose frame rate/resolution from measured blur, triangulation error,
and rotation aliasing, not an arbitrary camera specification. At80rev/s,500fps
has only6.25frames/revolution; higher rates and visible texture may be needed.
Fit several pre-impact and post-impact positions to local flight trajectories,
then extrapolate to the contact event. Report velocities and spin at a common
impact/separation convention, not finite differences between two frames or
launcher settings. Exclude the impact interval from free-flight fits. Correct
for gravity/aerodynamic propagation over the measurement windows. Propagate
pose and timing uncertainty too. Record all failed acquisitions and reasons;
replacement shots count against the acquisition budget or require explicit
budget revision, never silent successful-shot filtering.

Record: shot ID/split, timestamps,3D incoming/outgoing position/velocity/spin,
normal, racket reference linear/angular velocities, impact offset and local
point velocity, camera covariance/quality flags, ball/racket IDs, temperature,
and fit residuals. Racket rotation contributes omega_r cross offset; for first
calibration hold it fixed. Verify actual central impacts and reject off-center
conditions by a predefined geometric criterion, not prediction error.

## Algorithm and identifiability
Bounded robust least_squares, Huber loss,3 inexpensive initializations; residual
is outgoing velocity-vector error scaled by.2m/s. No simulator calls in numerical
fit, no ML. Fit on36 only; freeze coefficients before12 validation or1000-test
execution. Heldout results never select coefficients. Starting bounds are e,beta
[0,1],mu[0,3]. Incoming observations are currently treated as exact; this is not
an errors-in-variables estimator. Sensitivity experiments inject uncertainty into
inputs and outputs to expose this limitation; real use should use measured
covariances, weighted fitting or latent-state refinement where required.

IMPORTANT: initial shots do NOT ensure friction saturation. If none saturate,
mu is only lower-bounded; the reported numerical value is not an identified
coefficient of friction. Inspect singular values/rank and profile loss, and label
this explicitly. Do not fix that scientific problem by pretending the optimizer
returned a material measurement. Future revised DOE should replace redundant
normal repeats with low-normal/high-slip contacts and opposite-sign checks,
within the same acquisition budget, then obtain fresh independent tests. Retain
this first frozen model as-is for its reported evaluation.

## Independent tests and controller integration
1000 new-seed contact tests:800 common,200 stress; half translating racket,
all with local normal +z. These test local response, NOT global rotational
coverage, racket angular motion, or edge impacts. World source hashes recorded.
Direct-contact search accepts CalibratedContactLaw through explicit controller
contact dispatch; default ContactLaw remains baseline. No changes to world
contact constants, net geometry, flight dynamics, or net objectives. Robot
comparison preselects81 existing factorial scenarios (every fourth of324), uses
identical1400-evaluation budgets and60s cooperative caps. Both plans finish
before either world run. This subset selects requested speed3–7m/s and axis-aligned-spin replicate only:
it omits high requested-speed and arbitrary-axis replicate cases, and is not fully
balanced over all original factors. It is regression/development evidence, not
an untouched match benchmark or camera/arm hardware demonstration.

## Reproduction
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python -m ping_pong_sim.experiments.contact.calibrate_contact_study
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python -m ping_pong_sim.experiments.contact.run_calibrated_controller
PYTHONPATH=src OPENBLAS_NUM_THREADS=1 .venv/bin/python -m pytest -q
Raw calibration/validation/test pairs and frozen model are under
reports/calibrated-contact-2026-12-01/. Controller results retain full trajectories
under reports/calibrated-controller-2026-12-01/.

## Observed first experiment outcome
Frozen fit: e=0.8584291775,beta=0.2564276027;mu=0.8 lies on a flat-loss
plateau (rank2/3), so it is not measured friction. On1000 new contacts median
outgoing-vector error1.35255→0.04652m/s,p95 2.88281→0.11292m/s.
Common800:median0.04337,p95 0.09544m/s;stress200 worst0.81918m/s.
Paired direct-controller81:clean returns38→66,within10cm3→64,within20cm11→66.
Net-before-landing9→15 and median planning2.008→2.480s are regressions to
retain explicitly. Recommendation:experimental opt-in adoption for direct
search;not universal deployment or real-time certification. Net planning remains
a separate deferred task. Do not infer guaranteed physical performance.
