# Literature-backed models and empirical calibration

## What changed

The original provisional `Aerodynamics` remains the default comparison baseline. `PublishedAerodynamics` reproduces the printed flight coefficients in [Conti et al., arXiv2606.28805v2](https://arxiv.org/html/2606.28805v2), Equations2/5 and TablesI–III. This is a **2026 preprint**, not a verified accepted journal article. Its source experiment uses Nittaku Nexcel40+3-star balls. Source tables and provenance are packaged under `pingpong_data/reference/conti2026.json`; a SHA256 identifies the retrieved versioned PDF. We have not obtained the authors’ raw fitting trajectories, and reproducing their tables is not independently repeating their empirical fit.

Drag is interpolated in spin ratio and then speed exactly as described. Magnus uses the printed piecewise linear/quadratic curves, clipped nonnegative. We explicitly choose linear interpolation between evaluated Magnus speed curves because that detail is less explicit in the paper. The source uses `rho*V*C_M*(omega cross v)`, **not** the conventional lift coefficient normalization. For transverse spin, `C_L=(8/3)*Sp*C_M`. Tests protect this conversion.

Strict mode restricts the combined model to2.5–17m/s, spin magnitudes<=1000rad/s and spin ratio<=2. These are declared conservative operational limits, not a guarantee that all combinations were densely measured. `published` policy allows the low-speed drag endpoint and the paper’s17.5–30m/s drag extrapolation, with Magnus speed endpoint clipping; every use is counted in run outputs. Larger speeds/spins/ratios are rejected, not silently replaced by the baseline. Air density1.225kg/m³ remains an environmental assumption. No empirically fitted spin-decay constant is attributed to this source; its default is zero.

## Actual trajectory fitting and held-out check

We downloaded the [SpinDOE trajectory archive](https://github.com/cogsys-tuebingen/spindoe/tree/ebc8a9eac32e42cdbe2978767ef0134d67dfc123/data/trajectories) at a pinned commit. Archive SHA256: `c2a5e0597117c5af59d0e56a95aa3e35f541ad255b3e2687d92dc3e0c5fb5474`. It has232 index records, whereas the [IROS2023 paper](https://doi.org/10.1109/IROS55552.2023.10342178) describes200 trajectories. The release contains spin magnitudes beyond the paper’s stated150rev/s range. We do not silently rescale them or treat estimated spins as ground truth. Repository license is Apache2.0; a separate dataset-specific license was not verified, so the archive is not vendored in this repository.

The evaluator reads archive members in memory without extracting paths. It rejects4 nonmonotonic timestamp records,7 spins above1000rad/s and27 records with insufficient pre-contact samples: **194/232 remain**, with a per-record exclusion log. The dataset frame has z up and table top z=0. We truncate before first measured center height<=0.04m, keeping a safety margin before bounce. The single measured spin vector is only valid before the first bounce. This is a heuristic pre-contact segmentation, not manually verified collision annotation.

Whole-trajectory splits are fixed by integer ID modulo5:0=test,1=validation,other=train. There are120 training,37 validation and37 test trajectories. Initial position/velocity use a quadratic fit to the first five observations only; later observations never initialize the prediction. We predict up to100ms after that prefix, with at least five future observations, using offline RK4 with at most1ms integration steps. This is **not** a MuJoCo contact, rendering or perception validation. Local seven-frame quadratic acceleration estimates from **training trajectories only** fit two positive multipliers. No test residual is used for fitting or model selection; no residual-based record deletion is performed.

Fitted effective scales are drag **1.0812501893** and Magnus **0.5375564943** relative to the printed source model. These are dataset-specific effective parameters that may absorb ball differences, spin-label error, density mismatch and differentiation noise; they are not newly measured universal material constants. Validation median error selected this candidate over the unscaled published model.

On the36 test trajectories where all three models remain within their declared domains:

| Model | Median trajectory position RMSE | Mean trajectory position RMSE |
| --- | --- | --- |
| Original provisional baseline |23.735mm|34.662mm|
| Published fit reproduction |23.748mm|34.020mm|
| Train-only calibrated candidate |23.533mm|33.739mm|

One additional test trajectory exits the published/calibrated models’ strict domain, so those each have **1/37 failures**, versus0/37 for the unrestricted baseline. It is explicitly reported, not hidden in the common-success metrics. The candidate’s median test gain over baseline is only about0.20mm (<1%): **this is not convincing evidence of a large or universal improvement**. Prefix-state error and spin uncertainty also contribute to these errors. No significance claim is made from this small split. Full metrics, IDs, exclusions and protocol are saved in `docs/empirical-results.json`; raw per-model errors remain in `results/empirical-calibration/report.json`.

## Table contact: source-specific fits, not generic rubber

[Inaba et al.2017](https://doi.org/10.1515/hukin-2017-0004), original Figure1, reports backspin impacts for five seamed Nittaku Premium balls of each material. We visually checked the figure because the Results prose swaps material assignments and has a different intercept. We explicitly follow the figure: plastic `e=1.0002-0.0058*u_n_kmh`, celluloid `e=1.0418-0.0096*u_n_kmh`; plastic `mu=0.2526+0.0011*u_cp_kmh`, celluloid `mu=0.1635+0.0017*u_cp_kmh`. The implementation converts m/s to km/h before applying those regressions. Normal speed support is approximately8–38km/h, contact slip20–160km/h, based on plotted data—not dense rectangular joint coverage. No confidence intervals or raw impact records were retrieved.

`InabaTableContact` rejects non-planar/topspin/out-of-range inputs. Its instantaneous thin-shell impulse response is a mechanical interpretation; outgoing spin was not independently calibrated from this dataset. An optional MuJoCo adapter freezes the empirical e/mu targets just before a table impact and converts e into a numerical spring/damper starting value. Tests check achieved normal restitution within0.02 at incoming normal speeds3,5,8m/s; this tolerance is numerical, not a measured uncertainty interval. Reset restores the original solver parameters. Baseline contact settings remain selectable and default.

## Racket: useful formula, specific unresolved inputs

[Karasawa et al.2021](https://doi.org/10.1299/transjsme.21-00145), Equations4/6, gives `e=1.19*R*v_i^(-1/4)*(EI_z)^(1/18)`, with v_i in m/s and EI_z in N*m². The tested inverted rubber used R=0.88. Source agreement envelopes are±7.2% bare and±9% rubber-covered, **not confidence intervals**. `RubberNormalRestitution` implements the formula and requires an explicit blade flexural rigidity; its conservative numerical range is3–25m/s. It is not silently installed as the simulated racket law: **our blade rigidity/rubber have not been specified**, and this normal, zero-spin, center-impact fit supplies no calibrated oblique spin-transfer law. The toy rigid racket cannot be claimed to reproduce that flexible experimental blade.

[Sakai2016](https://doi.org/10.1299/jsmemecj.2016.j2340102) numeric anchors are preserved separately in `pingpong_data/reference/sakai2016.json` with sample SDs. They are not treated as same-ball ground truth for the2026 model; the near-crisis Re90000 case corresponds to speed~33.9m/s at nu=1.506e-5, outside our30m/s maximum. Do not claim that we reproduced its full lift-crisis surface from six sparse table entries.

## Run

```sh
# Original comparison baseline
.venv/bin/python -m ping_pong_sim.demos.playground --seconds .1
# Published model, within strict flight support
.venv/bin/python -m ping_pong_sim.demos.playground --aero-model conti2026 --launch-velocity 7.5 0 0 --launch-spin 0 0 100 --seconds .02
# Explicit dataset-calibrated candidate (not the global default)
.venv/bin/python -m ping_pong_sim.demos.playground --aero-model conti2026 --aero-calibration pingpong_data/reference/spindoe_fit.json --launch-velocity 7.5 0 0 --launch-spin 0 0 100 --seconds .02
# Refit/re-evaluate the pinned downloaded archive
.venv/bin/python empirical_calibration.py
# Source/contact/calibration tests; no dataset download needed
.venv/bin/python -m pytest -q test_literature_models.py test_contact_models.py test_empirical_calibration.py
```

Numeric source data is packaged with the Python module. Docker still has not been built on this host. Real-time performance remains unproved and the earlier accuracy-first model was already too slow. The justified next step is error attribution and a wider independent evaluation, not claiming realism from the number of papers cited.
