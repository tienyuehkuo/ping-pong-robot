# Literature-backed table-tennis ball calibration

Date: 2026-11-29. Scope: numerical flight and table/racket contact parameters for the existing MuJoCo project, using published experimental evidence. Preserve the provisional baseline; do not claim raw-data calibration, universal validity or held-out validation without evidence.

Methodology: three independent research axes (flight, contacts, datasets), direct primary-source retrieval and cross-checking. Search provider authentication is unavailable, so discovery uses publisher/repository pages and scholarly metadata. Confidence labels distinguish publication-reported numbers from independently checked measurements. Findings are appended as obtained.

## Primary extraction: Sakai et al. (2016)

The five-page primary paper was extracted with bundled ClawPDF. Tables 1–2 provide six Present-study coefficient records, now transcribed to `pingpong_data/sakai2016.json` with sample counts and standard deviations. For Re=40000, SP=1, the authors report Cd=0.419±0.009 and Cl=0.322±0.010 (n=24). At Re=90000, SP=0.5, they report Cd=0.324±0.012 and Cl=-0.005±0.018 (n=31). These are sample standard deviations, not confidence intervals. This contradicts treating lift as globally monotonic in spin; it does not establish a statistically significant negative-Magnus regime. [Sakai et al., Tables1–2](https://doi.org/10.1299/jsmemecj.2016.j2340102) (accessed 2026-11-29, primary, confidence: Medium).

The paper uses a marked Nittaku Premium 3-Star in backspin flight experiments. Its sampled coefficients can benchmark a model but are too sparse by themselves to justify an arbitrary continuous surface. Front/side measurements are retained separately rather than falsely counted as independent validation datasets. The extracted diameter exponent appears inconsistent with a table-tennis ball and must not be silently adopted.

## Source synthesis and implementation

[Conti et al.2026v2](https://arxiv.org/html/2606.28805v2) supplies explicit speed/spin flight fits in TablesI–III; this is a primary preprint, confidence Medium for faithfully transcribed numbers and Low for unreplicated broad performance claims. We implemented those fits with explicit bounds and normalization, then used the [pinned SpinDOE archive](https://github.com/cogsys-tuebingen/spindoe/tree/ebc8a9eac32e42cdbe2978767ef0134d67dfc123/data/trajectories) for train-only scale fitting and an untouched test split (accessed2026-11-29).

[Inaba2017](https://pmc.ncbi.nlm.nih.gov/articles/PMC5304273/) supplies experimental table-contact regressions, but Figure1 conflicts with its prose. We selected the visually verified figure with that discrepancy explicitly documented; confidence Low for material assignment absent an author correction. [Karasawa2021](https://doi.org/10.1299/transjsme.21-00145) supplies a rubber-covered normal restitution formula requiring actual blade flexural rigidity; it does not solve oblique spin transfer. These sources describe different balls, surfaces and apparatus and are not pooled as if measurements of one physical setup.

The detailed implementation, exact supported regimes, held-out outcomes, exclusions, unresolved racket inputs and run commands are in [docs/literature-calibration.md](../docs/literature-calibration.md). The test gain is modest and does not establish universal improvement. Source data, coefficient transfer, new calibration and independent evaluation are distinguished throughout. [Sakai et al.](https://doi.org/10.1299/jsmemecj.2016.j2340102) (accessed2026-11-29, primary, confidence: Medium).
