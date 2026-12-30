# Verified paired mono vs two-view comparison

Frozen protocol: docs/multiview-comparison.md, source commit 12f8f36.
Verified 5,650 unique requested-fit rows across two independent paired runs and one stress run;
all recorded source hashes, paired input/launch hashes and stored success counts match.
One regenerated launch per scenario also matches all recorded input hashes.

All main rows below pool 200 independent launches per window/method. Windows are nested, not independent trials.
Forecast target is window end +200 ms; 1 mrad noise, 30 Hz per camera, 10% frame drops.
Errors and returned timings are conditional on an estimate being returned. All failures stay in success denominators. Accuracy hits include returned non-converged/ill-conditioned estimates; the no-explicit-not_converged counts and statuses below distinguish status flags from forecast accuracy (ill_conditioned can mask optimizer non-convergence in the old API). These are not safe-to-act rates.

## Accuracy, latency and failures

| Window ms | Method | <=10 cm /200 | Wilson95 % | Returned | Median/p95 error cm | Median/p95/p99/max fit ms (returned) | Failures |
|---|---|---|---|---|---|---|---|
| 100 | mono0_30 | 0 | 0.00–1.88 | 0 | —/— | —/—/—/— | 200 |
| 100 | mono0_60 | 4 | 0.78–5.03 | 171 | 63.31/1963.24 | 17.28/93.86/141.06/195.78 | 29 |
| 100 | mono0_matched | 0 | 0.00–1.88 | 0 | —/— | —/—/—/— | 200 |
| 100 | mono1_30 | 0 | 0.00–1.88 | 0 | —/— | —/—/—/— | 200 |
| 100 | two30 | 140 | 63.32–75.93 | 186 | 7.34/14.03 | 6.48/8.87/12.67/14.57 | 14 |
| 200 | mono0_30 | 11 | 3.10–9.58 | 169 | 37.24/215.42 | 24.40/112.28/187.48/248.54 | 31 |
| 200 | mono0_60 | 26 | 9.03–18.37 | 200 | 30.30/133.89 | 26.95/72.74/244.78/309.98 | 0 |
| 200 | mono0_matched | 15 | 4.60–12.00 | 169 | 37.17/216.16 | 16.54/71.28/203.46/262.00 | 31 |
| 200 | mono1_30 | 10 | 2.74–8.96 | 174 | 36.64/175.72 | 23.84/95.13/207.20/370.12 | 26 |
| 200 | two30 | 199 | 97.22–99.91 | 200 | 2.57/6.18 | 8.96/13.52/18.53/340.50 | 0 |
| 300 | mono0_30 | 47 | 18.16–29.84 | 200 | 19.79/63.20 | 31.56/137.25/276.70/336.63 | 0 |
| 300 | mono0_60 | 54 | 21.32–33.54 | 200 | 15.02/45.07 | 37.61/145.89/310.01/336.19 | 0 |
| 300 | mono0_matched | 38 | 14.17–25.00 | 200 | 19.33/60.76 | 25.75/128.39/214.98/250.87 | 0 |
| 300 | mono1_30 | 37 | 13.73–24.46 | 200 | 19.89/80.25 | 34.12/119.49/322.13/448.31 | 0 |
| 300 | two30 | 200 | 98.12–100.00 | 200 | 1.35/3.13 | 11.68/19.31/28.23/37.24 | 0 |
| 500 | mono0_30 | 75 | 31.09–44.39 | 200 | 15.23/56.24 | 60.82/179.18/249.71/404.46 | 0 |
| 500 | mono0_60 | 84 | 35.37–48.93 | 200 | 13.60/45.53 | 74.06/205.94/298.19/312.67 | 0 |
| 500 | mono0_matched | 72 | 29.67–42.86 | 200 | 13.55/53.11 | 60.21/213.48/267.72/322.69 | 0 |
| 500 | mono1_30 | 75 | 31.09–44.39 | 200 | 13.92/47.27 | 73.45/181.46/243.37/401.94 | 0 |
| 500 | two30 | 200 | 98.12–100.00 | 200 | 0.65/1.81 | 15.32/23.13/27.74/40.06 | 0 |

## Paired uncertainty and speed ratios

Speed ratio = old/new fit time on joint-returned cases only. Do not compute speedups from instant input rejection.
Bootstrap intervals represent launch sampling, not repeated-runtime stability. Multiple comparisons are exploratory.

| Window ms | Mono comparator | Two-view gain pp (95%) | Joint returned | Median old/new speed ratio (95%) |
|---|---|---|---|---|
| 100 | mono0_30 | 70.00 [63.50,76.50] | 0 | — [—,—] |
| 100 | mono1_30 | 70.00 [63.50,76.50] | 0 | — [—,—] |
| 100 | mono0_60 | 68.00 [61.50,74.50] | 167 | 2.84 [2.54,3.04] |
| 100 | mono0_matched | 70.00 [63.50,76.50] | 0 | — [—,—] |
| 200 | mono0_30 | 94.00 [90.50,97.00] | 169 | 2.63 [2.49,2.83] |
| 200 | mono1_30 | 94.50 [91.50,97.50] | 174 | 2.63 [2.52,2.82] |
| 200 | mono0_60 | 86.50 [81.50,91.00] | 200 | 3.12 [2.94,3.41] |
| 200 | mono0_matched | 92.00 [88.00,95.50] | 169 | 1.84 [1.73,2.01] |
| 300 | mono0_30 | 76.50 [70.50,82.50] | 200 | 2.75 [2.59,2.99] |
| 300 | mono1_30 | 81.50 [76.00,86.50] | 200 | 2.85 [2.61,3.15] |
| 300 | mono0_60 | 73.00 [67.00,79.00] | 200 | 3.20 [2.90,3.64] |
| 300 | mono0_matched | 81.00 [75.50,86.50] | 200 | 2.30 [2.02,2.50] |
| 500 | mono0_30 | 62.50 [56.00,69.50] | 200 | 3.86 [3.63,4.13] |
| 500 | mono1_30 | 62.50 [55.50,69.50] | 200 | 4.49 [4.29,4.87] |
| 500 | mono0_60 | 58.00 [51.50,65.00] | 200 | 4.92 [4.60,5.44] |
| 500 | mono0_matched | 64.00 [57.50,70.50] | 200 | 3.79 [3.44,4.46] |

## Independent replication counts

| Window ms | Method | Seed20261231 /100 | Seed20270101 /100 |
|---|---|---|---|
| 100 | mono0_30 | 0 | 0 |
| 100 | mono0_60 | 2 | 2 |
| 100 | mono0_matched | 0 | 0 |
| 100 | mono1_30 | 0 | 0 |
| 100 | two30 | 67 | 73 |
| 200 | mono0_30 | 4 | 7 |
| 200 | mono0_60 | 10 | 16 |
| 200 | mono0_matched | 6 | 9 |
| 200 | mono1_30 | 4 | 6 |
| 200 | two30 | 99 | 100 |
| 300 | mono0_30 | 19 | 28 |
| 300 | mono0_60 | 20 | 34 |
| 300 | mono0_matched | 16 | 22 |
| 300 | mono1_30 | 12 | 25 |
| 300 | two30 | 100 | 100 |
| 500 | mono0_30 | 32 | 43 |
| 500 | mono0_60 | 36 | 48 |
| 500 | mono0_matched | 33 | 39 |
| 500 | mono1_30 | 34 | 41 |
| 500 | two30 | 100 | 100 |

## Spin, convergence and per-frame compute budget

33.3 ms is one 30 Hz frame interval, not a user-agreed robot deadline. It excludes camera processing/planning/motion.

| Window ms | Method | Accurate AND fit<=33.3ms /200 | Accurate, no explicit not_converged /200 | Median/p95 spin error rad/s | Median nfev | Status counts |
|---|---|---|---|---|---|---|
| 100 | mono0_30 | 0 | 0 | —/— | — | {"failed": 200} |
| 100 | mono0_60 | 4 | 4 | 149.63/207.75 | 14.00 | {"failed": 29, "ill_conditioned": 11, "weak_spin": 160} |
| 100 | mono0_matched | 0 | 0 | —/— | — | {"failed": 200} |
| 100 | mono1_30 | 0 | 0 | —/— | — | {"failed": 200} |
| 100 | two30 | 140 | 140 | 134.17/200.01 | 5.00 | {"failed": 14, "ill_conditioned": 30, "weak_spin": 156} |
| 200 | mono0_30 | 11 | 11 | 139.54/203.97 | 19.00 | {"failed": 31, "weak_spin": 169} |
| 200 | mono0_60 | 18 | 26 | 137.49/200.28 | 21.50 | {"weak_spin": 200} |
| 200 | mono0_matched | 15 | 15 | 138.56/203.77 | 11.00 | {"failed": 31, "not_converged": 3, "weak_spin": 166} |
| 200 | mono1_30 | 9 | 10 | 139.43/205.55 | 19.00 | {"failed": 26, "weak_spin": 174} |
| 200 | two30 | 198 | 199 | 81.93/145.20 | 5.00 | {"weak_spin": 200} |
| 300 | mono0_30 | 31 | 47 | 123.44/190.03 | 24.00 | {"not_converged": 2, "weak_spin": 198} |
| 300 | mono0_60 | 25 | 54 | 115.30/185.96 | 27.50 | {"not_converged": 2, "weak_spin": 198} |
| 300 | mono0_matched | 25 | 38 | 123.08/192.76 | 15.00 | {"not_converged": 6, "weak_spin": 194} |
| 300 | mono1_30 | 19 | 37 | 120.64/188.24 | 25.00 | {"not_converged": 3, "weak_spin": 197} |
| 300 | two30 | 199 | 200 | 53.43/134.22 | 6.00 | {"ok": 37, "weak_spin": 163} |
| 500 | mono0_30 | 7 | 75 | 69.94/151.45 | 39.00 | {"not_converged": 1, "ok": 53, "weak_spin": 146} |
| 500 | mono0_60 | 6 | 84 | 55.93/127.00 | 47.50 | {"not_converged": 2, "ok": 107, "weak_spin": 91} |
| 500 | mono0_matched | 14 | 71 | 69.14/146.85 | 26.50 | {"not_converged": 8, "ok": 59, "weak_spin": 133} |
| 500 | mono1_30 | 2 | 75 | 68.97/150.64 | 45.00 | {"ok": 47, "weak_spin": 153} |
| 500 | two30 | 199 | 200 | 15.52/53.07 | 7.00 | {"ok": 199, "weak_spin": 1} |

## Two-view sensitivity (50 launches per condition)

Same launches/random variates across scenarios, no retuning. Hypothetical errors, not measured calibration tolerance.

| Scenario | Window ms | <=10 cm /50 | Median/p95 error cm (returned) | Median/p95 fit ms (returned) | Failures |
|---|---|---|---|---|---|
| baseline12cm | 100 | 7 | 30.20/70.46 | 8.55/14.77 | 3 |
| baseline12cm | 200 | 33 | 7.27/16.62 | 10.12/17.34 | 0 |
| baseline12cm | 300 | 46 | 3.38/11.12 | 12.07/21.70 | 0 |
| baseline40cm | 100 | 21 | 10.65/21.00 | 7.24/10.61 | 3 |
| baseline40cm | 200 | 50 | 3.39/6.81 | 9.28/13.74 | 0 |
| baseline40cm | 300 | 50 | 2.01/4.71 | 11.66/17.05 | 0 |
| clock1ms | 100 | 40 | 7.41/13.18 | 6.70/8.86 | 3 |
| clock1ms | 200 | 50 | 2.75/4.32 | 9.05/12.29 | 0 |
| clock1ms | 300 | 50 | 1.83/3.89 | 11.94/15.81 | 0 |
| clock5ms | 100 | 33 | 8.90/13.70 | 6.86/10.43 | 3 |
| clock5ms | 200 | 50 | 3.80/6.08 | 8.93/13.11 | 0 |
| clock5ms | 300 | 50 | 3.28/6.70 | 12.09/18.18 | 0 |
| correlated08 | 100 | 45 | 6.05/9.50 | 6.34/9.69 | 3 |
| correlated08 | 200 | 50 | 1.96/4.04 | 8.74/12.86 | 0 |
| correlated08 | 300 | 50 | 1.50/3.20 | 11.31/16.02 | 0 |
| drag10pct | 100 | 40 | 7.10/13.32 | 6.89/9.25 | 3 |
| drag10pct | 200 | 50 | 3.24/5.36 | 9.02/12.00 | 0 |
| drag10pct | 300 | 50 | 2.55/4.68 | 11.45/18.50 | 0 |
| lift10pct | 100 | 34 | 7.53/13.85 | 6.43/8.69 | 3 |
| lift10pct | 200 | 50 | 2.42/4.53 | 8.84/11.37 | 0 |
| lift10pct | 300 | 50 | 1.78/3.77 | 11.42/18.78 | 0 |
| nominal | 100 | 41 | 7.35/13.20 | 7.17/10.05 | 3 |
| nominal | 200 | 50 | 2.39/4.41 | 9.32/12.06 | 0 |
| nominal | 300 | 50 | 1.71/3.61 | 11.41/15.02 | 0 |
| position1cm | 100 | 39 | 7.80/12.90 | 6.52/8.95 | 3 |
| position1cm | 200 | 50 | 2.63/4.53 | 8.85/13.33 | 0 |
| position1cm | 300 | 50 | 1.76/3.59 | 11.71/18.88 | 0 |
| yaw1mrad | 100 | 41 | 7.20/13.15 | 6.53/8.90 | 3 |
| yaw1mrad | 200 | 50 | 2.32/4.35 | 8.95/12.86 | 0 |
| yaw1mrad | 300 | 50 | 1.70/3.60 | 11.76/18.99 | 0 |
| yaw5mrad | 100 | 41 | 6.79/13.14 | 6.53/9.18 | 3 |
| yaw5mrad | 200 | 50 | 2.50/4.37 | 9.04/12.94 | 0 |
| yaw5mrad | 300 | 50 | 1.69/3.63 | 11.62/19.52 | 0 |

## Main-run exception reasons

- mono0_30: 231: at least five finite (theta, phi, timestamp) observations required
- mono0_60: 24: at least five finite (theta, phi, timestamp) observations required
- mono0_60: 5: fit does not place observations on positive-range rays
- mono0_matched: 231: at least five finite (theta, phi, timestamp) observations required
- mono1_30: 226: at least five finite (theta, phi, timestamp) observations required
- two30: 14: each stream needs >=2 finite theta/phi/time rows with increasing timestamps

## Interpretation limits

- A complete-package comparison, not isolated triangulation complexity: old solver has nonlinear initialization, bounds and two fitting stages; new uses a joint linear seed and one unbounded Gaussian stage. The mono0_matched ablation reduces, not eliminates, this confounding.
- Both solver families use aerodynamic drag, Magnus lift and spin decay, with the same explicit sigma100 spin prior. Broad spin remains difficult; position accuracy does not certify outgoing spin control.
- At 100 ms a 30 Hz monocular stream has fewer than the five rows required by the old API. Its refusal is a minimum-input issue, not a timed optimizer defeat.
- Nominal baseline is 1.2 m, much wider than a phone stereo baseline. Small-baseline sensitivity must inform hardware design.
- Synthetic collision-free paths, exact nominal calibration, no field-of-view, motion blur, occlusion, rolling shutter, outliers, detector processing or arm motion. Real-time smartphone performance is untested.
- Fixed windows are collection budgets, not computation times; a 200 ms window plus fitting still consumes >200 ms before planning/motion. Unknown clock offsets are not estimated.
- Local rank/status diagnostics are not calibrated forecast uncertainty; ill_conditioned forecasts may score well by chance. A returned forecast is not a safe-to-act certificate.
- No source changes, solver selection or retuning between independent runs. Raw run artifacts remain local under reports/.
