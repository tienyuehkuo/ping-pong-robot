# Launch-origin yaw-local direct solver comparison

Reference: main revision 92a475111aa89eb5e1cbfee9c0e70be5f45415c5 (before this update).
Measured 2026-12-01 with the same six fixed synthetic scenario IDs: 0, 64, 128,
192, 256, 320. Each plan receives 1400 total rollout slots, five starts, a 60 s
cooperative wall allowance, identical objective scales and the same random seed.
Both contact laws are evaluated. No warm-start witness or world feedback is used.

Three variants distinguish the changes:

- old: historical world-coordinate contact/flight, impulse-aligned search basis.
- canonical_impulse: launch-origin yaw-local contact/flight/objective, retaining
  the old impulse-aligned search parameterization (experiment-only control).
- canonical_yaw: new complete yaw-local chain and yaw-local search parameters.

## Results (nontraced)

| Contact law | Variant | Median planning s | Median predicted cost | Clean returns | Clean within 10 cm |
|---|---|---:|---:|---:|---:|
| Baseline | old | 1.311 | 6.228 | 3/6 | 0/6 |
| Baseline | canonical_impulse | 1.312 | 6.228 | 3/6 | 0/6 |
| Baseline | canonical_yaw | 1.256 | 6.228 | 3/6 | 0/6 |
| Calibrated | old | 1.611 | 10.405 | 4/6 | 4/6 |
| Calibrated | canonical_impulse | 1.551 | 10.407 | 4/6 | 4/6 |
| Calibrated | canonical_yaw | 1.570 | 10.359 | 4/6 | 4/6 |

These are six paired diagnostics, not a representative success-rate estimate or
proof of a speed improvement. Timing is one sequential run, not repeated latency
statistics; a short unit-test run overlapped a portion of the experiment. Do not
compare these times directly with earlier parallel 81-shot timings. Different
coordinate parameterizations can change physical random guesses, finite-difference
roundoff, and finite-budget local minima; exact solver outputs need not match.

All six plans for each scenario finish before any independent MuJoCo execution.
The world, net, aerodynamic/contact parameters and frozen calibration are unchanged.
Clean return counts inspect actual stepped contacts and first opponent-side
landing without preceding net contact, not the collision-free predictor alone.
Position errors are scored independently from the requested velocity/spin/time.

The compact comparison-summary.json retains all 36 plan results and scalar world
outcomes. Generated full reports and convergence events remain in ignored
reports/yaw-frame/. No generated renders or trajectories are committed.

## Verification

Complete regression after implementation and review fixes: **428 passed,
7 skipped, 1 xfailed**, in 244.18 s. Native rendering ran with GLFW on an owned
Xvfb display and LIBGL_ALWAYS_SOFTWARE=1, TEST_RENDER=1. OSMesa is unavailable
on this host; Docker execution was not tested. No browser interaction code was
changed or newly accepted by this numerical update.

The shot-0 convergence probe completed for all six law/variant combinations;
all incumbent traces were monotone nonincreasing. Final fine-verified costs
agreed at approximately 1.116512248 across variants. Tracing was separate from
the nontraced timing benchmark and is not used to claim a speed improvement.

## Reproduce

    PYTHONPATH=src OPENBLAS_NUM_THREADS=1 python -m ping_pong_sim.experiments.compare_direct_frames --reference 92a4751 --output reports/yaw-frame/comparison.json
    PYTHONPATH=src OPENBLAS_NUM_THREADS=1 python -m ping_pong_sim.experiments.compare_direct_frames --reference 92a4751 --shots 0 --trace --output reports/yaw-frame/convergence.json

The optional convergence trace records best feasible coarse-predictor incumbents;
they are not fine-replay-verified until the final result. Profiling adds overhead,
so those traces are not used for speed claims. Loading historical Git source
is confined to this experiment; deployed controller imports do not require Git.
