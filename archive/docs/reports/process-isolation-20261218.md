# Process-isolated physical-return scheduling — 2026-12-18

## Change and preserved behavior

Based on main 2b84f35. Normal physical-return mode now runs detection, flight
estimation and return-hit planning in three persistent spawn processes. Each
worker constructs its own callbacks once and limits loaded BLAS/OpenMP pools to
one thread. With four or more allowed Linux CPUs, each lane has disjoint CPU
affinity; macOS and smaller CPU sets are OS-scheduled. This is not an exclusive
CPU reservation or a guarantee under a shared-host/cgroup CPU quota.

The estimator retains table-hit ownership and previous accepted fits across
jobs. The planner still finishes one immutable completed-estimate snapshot,
then takes the newest completed pending estimate. All delivered images remain
FIFO; only solver requests coalesce. No physics, solver algorithm, numerical
verification, target, command/reaction delay, commit time or research flags were
changed. The timing-only diagnostic and opt-in experimental modes remain threaded.

Workers warm before prerecorded capture replay. Startup cost is reported
separately (about 0.79–0.86 s in these trials) and included in offline generation
time. Per-job serialization/IPC and result receipt count toward availability.
No new estimator/planner work is silently discarded after the deadline; the
finite history continues to drain. Physical metrics now explicitly distinguish
plans usable at commit from plans completed after commit.

## Paired contention evidence

Four CPUs allowed, no cgroup CPU bandwidth quota, Linux, Python 3.13,
NumPy 2.5.5, SciPy 1.18.1, MuJoCo 3.3.7, threadpoolctl 3.8.0.
Three paired trials, alternating backend order. Both parent and worker numerical
pools were limited to one for a fair comparison. Raw local results:
reports/process-isolation/contention.json (generated, ignored).

Input: 17 synthetic 640×480 RGB images made by projecting the recorded case-22
bearing fixture to orange squares. The unchanged production detector,
TableHitDetector flight estimator, direct-contact planner and fine replay ran
on the resulting images. Recorded rows/world truth were never controller inputs.
This is controller scheduling evidence, **not native MuJoCo rendering or a
physical return success-rate measurement**.

Per-run callback p95, milliseconds:

| Stage | Threaded runs | Process-isolated runs |
|---|---|---|
| Image detection | 60.2 / 69.1 / 65.8 | 11.4 / 8.8 / 6.7 |
| Nonempty flight estimation | 110.2 / 90.2 / 87.2 | 54.6 / 24.7 / 26.9 |
| Return-hit solving | 138.4 / 116.5 / 112.5 | 110.7 / 85.4 / 88.0 |

Single-lane callback baselines: detection median 3.0 ms, p95 5.3 ms;
flight estimation median 14.1 ms, p95 38.7 ms; return solving median 79.3 ms,
p95 88.1 ms. These are small samples with different available fit prefixes;
they are not identical-fit statistical confidence intervals.

Both backends retained all 17 images and produced one fine-replay target-reaching
plan effective before the 410 ms physical commit cutoff in every trial (3/3
runs/backend). This study establishes reduced upstream tail latency on this
fixture; it does not establish improved general return success rates.

Reproduce from an installed checkout:

    python -m ping_pong_sim.experiments.pipeline_contention \
      --fixture tests/fixtures/bootstrap-case22.json --trials 3

## Verification boundaries

Final focused regression run: **43 passed, 4 skipped**. Full regression run:
**1085 passed, 23 skipped, 1 xfailed, 1 failed** in 563.52 s. The sole
failure, test_direct_frame_experiment.py::test_three_way_experiment_plans_before_any_execution,
was reproduced independently on a clean main 2b84f35 worktree: the historical
reference solver rejects the on_feasible_candidate keyword. That pre-existing
experiment/test was left unchanged. No existing tests/verifiers were modified.
The built wheel contains the new worker/factory/benchmark modules, pip check
reports no broken requirements, and git diff --check passes.

New process tests exercise real CPU-bound overlap, separate PIDs, persisted
state, immutable snapshots, FIFO drain, propagated worker failures and cleanup,
actual RGB detection, recorded-observation estimation warm starts, and actual
return planning through spawn/IPC. Generic virtual and threaded tests remain.

Native MuJoCo rendering/browser playback and Docker execution were not run for
this change: this development host lacks libOSMesa and browser tooling, and
privileged dependency installation is unavailable. The Mac VM separately lacks
a compatible CGL pixel format; this scheduling change does not fix its graphics
or nested-virtualization limitations. The historical browser concurrency verifier
asserts a threaded backend and is not proof of acceptance for the new backend;
it has not been weakened or relabeled to pass.
