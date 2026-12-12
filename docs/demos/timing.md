# Virtual-real-time RGB timing demo

**Scheduling update (2026-12-12):** the physical-return demo uses independent perception, flight-estimation and return-planning lanes. Planning consumes a private estimate snapshot; estimation continues while planning is busy. The timing-only diagnostic still uses perception and a combined estimation/curve lane. See [current scheduling and timing semantics](../concurrent-scheduling.md). This supersedes serialized-worker descriptions below; older verification sections are historical. Warm-starting, fixed hit/commit policy and physics are unchanged.

**Point-only diagnostic baseline. For camera-driven physical racket contact and
outgoing observations, use [the closed-loop demo](closed-loop.md), port8776.**

From the repository root with Docker running:

```sh
docker compose up --build
```

Open **http://localhost:8776/lab/timing/**. Stop with Ctrl+C, then
```sh
docker compose down
```

The service is localhost-only, uses CPU OSMesa and a non-root user, and needs no
GPU. Build installs a wheel and runs native regression tests outside the source
checkout. First generation can take seconds; its duration is not sensor latency.
Shared mutable batch is for one local user, not public deployment. Container
build/run, macOS/Windows/ARM performance and hardware deadlines are unverified
on the development host because Docker is unavailable there.

## What this milestone demonstrates

Two real native MuJoCo table-camera RGB streams feed the existing orange-ball
component detector and calibrated two-view estimator. A **discrete-event virtual
clock** models 30 Hz capture schedules, delivery/jitter, separate perception and estimation/planning
workers, queued images, command delay and a fixed reaction delay. Simulation
stepping/rendering may run slower than real time, without slowing the modeled
ball or making computation artificially free.

Side-by-side native table views share time and camera framing:
- Cyan: contact point predicted at the actual fixed hit deadline.
- Pink: deliberately delay-ignored baseline using the same causal fit and command
  activation, but wrongly treating the latest observation as the current state.
- Yellow: independently simulated actual trajectory, including future points,
  for diagnostic display only, NEVER detector/estimator/controller input.
- Colored sphere: latest activated ideal contact-point command, not a physically
  executed racket. No marker appears before the command becomes effective.

This is a **timing-only ideal point-interception test**. Racket reachability,
velocity/acceleration limits and physical movement are excluded. It does NOT
execute racket collision, solve a return-flight target, or validate a returned
ball landing. At the deadline the ball is not teleported or redirected. Those
are separate integration steps; contact-point error is not return success.

## Timing semantics

All modeled times are seconds from the launch epoch; per-stage controls are ms.
A positive +1 s offset is used only for the existing estimator's timestamp API.
Known observer clock offsets are applied exactly once. Arrival uses capture time
plus configured delivery and seeded uniform jitter, clamped only to avoid arrival
before capture. Jitter may reorder frames; stale frames are discarded, not given
invented arrival timestamps.

Every detection is charged its measured wall-clock duration 1:1 plus extra image
latency. Each eligible solve is charged its measured estimator **and planning
curve generation** wall time 1:1 plus extra solver latency. Future captures are
inaccessible to those callbacks. Observations become available only when their
detection completes; a solve snapshots only completed detections. Its result is
unavailable until solve completion. Command effect adds command + fixed reaction
delay. Activation after the deadline is expired and cannot rescue the hit.

A perception lane processes images while the estimation/planning lane is busy.
New observations coalesce into the next solver snapshot; running inputs never change.
Every unique delivered frame is processed in arrival FIFO order; legacy `latest`
settings normalize to FIFO. Frames cannot silently be replaced or reused with new
timestamps. Queues are bounded by the finite capture batch.
No hard-real-time guarantee follows from the measured times, especially on a
shared host. Different runs can have different computation durations and plans.

Both policies share the same arrivals, drops, detections, fits and activation
times, so the comparison isolates timestamp compensation, not two independent
algorithms. If the latest capture was at c and command is effective at e, the
ignored baseline samples the fitted curve at T-(e-c), rather than T. If that
falls outside the precomputed curve, its point is unavailable. The curve is
computed inside the charged solve; dispatch/interpolation overhead is explicitly
modeled zero for both policies. No simulator rollout is used for planning.

Excluded from latency: native physics stepping, synthetic image rendering,
image degradation, PNG encoding, web transfer, UI playback, diagnostic rendering
and scoring. Measured wall time includes host interruptions; calling-thread CPU time
is exported for diagnosis, but is NOT substituted for wall time. Synthetic image
exposure/rolling shutter are not modeled. Camera delivery can represent an
aggregate acquisition/transport delay; this is not measured hardware latency.

## Flight-estimator initialization

The physical-return pipeline initializes from the earliest identifiable observation
prefix, then updates the fit as safe observations arrive. There is no maximum
bootstrap capture-time span: sparse/asynchronous cameras must not deadlock merely
because collecting four observations per camera takes more than 130 ms.

The physical-return tracker warm-starts each segment refit from that segment’s
previous accepted position, velocity and spin. Bootstrap and the first post-bounce
fit start fresh; no estimate is shared between rallies. A changed earliest epoch
(e.g. a delayed old image), changed aerodynamic model or invalid prior fit uses a
fresh linear seed. The warm start changes initialization only, not the residual,
spin regularization or retained observations. A warm fit rejected by existing
quality checks is retried once cold, with both attempts charged to measured solve
time. Exports include `estimator.evaluations.initialization` and fallback/retry
reasons. Evaluation counts describe the returned optimizer run, not an exception
that prevented an earlier attempt from returning. Other direct `estimate` callers
remain cold unless they pass `initial_estimate`.

The existing minimum of four valid observations per camera, 35 ms minimum temporal
span, fit-quality checks, and possible-impact overlap guard remain. Pre/post-bounce
segmentation and quarantine are unchanged; this is not a bounce-model upgrade.
The exported table-hit evidence includes `bootstrap.reason`, per-camera counts,
and capture span. Reasons distinguish insufficient observations, insufficient
temporal span, rejected fits, impact overlap, and completed initialization. Fit
rejection errors are exported rather than silently discarded. An initialized fit
is not by itself proof that a physical hit is possible or that its command is timely.

## Controls and exports

Adjust delivery, jitter, extra image/solver cost, command and fixed reaction
latency, 320–450 ms contact deadline, history-preserving FIFO queues, eight flight families,
direction, seed and image stresses. Re-generate after changing latency controls.
Pause, scrub, replay and change playback speed without changing the experiment.
Camera panels show the most recent **delivered** image, not privileged current
RGB. Export includes captures, actual arrivals, measured stage durations, starts,
completions, consumed capture IDs, backlog, expired commands, activated plans and
post-deadline work. Trace results after the deadline cannot affect earlier frames.

No-ball images have no contact accuracy score; orange clutter remains a known
false-positive problem. weak_spin/convergence does not establish ball identity.
Fixed deadline/point interception does not establish collision, reachability,
correct spin or robust real-camera tracking. No successful cases are resampled.

Native launch (project installed; OSMesa available):

```sh
MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 OPENBLAS_NUM_THREADS=1 \
python -m ping_pong_sim.demos.timing_demo --port 8775
```

## Warm-start comparison

Run identical observation-prefix replays (without rendering or world-state input):

```sh
python -m ping_pong_sim.experiments.warm_start_audit \
  --input tests/fixtures/bootstrap-case22.json \
  --output results/warm-start-case22.json --repeats 5
```

The audit alternates warm/cold order and reports optimizer work, measured fit wall
time and prediction differences. Small or mixed timing changes are not a general
throughput guarantee. See `docs/reports/warm-start-20261212.md`.

## Development verification (2026-12-08)

Installed-wheel tests run outside the checkout: **61 passed**, including native
rendering, causal scheduling, estimator/detector regressions and HTTP validation.
Chromium acceptance passed animation, delivered-image causality, playback controls,
JSON export, charged computation, latest drops, FIFO backlog, deadline expiry
and no-ball/no-plan checks. This verifies the native application, not Docker.
See `docs/reports/virtual-time-20261208.md` for the frozen timing audit.

The original RGB and old/new solver demos remain unchanged on their own ports.

## Experimental iteration-boundary refresh

The physical-return demo has a **Flight estimator** selector: **Finish then refit** (default), or **Experimental refresh on new observations**. It is also available through `TimingConfig(estimator_refresh=True)` and the demo query `estimator_refresh=true`. Shared Lab configuration and timing exports preserve this choice. The timing-only/camera experiments and serial baseline do not run cooperative refresh.

An established refit may stop after at least two completed optimizer iterations when a newer frame has finished processing. Its unaccepted trust-region iterate seeds the next fit against all available same-segment observations; the last accepted estimate remains available to return planning. At most two consecutive interruptions are allowed before a complete attempt is forced. The whole initial bootstrap update and the first post-bounce fit are protected. Checkpoints are dropped when the accepted owner, epoch or model changes. Objective, acceptance tests, impact gates, physics and deadlines are unchanged.

This is default-off because small recorded comparisons do not establish a general benefit: fewer published accepted estimates and longer update gaps can outweigh saved work. It uses the native SciPy least-squares callback (SciPy >=1.16, not a custom optimizer); interruption waits for an iteration boundary and is not a hard-time-budget guarantee. Interrupted work is charged and exported in `jobs[].refresh`, scheduler counters and estimation timing blocks.

Reproduce the recorded-bearing comparison (no world-state input or return search):

```sh
python -m ping_pong_sim.experiments.estimator_refresh_audit --input tests/fixtures/bootstrap-case22.json --output results/estimator-refresh/comparison.json --repeats 5
```

Use `--iteration-delay-ms 10` only for an explicitly artificial per-iteration stress test applied equally to both policies. Native full-demo audit: `python -m ping_pong_sim.experiments.planning_lane_audit --estimator-policy refresh --output results/estimator-refresh/native.json` (or `--estimator-policy finish`). Native rendering must be configured. See [comparison report](../reports/estimator-refresh-20261212.md).

## Experimental simple rail loops

In the physical-return page select **Simple rail loops → Experimental one-iteration work units** (default off). Alternatively call make_batch with TimingConfig(rail_loops=True) and physical=True, or pass **rail_loops=true** to the physical-return generate API. The shared Lab persists the selector. This mode requires concurrent physical-return lanes and is mutually exclusive with anytime and estimator_refresh; it does not change the default or callback-based anytime experiment.

- **Frame rail:** unchanged lossless delivered-frame FIFO; every unique detection remains in full capture-time-sorted history. Only redundant solver requests coalesce.
- **Flight rail:** after trusted bootstrap, each work unit runs at most one public SciPy least-squares iteration (12 residual evaluations maximum). The accepted numerical iterate is retained as an immutable checkpoint. The scheduler supplies the newest complete immutable observation history before the next unit, including frames delivered while the old unit ran. Checkpoint epoch/model and completed segment-owner identity must still match. Same-snapshot objective comparisons include the same explicit spin prior; no cross-snapshot objective comparison is claimed.
- **Trust:** bootstrap and the first post-bounce fit still complete normally, with their existing finite solve budgets. Provisional fits pass positive-range, rank, angular, segment-purity and impact checks but remain not_converged with optimizer_converged=false. They never replace TableHitDetector.prefit/postfit or transfer completed segment ownership. Independently validated pre-flight iterates update a separate live tracking estimate and its predicted impact window, so new observations are not gated against an obsolete bootstrap. Predicted windows still quarantine observations; reaching a window issues a hold before numerical slicing. Without a predicted window, disagreement holds old hit plans while refitting and can recover only after a candidate passes every retained ray, fit-quality and impact-overlap check. An unfinished step with no such disagreement may preserve a still-valid previous plan. Only a usable publication needs the 451-point policy curve; a rejected pending iterate generates no curve.
- **Return rail:** ReturnStepSession.step runs one public SLSQP iteration (32 evaluations, one start), retaining its best same-source feasible surface. Each new flight fit revalidates the surface through the current contact model and fine free-flight replay before it can publish. The newest fit is adopted at the next unit; no stale launch/arrival values or cross-fit objective comparisons are reused. A segment/hold change clears the incumbent. Predictor-feasible contact is not target accuracy, world contact, or a successful return.
- **Continuation:** both optimizers warm-start **x only**. Trust-region radius, Jacobian factorization and SLSQP Hessian/internal state are not retained. Validation, fine replay and path construction remain real charged work; numerical iteration count is not a wall-time guarantee. This is not full native optimizer continuation or a demonstrated speedup.
- **Bounds:** at most 16 steps per input and 128 per lane per batch; convergence/target satisfaction stops same-input continuation. No new numerical unit starts once command plus reaction cannot finish by the configured hit deadline. In-flight work and the entire frame FIFO still drain and keep their real elapsed charges. The 40 ms stroke-commit buffer is unchanged, so a command before the hit deadline can still be too late to commit.

Exports identify execution.rail_loops, jobs[].rail_step/source_revision/optimizer_iterations, source revisions in timing traces, and rejected_candidate for solutions superseded before publication. A superseded surface is revalidated on the newest fit in the next return work unit, never silently relabeled. metrics.superseded_solutions, rail_budget_stops and rail_deadline_stops expose starvation/budget/deadline losses. Frequent source changes may still starve all commands; compare committed plans and physical outcomes, not provisional counts alone. Browser animation/native physical improvement are not established by the focused unit tests.

Focused regressions: python -m pytest -q tests/test_rail_loops.py tests/test_anytime_pipeline.py tests/test_anytime_estimation.py tests/test_anytime_return.py tests/test_estimation_refresh.py tests/test_detection_process.py.

### Experimental detection process lane

For the physical-return RGB demo, enable **Simple rail loops** and **Protect detection** (or use `TimingConfig(rail_loops=True, protect_detection=True)` / query `protect_detection=true`). This uses one persistent spawn-context detector process; it prewarms before the scheduler epoch. Export `scheduler_execution.protect_detection` reports `backend`, `enabled`, `worker_pid`, `startup_excluded_s`, actual `affinity_cpus` when supported, and `worker_threadpool_limit` (1 via the declared threadpoolctl dependency). Detection jobs expose `detector_worker_pid` and `detector_ipc_wall_s`; the latter is parent dispatch-to-completion wall time (including queueing, serialization, and worker time), not pure IPC. The detector returns measured worker wall/CPU in its observation. Startup is separate and not charged as steady-state detection; per-frame end-to-end wall remains included in scheduler completion.

Affinity is best-effort and worker-local: where supported and at least two CPUs are allowed, the detector worker pins itself to one allowed CPU; otherwise no affinity isolation is claimed. Numerical worker threads temporarily use the other allowed CPUs and restore their original affinity after each job; failures are exported per job. This separates application workers but does not reserve host capacity, and cgroup quotas can still constrain both lanes. No parent/main-thread affinity mutation is performed. Numerical-library limits use application startup settings rather than process-global changes after import. The Dockerfile already sets `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1`; set these before launching native Python too. `numerical_thread_environment` records the settings and `numerical_threadpool_limit` is null if all three are not set to 1. The detector worker independently limits its own loaded native libraries with threadpoolctl. No parent-process runtime library-limit mutation is performed. A process failure propagates; there is no silent thread fallback. The generic scheduler accepts only spawn-picklable detector callables when this option is active.

This mode is default-off and requires the physical concurrent rail-loop path. While frames are queued, the scheduler defers new numerical steps, retaining latest pending inputs; each numerical rail gets an allowance after every four completed detections (and an initial allowance) to avoid complete starvation. A busy detector without queued frames is not a reason to stop overlap. Deferred work resumes when backlog clears or an allowance opens; in-flight steps are not forcibly canceled. Exports include `numerical_backlog_deferrals`, `numerical_backlog_allowances`, numerical affinity and library limits. These are scheduling controls, not a throughput/speedup or accuracy guarantee. Cold process startup is measured separately; inputs must begin after prewarming to achieve the reported steady-state timing.

## Rail handoff markers

On the physical-return processing plot, downward **blue arrows** mark processed observations entering the flight-estimation input history; **green arrows** mark accepted estimator updates entering the return-hit input mailbox. Hover for the exact scheduler availability time in milliseconds and source job. Dashed arrows are safety-hold messages; future arrows are faint during playback/scrubbing. These are input-availability times, not the downstream worker start or a promise that every coalesced update will be solved. Rejected stale publications do not produce a handoff arrow. The timing export includes the underlying `handoffs` records.

## Experimental persistent worker rails

**Measured verdict: keep this off by default.** The [architecture and eight-run native comparison](../reports/persistent-rails-20261212.md) recorded no committed swings in four persistent runs versus three contacts in four slice runs. Neither mode met the physical target tolerance. This is a negative experiment, not a recommended replacement.

On the physical-return page, choose **Persistent worker rails** (default off). This is separate from **Simple rail loops**: it runs one uninterrupted public SciPy `least_squares` flight fit and one full public SLSQP return search per immutable source snapshot. Existing validated detector callbacks and feasible-plan callbacks publish improvements while the worker remains inside that call. Callback publications do not complete or resubmit that job. A worker consumes the newest pending immutable successor only after its current call ends; intermediate solver requests may coalesce, but the camera-observation FIFO is lossless and retained history remains causal. Newer sources cause a fresh solve because the objective changed; there is no restart per numerical iteration.

Each numerical lane is submitted once to a worker-owned mailbox loop; after an objective completes, that worker blocks for the next immutable successor instead of the scheduler submitting a fresh task. New inputs coalesce solver requests only; every delivered image/observation remains in FIFO history. Within each objective, the optimizer is one uninterrupted public SciPy call and callbacks publish validated provisional results without ending it. Flight least-squares checks at its public iteration callback; return SLSQP uses the existing domain budget guard at objective-evaluation boundaries (not private SciPy hooks). While protected detection drains queued/in-flight frames, the same worker blocks at the boundary and resumes the same solve; newer completed input or the physical deadline ends stale/late work at the next supported boundary. Bootstrap/first segment ownership fits are not preempted. Stale-source estimates/plans are rejected while explicit impact/bounce holds remain publishable. Across changed objectives no SciPy internal optimizer state is preserved (trust-region/Jacobian or SLSQP approximation); only existing accepted fit/feasible-candidate data may be reused through existing validation paths. This is not a custom optimizer or resumable SciPy state. Results remain subject to camera-only controller boundaries, physical deadline and 40 ms commitment rules. Protect detection may be combined with either rail mode. The default configuration and the `rail_loops` implementation are unchanged. This opt-in is not a wall-time guarantee or demonstrated speedup; native visual acceptance remains separate.

## Experimental anytime pipeline

In the physical-return demo, select **Anytime pipeline → Experimental best-so-far updates** with restart-only refresh disabled. This enables provisional, quality-checked flight estimates and predictor-feasible return-hit candidates while each worker continues its current solve. Same-segment hit solutions are revalidated as warm starts on the next fit; superseded outputs are rejected. Snapshots remain immutable and every delivered observation is retained. This is a bounded first prototype, not instantaneous mid-solve input replacement or proven improved deadline performance. The [architecture and measured report](../reports/anytime-pipeline-20261212.md) explains the current validation overhead and reproduction commands.
