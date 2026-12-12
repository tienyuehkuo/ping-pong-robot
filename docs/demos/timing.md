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

## Experimental anytime pipeline

In the physical-return demo, select **Anytime pipeline → Experimental best-so-far updates** with restart-only refresh disabled. This enables provisional, quality-checked flight estimates and predictor-feasible return-hit candidates while each worker continues its current solve. Same-segment hit solutions are revalidated as warm starts on the next fit; superseded outputs are rejected. Snapshots remain immutable and every delivered observation is retained. This is a bounded first prototype, not instantaneous mid-solve input replacement or proven improved deadline performance. The [architecture and measured report](../reports/anytime-pipeline-20261212.md) explains the current validation overhead and reproduction commands.
