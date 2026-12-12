# Independent perception, estimation and return planning

The production physical-return demo uses three actual thread-pool lanes:

1. **Perception:** one image at a time, ball-pixel detection, calibrated bearings, completed observation publication.
2. **Estimation:** one private full-history observation snapshot at a time, segment-local flight fitting and incoming extrapolation. The estimator alone owns mutable segment/warm-start state.
3. **Return planning:** one private completed-estimate snapshot at a time, target-directed racket search and verification.

Perception continues while estimation and planning are busy; estimation continues while return planning is busy. The two camera streams share the perception lane; there is not one detector per camera. Each of the three lanes remains serialized. The timing-only diagnostic, which has no return-hit solver, keeps its two-lane detection/estimation-and-curve path. Native NumPy/SciPy operations can release Python's GIL, but Python-level work may contend; overlap is not a guaranteed multicore speedup.

## Handoff and queues

Only the scheduling thread publishes completed detections. Each solve gets a deep-copied history of observations already available at its dispatch time. Callback mutation cannot alter published history. Capture timestamps remain unchanged; availability timestamps include processing. Queue replay reads recorded queue membership transitions rather than subtracting theoretical arrivals from processing starts (which is inaccurate when host dispatch is delayed). Solver jobs have their own IDs and increasing observation versions, independent of detection IDs.

Only one estimation runs at a time, independently of the one running return planner. New detections mark the history dirty; multiple updates coalesce into one newest-snapshot request. With cooperative refresh enabled, an established same-segment refit may stop at a completed optimizer iteration when newer processed observations exist. It must execute at least two iterations first, and at most two consecutive interruptions are allowed before a full attempt is forced. Bootstrap and the first post-bounce fit are never interrupted. The optimizer checkpoint is unaccepted and may seed only a refit with the same accepted owner, epoch and model; the last accepted estimate remains available to planning. No fit inputs are mutated while optimization is running. Its result can remain useful until the next result is available; newer detections alone do not retroactively invalidate it. Estimates finish in dispatch order. A busy planner keeps its original snapshot unchanged; completed newer estimates replace only its pending request. When free it consumes the newest completed estimate, not a queue of stale intermediate fits. Planning cannot mutate the estimator or published estimate history. The export records `estimate_id`, source `observation_version`, `estimate_available_s`, and consumed capture IDs for each plan.

A camera-derived segmentation hold publishes a command invalidation immediately on estimation completion (plus the unchanged command/reaction delay), clears pending planning, and prevents an older in-flight planner from publishing a late stale plan. Subsequent valid segment estimates may resume planning. This does not propagate physics through a bounce. The next attempt includes the full updated history, including every frame processed during the interrupted attempt. The final dirty history is solved after the current attempt completes, even after capture stops. No new frames means no refresh requests, so the finite batch drains to a completed fit.

Every unique delivered image is retained and processed in delivery order (FIFO), even if a newer capture from that camera has already been processed. Original capture timestamps are preserved; solve snapshots include all completed observations in capture-time order. New frames never supersede pending frames, and delivery reordering is not a reason to discard an observation. Legacy `queue_policy="latest"` settings normalize to FIFO; the UI offers no lossy frame queue.

Only **solver requests** coalesce, never images or observations. Backlog can grow when perception cannot keep up and is shown honestly in the queue trace. The finite demo drains the full batch, including work finishing after the hit deadline; this preserves history but does not make late commands usable. This is not a bounded-memory indefinite-stream implementation. Any future overload/sampling policy must be explicit, not silently discard history.

## Timing and measurement boundary

Production calls `run_pipeline(..., realtime=True)` with scheduler `concurrent`. RGB images are rendered first, then replayed into the scheduler at their timestamped delivery deadlines using a monotonic wall clock. Perception, estimation and return-planning callbacks can overlap on three workers. Callback elapsed wall time, actual worker-start/dispatch delay and configured delays determine availability. Configured extra image cost occupies the perception lane; `solver_extra_ms` occupies the return-planning lane in the physical demo (the combined solver lane in the timing-only diagnostic). It is not also charged to estimation. Time spent rendering, world stepping, PNG encoding, browser/network and later playback is outside this incoming processing clock.

Thus the recorded overlap is real callback overlap, not a plot made by placing isolated runtimes on imaginary parallel lanes. It is still a prerecorded synthetic-camera experiment, not live acquisition or a hard-real-time guarantee. Shared-host interruptions can cause misses and are not hidden. Python threads do not guarantee independent core allocation.

`run_pipeline(..., realtime=False)` is the deterministic event-driven test backend. It uses callback-reported costs and does not claim measured concurrent contention. Functional physics tests explicitly select this backend and fixed costs. Exports identify `scheduler_execution.backend` and timing semantics. `worker_busy_s` is now a sum of lane occupancies, not elapsed makespan; separate `detection_busy_s`, `estimation_busy_s` and `solver_busy_s` are exported, along with completed-estimate and coalesced-planner-request counts.

`TimingConfig(scheduler="serial")` retains the old serialized virtual baseline, not a measured single-thread benchmark. Production defaults to concurrent. Worker callback errors propagate; the executor drains/shuts down before the call exits. There is no forced termination of a hung native callback.

## Unchanged scope

- Same-segment warm-starting is retained; bootstrap and first post-bounce fits remain cold. Cooperative refresh only changes when an established refit stops and which same-segment starting guess the next attempt uses.
- No adaptive hit deadline or actuator feasibility. The configured hit time and commit cutoff max(310 ms, hit time - 40 ms) remain unchanged.
- No physics, target, calibration, net or controller/world-boundary changes.
- Outgoing observation remains a passive FIFO observer after incoming work drains; full-rally pipelining is deferred.
- The physical processing timeline shows independent image, estimation and return-hit blocks; blocks within each lane do not overlap. Command/reaction timing remains separate.

Tests: `tests/test_virtual_time.py` covers actual worker overlap, snapshot isolation/causality, coalescing/final drain, lossless frame queues including reordered delivery and legacy settings, command deadlines, and worker failure/shutdown. Native physical-return and browser checks remain necessary; Docker execution must be verified separately.

## Anytime publication prototype

The opt-in physical `anytime` mode adds live worker-to-scheduler publications without completing worker jobs. Flight iterates pass numerical and segment checks; hit incumbents pass predictor fine replay. Each update preserves source provenance; separate revisions prevent superseded provisional/final results from commanding, including updates sharing one observation version. New inputs remain immutable pending snapshots. See [the anytime experiment report](reports/anytime-pipeline-20261212.md) for the limits, measured overhead and reproduction.
