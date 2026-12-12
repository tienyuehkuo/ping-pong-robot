# Concurrent perception and estimation/planning

The production timing and physical-return demos now use two actual thread-pool lanes:

1. **Perception:** one image at a time, ball-pixel detection, calibrated bearings, completed observation publication.
2. **Estimation/planning:** one private observation snapshot at a time, flight fitting, incoming extrapolation, target-directed racket search and verification.

Perception continues while fitting/planning is busy. The two camera streams share the perception lane; there is not one detector per camera. Estimation and racket planning remain sequential within their lane. Native NumPy/SciPy operations can release Python's GIL, but Python-level work may contend; overlap is not a guaranteed multicore speedup.

## Handoff and queues

Only the scheduling thread publishes completed detections. Each solve gets a deep-copied history of observations already available at its dispatch time. Callback mutation cannot alter published history. Capture timestamps remain unchanged; availability timestamps include processing. Queue replay reads recorded queue membership transitions rather than subtracting theoretical arrivals from processing starts (which is inaccurate when host dispatch is delayed). Solver jobs have their own IDs and increasing observation versions, independent of detection IDs.

Only one solve runs at a time. New detections mark the history dirty; multiple updates coalesce into one newest-snapshot request. The running solve is not repeatedly canceled. Its result can remain useful until the next result is available; newer detections alone do not retroactively invalidate it. Results finish in dispatch order, so an older solve cannot overwrite a newer result. The final dirty history is solved after the current solve completes, even after capture stops.

Every unique delivered image is retained and processed in delivery order (FIFO), even if a newer capture from that camera has already been processed. Original capture timestamps are preserved; solve snapshots include all completed observations in capture-time order. New frames never supersede pending frames, and delivery reordering is not a reason to discard an observation. Legacy `queue_policy="latest"` settings normalize to FIFO; the UI offers no lossy frame queue.

Only **solver requests** coalesce, never images or observations. Backlog can grow when perception cannot keep up and is shown honestly in the queue trace. The finite demo drains the full batch, including work finishing after the hit deadline; this preserves history but does not make late commands usable. This is not a bounded-memory indefinite-stream implementation. Any future overload/sampling policy must be explicit, not silently discard history.

## Timing and measurement boundary

Production calls `run_pipeline(..., realtime=True)` with scheduler `concurrent`. RGB images are rendered first, then replayed into the scheduler at their timestamped delivery deadlines using a monotonic wall clock. Perception and solve callbacks actually overlap on two workers. Callback elapsed wall time, actual worker-start/dispatch delay and configured delays determine availability. Configured extra image/solve cost occupies its modeled lane until that delay expires. Time spent rendering, world stepping, PNG encoding, browser/network and later playback is outside this incoming processing clock.

Thus the recorded overlap is real callback overlap, not a plot made by placing isolated runtimes on imaginary parallel lanes. It is still a prerecorded synthetic-camera experiment, not live acquisition or a hard-real-time guarantee. Shared-host interruptions can cause misses and are not hidden. Python threads do not guarantee independent core allocation.

`run_pipeline(..., realtime=False)` is the deterministic event-driven test backend. It uses callback-reported costs and does not claim measured concurrent contention. Functional physics tests explicitly select this backend and fixed costs. Exports identify `scheduler_execution.backend` and timing semantics. `worker_busy_s` is now a sum of both lane occupancies, not elapsed makespan; separate `detection_busy_s` and `solver_busy_s` are exported.

`TimingConfig(scheduler="serial")` retains the old serialized virtual baseline, not a measured single-thread benchmark. Production defaults to concurrent. Worker callback errors propagate; the executor drains/shuts down before the call exits. There is no forced termination of a hung native callback.

## Unchanged scope

- No warm-starting: the incoming estimator initialization is unchanged.
- No adaptive hit deadline or actuator feasibility. The configured hit time and commit cutoff max(310 ms, hit time - 40 ms) remain unchanged.
- No physics, target, calibration, net or controller/world-boundary changes.
- Outgoing observation remains a passive FIFO observer after incoming work drains; full-rally pipelining is deferred.
- The processing timeline may show image blocks overlapping estimation/planning, but blocks within each lane do not overlap. Command/reaction timing remains separate.

Tests: `tests/test_virtual_time.py` covers actual worker overlap, snapshot isolation/causality, coalescing/final drain, lossless frame queues including reordered delivery and legacy settings, command deadlines, and worker failure/shutdown. Native physical-return and browser checks remain necessary; Docker execution must be verified separately.
