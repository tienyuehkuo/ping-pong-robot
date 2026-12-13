"""Scheduler configuration, concurrent entrypoint, and historical serial baseline.

Trace times are seconds; configurable delays are milliseconds. Production demos
use actual concurrent workers. Deterministic virtual fixtures are explicitly separate.
"""
from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
import random
from typing import Any, Callable, Iterable


@dataclass(frozen=True)
class TimingConfig:
    delivery_ms: float = 20.0
    jitter_ms: float = 5.0
    command_ms: float = 5.0
    reaction_ms: float = 10.0
    detection_extra_ms: float = 0.0
    solver_extra_ms: float = 0.0
    hit_time_s: float = .45
    queue_policy: str = "fifo"
    scheduler: str = "concurrent"
    estimator_refresh: bool = False
    anytime: bool = False
    rail_loops: bool = False
    persistent_rails: bool = False
    iterative_rails: bool = False
    protect_detection: bool = False

    def __post_init__(self):
        if self.queue_policy == "latest":
            object.__setattr__(self, "queue_policy", "fifo")
        _validate(self)


def timing_query_values(query):
    """Parse shared demo query fields without treating booleans as floats."""
    values = {}
    for key in TimingConfig.__dataclass_fields__:
        if key not in query:
            continue
        value = query[key][0]
        if key in ("estimator_refresh", "anytime", "rail_loops", "persistent_rails", "iterative_rails", "protect_detection"):
            if value not in ("true", "false", "1", "0"):
                raise ValueError(f"{key} must be true or false")
            values[key] = value in ("true", "1")
        else:
            values[key] = value if key in ("queue_policy", "scheduler") else float(value)
    return values


def _validate(config: TimingConfig) -> None:
    if type(config.rail_loops) is not bool:
        raise ValueError("rail_loops must be boolean")
    if type(config.persistent_rails) is not bool:
        raise ValueError("persistent_rails must be boolean")
    if type(config.iterative_rails) is not bool:
        raise ValueError("iterative_rails must be boolean")
    if type(config.protect_detection) is not bool:
        raise ValueError("protect_detection must be boolean")
    if config.protect_detection and (not (config.rail_loops or config.persistent_rails or config.iterative_rails) or config.scheduler != "concurrent"):
        raise ValueError("protect_detection requires a rail experiment and concurrent mode")
    if config.rail_loops and (config.anytime or config.estimator_refresh or config.persistent_rails or config.scheduler != "concurrent"):
        raise ValueError("rail_loops requires concurrent mode without other progressive/restart experiments")
    if config.persistent_rails and (config.rail_loops or config.anytime or config.estimator_refresh or config.iterative_rails or config.scheduler != "concurrent"):
        raise ValueError("persistent_rails requires concurrent mode without other progressive/restart experiments")
    if config.iterative_rails and (config.rail_loops or config.persistent_rails or config.anytime or config.estimator_refresh or config.scheduler != "concurrent"):
        raise ValueError("iterative_rails requires concurrent mode without other progressive/restart experiments")
    if type(config.anytime) is not bool:
        raise ValueError("anytime must be boolean")
    if config.anytime and (config.estimator_refresh or config.scheduler != "concurrent"):
        raise ValueError("anytime requires concurrent mode without restart-only refresh")
    if type(config.estimator_refresh) is not bool:
        raise ValueError("estimator_refresh must be boolean")
    for name in ("delivery_ms", "jitter_ms", "command_ms", "reaction_ms",
                 "detection_extra_ms", "solver_extra_ms"):
        value = getattr(config, name)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0 or value > 1000:
            raise ValueError(f"{name} must be finite and in [0, 1000]")
    if not math.isfinite(config.hit_time_s) or not .32 <= config.hit_time_s <= .45:
        raise ValueError("hit_time_s must be finite and in [.32, .45]")
    if config.scheduler not in ("concurrent", "serial"):
        raise ValueError("scheduler must be concurrent or serial")
    if config.queue_policy != "fifo":
        raise ValueError("queue_policy must be 'fifo' (legacy 'latest' is normalized)")


def _run_serial_pipeline(
    captures: Iterable[dict[str, Any]],
    config: TimingConfig = TimingConfig(),
    detect: Callable[[dict[str, Any]], tuple[Any, float]] | None = None,
    solve: Callable[[list[dict[str, Any]]], tuple[Any, float] | None] | None = None,
    seed: int = 0,
) -> dict[str, Any]:
    """Simulate captures through delivery, serialized detection/solve and command activation.

    Delivery jitter is deterministic per capture. Arrivals are processed FIFO,
    including reordered capture timestamps. Callbacks return (opaque value, duration_s);
    durations, not wall time, advance the virtual clock. Solver snapshots contain only
    completed detections. Opaque payload/results are retained in jobs/updates.
    """
    _validate(config)
    detect = detect or (lambda c: (c.get("payload"), 0.0))
    solve = solve or (lambda obs: (list(obs), 0.0))
    ordered = sorted((dict(c) for c in captures), key=lambda c: (float(c["capture_s"]), str(c.get("camera", "")), str(c["id"])))
    ids = [c["id"] for c in ordered]
    if len(set(ids)) != len(ids):
        raise ValueError("capture ids must be unique")
    for c in ordered:
        if not math.isfinite(float(c["capture_s"])) or float(c["capture_s"]) < 0:
            raise ValueError("capture time must be finite and nonnegative")
    deliveries = []
    rng = random.Random(seed)
    trace: list[dict[str, Any]] = []
    jobs: list[dict[str, Any]] = []
    updates: list[dict[str, Any]] = []
    metrics: dict[str, Any] = {
        "captures": len(ordered), "delivered": 0, "stale_dropped": 0,
        "queue_dropped": 0, "detections_completed": 0, "solves_completed": 0,
        "updates_eligible": 0, "updates_activated": 0, "updates_expired": 0,
        "worker_busy_s": 0.0,
    }
    # Heap entries (time, priority, serial, kind, payload). Completions precede arrivals on ties.
    events: list[tuple[float, int, int, str, Any]] = []
    serial = 0
    for c in ordered:
        cam = str(c.get("camera", ""))
        jitter = rng.uniform(-config.jitter_ms, config.jitter_ms) / 1000
        arrival = max(float(c["capture_s"]), float(c["capture_s"]) + config.delivery_ms / 1000 + jitter)
        deliveries.append({"id": c["id"], "camera": c.get("camera"), "capture_s": float(c["capture_s"]), "arrival_s": arrival})
        serial += 1
        heapq.heappush(events, (arrival, 1, serial, "delivery", c))

    observations: list[dict[str, Any]] = []
    worker = False
    waiting: list[dict[str, Any]] = []

    def record(stage: str, start: float, end: float, c: dict[str, Any], **extra: Any) -> None:
        trace.append({"stage": stage, "start_s": start, "end_s": end, "id": c["id"],
                     "camera": c.get("camera"), "capture_s": float(c["capture_s"]),
                     "age_s": start - float(c["capture_s"]), **extra})

    def launch(item: dict[str, Any], now: float) -> None:
        nonlocal worker, serial
        c = item["capture"]
        cam = str(c.get("camera", ""))
        output, duration = detect(c)
        duration = float(duration)
        if not math.isfinite(duration) or duration < 0:
            raise ValueError("detect duration must be finite and nonnegative")
        start = now
        end = start + duration + config.detection_extra_ms / 1000
        worker = True
        metrics["worker_busy_s"] += end - start
        job = {"id": c["id"], "camera": cam, "capture_s": float(c["capture_s"]),
               "arrival_s": item["arrival"], "detection_start_s": start,
               "detection_end_s": end, "detection": output, "status": "detecting",
               "payload": c.get("payload")}
        jobs.append(job)
        record("detection", start, end, c)
        serial += 1
        heapq.heappush(events, (end, 0, serial, "detected", (job, output)))

    def dispatch(now: float) -> None:
        nonlocal worker
        if worker:
            return
        if not waiting:
            return
        item = waiting.pop(0)
        launch(item, now)

    while events:
        now, _, _, kind, data = heapq.heappop(events)
        if kind == "delivery":
            c = data
            metrics["delivered"] += 1
            item = {"capture": c, "arrival": now}
            cam = str(c.get("camera", ""))
            if worker:
                waiting.append(item)
                jobs.append({"id": c["id"], "status": "queued"})
            else:
                launch(item, now)
        elif kind == "detected":
            job, output = data
            worker = False
            job["status"] = "detected"
            metrics["detections_completed"] += 1
            obs = {"id": job["id"], "camera": job["camera"], "capture_s": job["capture_s"],
                   "available_s": now, "observation": output}
            observations.append(obs)
            observations.sort(key=lambda o: (o["capture_s"], str(o["camera"]), str(o["id"])))
            try:
                solved = solve(list(observations))
            except Exception:
                raise
            if solved is not None:
                result, duration = solved
                duration = float(duration)
                if not math.isfinite(duration) or duration < 0:
                    raise ValueError("solve duration must be finite and nonnegative")
                snapshot_ids = [o["id"] for o in observations]
                start = now
                end = start + duration + config.solver_extra_ms / 1000
                worker = True
                metrics["worker_busy_s"] += end - start
                job["solver_start_s"] = start
                job["solver_end_s"] = end
                job["consumed_capture_ids"] = snapshot_ids
                job["solver_result"] = result
                job["status"] = "solving"
                record("solver", start, end, {"id": job["id"], "camera": job["camera"],
                       "capture_s": job["capture_s"]}, consumed_capture_ids=snapshot_ids)
                serial += 1
                heapq.heappush(events, (end, 0, serial, "solved", (job, result, snapshot_ids)))
            else:
                dispatch(now)
        elif kind == "solved":
            job, result, snapshot_ids = data
            worker = False
            job["status"] = "solved"
            metrics["solves_completed"] += 1
            available = now
            effective = available + (config.command_ms + config.reaction_ms) / 1000
            update = {"id": job["id"], "available_s": available, "effective_s": effective,
                      "capture_s": job["capture_s"], "latest_capture_s": max(
                          (o["capture_s"] for o in observations if o["id"] in snapshot_ids),
                          default=job["capture_s"]),
                      "consumed_capture_ids": snapshot_ids, "result": result,
                      "expired": effective > config.hit_time_s, "activated": effective <= config.hit_time_s}
            updates.append(update)
            record("command", available, effective, {"id": job["id"], "camera": job["camera"],
                   "capture_s": job["capture_s"]}, activated=update["activated"], expired=update["expired"])
            if update["activated"]:
                metrics["updates_eligible"] += 1
                metrics["updates_activated"] += 1
            else:
                metrics["updates_expired"] += 1
            dispatch(now)
    trace.sort(key=lambda x: (x["start_s"], x["end_s"], x["stage"]))
    observations.sort(key=lambda o: (o["capture_s"], str(o["camera"]), str(o["id"])))
    return {"trace": trace, "jobs": jobs, "updates": updates, "metrics": metrics,
            "observations": observations,
            "deliveries": sorted(deliveries, key=lambda d: (d["arrival_s"], str(d["id"]))) }


def run_pipeline(captures, config=TimingConfig(), detect=None, solve=None, seed=0, *, realtime=False, plan=None, refresh=None):
    """Concurrent lanes by default; realtime uses actual overlapping worker threads.

    With plan supplied, solve is an estimator over completed observation history;
    plan consumes a private copy of its newest completed non-None result. Both
    callbacks return (value, duration_s). A dict with blocks_previous_plan=True
    publishes a hold without planning and invalidates older in-flight plans.
    Legacy solver_* trace/job keys identify the return-planning lane in this mode.
    Serial mode composes the callbacks without concurrency for baseline fixtures.
    Deterministic virtual callbacks are for modeled-cost tests, not a contention benchmark.
    """
    if (config.rail_loops or config.persistent_rails or config.iterative_rails) and (not realtime or plan is None):
        raise ValueError("rail experiments require actual threaded physical estimation/planning lanes")
    if config.scheduler == "serial":
        if refresh is not None:
            raise ValueError("cooperative refresh requires the concurrent scheduler")
        if plan is not None:
            estimate = solve or (lambda obs: (list(obs), 0.))
            def combined(observations):
                estimated = estimate(observations)
                if estimated is None:
                    return None
                value, cost = estimated
                if value is None:
                    return None, cost
                from copy import deepcopy
                estimate_stages = deepcopy(value.get('processing_stages', [])) if isinstance(value, dict) else []
                planned, plan_cost = plan(deepcopy(value))
                if any(not math.isfinite(float(t)) or float(t)<0 for t in (cost, plan_cost)):
                    raise ValueError('callback duration must be finite and nonnegative')
                if isinstance(planned, dict) and estimate_stages:
                    planned['processing_stages'] = estimate_stages + [dict(s,
                        start_offset_s=s['start_offset_s']+cost, end_offset_s=s['end_offset_s']+cost)
                        for s in planned.get('processing_stages', [])]
                return planned, cost+plan_cost
            solve = combined
        return _run_serial_pipeline(captures, config, detect, solve, seed)
    if config.iterative_rails:
        if refresh is not None:
            raise ValueError("iterative_rails owns estimator iteration and cannot use estimator refresh")
        from .iterative_pipeline import run_iterative
        return run_iterative(captures, config, detect, solve, seed, realtime=realtime, plan=plan)
    from .concurrent_pipeline import run_concurrent
    return run_concurrent(captures, config, detect, solve, seed, realtime=realtime, plan=plan, refresh=refresh, anytime=config.anytime or config.persistent_rails)
