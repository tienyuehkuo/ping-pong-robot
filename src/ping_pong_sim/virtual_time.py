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
    queue_policy: str = "latest"
    scheduler: str = "concurrent"

    def __post_init__(self):
        _validate(self)


def _validate(config: TimingConfig) -> None:
    for name in ("delivery_ms", "jitter_ms", "command_ms", "reaction_ms",
                 "detection_extra_ms", "solver_extra_ms"):
        value = getattr(config, name)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0 or value > 1000:
            raise ValueError(f"{name} must be finite and in [0, 1000]")
    if not math.isfinite(config.hit_time_s) or not .32 <= config.hit_time_s <= .45:
        raise ValueError("hit_time_s must be finite and in [.32, .45]")
    if config.scheduler not in ("concurrent", "serial"):
        raise ValueError("scheduler must be concurrent or serial")
    if config.queue_policy not in ("latest", "fifo"):
        raise ValueError("queue_policy must be 'latest' or 'fifo'")


def _run_serial_pipeline(
    captures: Iterable[dict[str, Any]],
    config: TimingConfig = TimingConfig(),
    detect: Callable[[dict[str, Any]], tuple[Any, float]] | None = None,
    solve: Callable[[list[dict[str, Any]]], tuple[Any, float] | None] | None = None,
    seed: int = 0,
) -> dict[str, Any]:
    """Simulate captures through delivery, serialized detection/solve and command activation.

    Delivery jitter is deterministic per capture. Deliveries may reorder; stale
    frames are discarded rather than assigned invented arrival times. Callbacks return (opaque value, duration_s);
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
    last_processed: dict[str, float] = {}
    worker = False
    waiting: list[dict[str, Any]] = []
    # one pending job per camera for latest mode
    pending: dict[str, dict[str, Any]] = {}

    def record(stage: str, start: float, end: float, c: dict[str, Any], **extra: Any) -> None:
        trace.append({"stage": stage, "start_s": start, "end_s": end, "id": c["id"],
                     "camera": c.get("camera"), "capture_s": float(c["capture_s"]),
                     "age_s": start - float(c["capture_s"]), **extra})

    def launch(item: dict[str, Any], now: float) -> None:
        nonlocal worker, serial
        c = item["capture"]
        cam = str(c.get("camera", ""))
        previous = last_processed.get(cam, -math.inf)
        if float(c["capture_s"]) <= previous:
            metrics["stale_dropped"] += 1
            jobs.append({"id": c["id"], "status": "stale_dropped", "drop_s": now})
            worker = False
            dispatch(now)
            return
        last_processed[cam] = float(c["capture_s"])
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
        if config.queue_policy == "latest":
            if not pending:
                return
            # Earliest arrival across cameras; latest captures per-camera already collapsed.
            item = min(pending.values(), key=lambda x: (x["arrival"], str(x["capture"]["id"])))
            del pending[str(item["capture"].get("camera", ""))]
        else:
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
            if float(c["capture_s"]) <= last_processed.get(cam, -math.inf):
                metrics["stale_dropped"] += 1
                jobs.append({"id": c["id"], "status": "stale_delivery", "drop_s": now})
                continue
            if worker:
                cam = str(c.get("camera", ""))
                if config.queue_policy == "latest":
                    old = pending.get(cam)
                    if old is not None and float(old["capture"]["capture_s"]) >= float(c["capture_s"]):
                        metrics["stale_dropped"] += 1
                        jobs.append({"id": c["id"], "status": "stale_pending", "drop_s": now})
                        continue
                    if old is not None:
                        metrics["queue_dropped"] += 1
                        jobs.append({"id": old["capture"]["id"], "status": "superseded_pending", "drop_s": now})
                    pending[cam] = item
                else:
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
    return {"trace": trace, "jobs": jobs, "updates": updates, "metrics": metrics,
            "deliveries": sorted(deliveries, key=lambda d: (d["arrival_s"], str(d["id"])))}


def run_pipeline(captures, config=TimingConfig(), detect=None, solve=None, seed=0, *, realtime=False):
    """Concurrent lanes by default; realtime uses actual overlapping worker threads.

    Deterministic virtual callbacks are for modeled-cost tests, not a contention benchmark.
    """
    if config.scheduler == "serial":
        return _run_serial_pipeline(captures, config, detect, solve, seed)
    from .concurrent_pipeline import run_concurrent
    return run_concurrent(captures, config, detect, solve, seed, realtime=realtime)
