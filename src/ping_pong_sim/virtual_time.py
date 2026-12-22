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
    hit_time_s: float = 0.45
    queue_policy: str = 'fifo'
    scheduler: str = 'concurrent'
    estimator_refresh: bool = False
    anytime: bool = False
    rail_loops: bool = False
    receive_after_bounce: bool = False
    receiving_side: int = 1
    launch_set: str = 'auto'

    def __post_init__(self):
        if self.queue_policy == 'latest':
            object.__setattr__(self, 'queue_policy', 'fifo')
        _validate(self)


def timing_query_values(query, *, physical=False):
    """Parse shared demo query fields without treating booleans as floats."""
    values = {}
    for key in TimingConfig.__dataclass_fields__:
        if key not in query:
            continue
        value = query[key][0]
        if key in ('estimator_refresh', 'anytime', 'rail_loops', 'receive_after_bounce'):
            if value not in ('true', 'false', '1', '0'):
                raise ValueError(f'{key} must be true or false')
            values[key] = value in ('true', '1')
        else:
            values[key] = (
                value if key in ('queue_policy', 'scheduler', 'launch_set') else float(value)
            )
    if physical and 'receive_after_bounce' not in values:
        values['receive_after_bounce'] = not any(
            values.get(k) for k in ('anytime', 'rail_loops', 'estimator_refresh')
        )
    if values.get('receive_after_bounce') and 'hit_time_s' not in values:
        values['hit_time_s'] = 1.2
    return values


def _validate(config: TimingConfig) -> None:
    if config.launch_set not in ('auto', 'stress', 'receive_v1'):
        raise ValueError('launch_set must be auto, stress or receive_v1')
    if type(config.receive_after_bounce) is not bool:
        raise ValueError('receive_after_bounce must be boolean')
    if isinstance(config.receiving_side, bool) or config.receiving_side not in (-1, 1):
        raise ValueError('receiving_side must be -1 or +1')
    if config.receive_after_bounce and (
        config.anytime or config.rail_loops or config.estimator_refresh
    ):
        raise ValueError('receive mode uses the established finish-then-latest solver policy')
    if type(config.rail_loops) is not bool:
        raise ValueError('rail_loops must be boolean')
    if config.rail_loops and (
        config.anytime or config.estimator_refresh or config.scheduler != 'concurrent'
    ):
        raise ValueError('rail_loops requires concurrent mode without anytime or estimator_refresh')
    if type(config.anytime) is not bool:
        raise ValueError('anytime must be boolean')
    if config.anytime and (config.estimator_refresh or config.scheduler != 'concurrent'):
        raise ValueError('anytime requires concurrent mode without restart-only refresh')
    if type(config.estimator_refresh) is not bool:
        raise ValueError('estimator_refresh must be boolean')
    for name in (
        'delivery_ms',
        'jitter_ms',
        'command_ms',
        'reaction_ms',
        'detection_extra_ms',
        'solver_extra_ms',
    ):
        value = getattr(config, name)
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            or value < 0
            or value > 1000
        ):
            raise ValueError(f'{name} must be finite and in [0, 1000]')
    lower, upper = (0.85, 1.4) if config.receive_after_bounce else (0.32, 0.45)
    if not math.isfinite(config.hit_time_s) or not lower <= config.hit_time_s <= upper:
        raise ValueError(f'hit_time_s must be finite and in [{lower}, {upper}]')
    if config.scheduler not in ('concurrent', 'serial'):
        raise ValueError('scheduler must be concurrent or serial')
    if config.queue_policy != 'fifo':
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
    detect = detect or (lambda c: (c.get('payload'), 0.0))
    solve = solve or (lambda obs: (list(obs), 0.0))
    ordered = sorted(
        (dict(c) for c in captures),
        key=lambda c: (float(c['capture_s']), str(c.get('camera', '')), str(c['id'])),
    )
    ids = [c['id'] for c in ordered]
    if len(set(ids)) != len(ids):
        raise ValueError('capture ids must be unique')
    for c in ordered:
        if not math.isfinite(float(c['capture_s'])) or float(c['capture_s']) < 0:
            raise ValueError('capture time must be finite and nonnegative')
    deliveries = []
    rng = random.Random(seed)
    trace: list[dict[str, Any]] = []
    jobs: list[dict[str, Any]] = []
    updates: list[dict[str, Any]] = []
    from .bounce_receive import ReceiveAcquisition

    estimates = []
    acquisition = (
        ReceiveAcquisition(config, updates, estimates) if config.receive_after_bounce else None
    )
    metrics: dict[str, Any] = {
        'captures': len(ordered),
        'delivered': 0,
        'stale_dropped': 0,
        'queue_dropped': 0,
        'detections_completed': 0,
        'solves_completed': 0,
        'updates_eligible': 0,
        'updates_activated': 0,
        'updates_expired': 0,
        'worker_busy_s': 0.0,
    }
    # Heap entries (time, priority, serial, kind, payload). Completions precede arrivals on ties.
    events: list[tuple[float, int, int, str, Any]] = []
    serial = 0
    for c in ordered:
        cam = str(c.get('camera', ''))
        jitter = rng.uniform(-config.jitter_ms, config.jitter_ms) / 1000
        arrival = max(
            float(c['capture_s']), float(c['capture_s']) + config.delivery_ms / 1000 + jitter
        )
        deliveries.append(
            {
                'id': c['id'],
                'camera': c.get('camera'),
                'capture_s': float(c['capture_s']),
                'arrival_s': arrival,
            }
        )
        serial += 1
        heapq.heappush(events, (arrival, 1, serial, 'delivery', c))

    observations: list[dict[str, Any]] = []
    worker = False
    waiting: list[dict[str, Any]] = []

    def record(stage: str, start: float, end: float, c: dict[str, Any], **extra: Any) -> None:
        trace.append(
            {
                'stage': stage,
                'start_s': start,
                'end_s': end,
                'id': c['id'],
                'camera': c.get('camera'),
                'capture_s': float(c['capture_s']),
                'age_s': start - float(c['capture_s']),
                **extra,
            }
        )

    def launch(item: dict[str, Any], now: float) -> None:
        nonlocal worker, serial
        c = item['capture']
        cam = str(c.get('camera', ''))
        output, duration = detect(c)
        duration = float(duration)
        if not math.isfinite(duration) or duration < 0:
            raise ValueError('detect duration must be finite and nonnegative')
        start = now
        end = start + duration + config.detection_extra_ms / 1000
        worker = True
        metrics['worker_busy_s'] += end - start
        job = {
            'id': c['id'],
            'camera': cam,
            'capture_s': float(c['capture_s']),
            'arrival_s': item['arrival'],
            'detection_start_s': start,
            'detection_end_s': end,
            'detection': output,
            'status': 'detecting',
            'payload': c.get('payload'),
        }
        jobs.append(job)
        record('detection', start, end, c)
        serial += 1
        heapq.heappush(events, (end, 0, serial, 'detected', (job, output)))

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
        if kind == 'delivery':
            c = data
            if acquisition is not None and not acquisition.accepts(c['capture_s']):
                continue
            metrics['delivered'] += 1
            item = {'capture': c, 'arrival': now}
            cam = str(c.get('camera', ''))
            if worker:
                waiting.append(item)
                jobs.append({'id': c['id'], 'status': 'queued'})
            else:
                launch(item, now)
        elif kind == 'receive_check':
            acquisition.check(now)
        elif kind == 'detected':
            job, output = data
            worker = False
            job['status'] = 'detected'
            metrics['detections_completed'] += 1
            obs = {
                'id': job['id'],
                'camera': job['camera'],
                'capture_s': job['capture_s'],
                'available_s': now,
                'observation': output,
            }
            observations.append(obs)
            observations.sort(key=lambda o: (o['capture_s'], str(o['camera']), str(o['id'])))
            try:
                solved = solve(list(observations))
            except Exception:
                raise
            if solved is not None:
                result, duration = solved
                duration = float(duration)
                if not math.isfinite(duration) or duration < 0:
                    raise ValueError('solve duration must be finite and nonnegative')
                snapshot_ids = [o['id'] for o in observations]
                start = now
                end = start + duration + config.solver_extra_ms / 1000
                worker = True
                metrics['worker_busy_s'] += end - start
                job['solver_start_s'] = start
                job['solver_end_s'] = end
                job['consumed_capture_ids'] = snapshot_ids
                job['solver_result'] = result
                job['status'] = 'solving'
                record(
                    'solver',
                    start,
                    end,
                    {'id': job['id'], 'camera': job['camera'], 'capture_s': job['capture_s']},
                    consumed_capture_ids=snapshot_ids,
                )
                serial += 1
                heapq.heappush(events, (end, 0, serial, 'solved', (job, result, snapshot_ids)))
            else:
                dispatch(now)
        elif kind == 'solved':
            job, result, snapshot_ids = data
            worker = False
            job['status'] = 'solved'
            metrics['solves_completed'] += 1
            available = now
            effective = available + (config.command_ms + config.reaction_ms) / 1000
            update = {
                'id': job['id'],
                'available_s': available,
                'effective_s': effective,
                'capture_s': job['capture_s'],
                'latest_capture_s': max(
                    (o['capture_s'] for o in observations if o['id'] in snapshot_ids),
                    default=job['capture_s'],
                ),
                'consumed_capture_ids': snapshot_ids,
                'result': result,
                'expired': effective > config.hit_time_s,
                'activated': effective <= config.hit_time_s,
            }
            updates.append(update)
            if acquisition is not None:
                estimates.append(dict(id=update['id'], available_s=available, result=result))
                for when in acquisition.prepare(update):
                    if when >= now:
                        serial += 1
                        heapq.heappush(events, (when, 0.5, serial, 'receive_check', None))
            record(
                'command',
                available,
                effective,
                {'id': job['id'], 'camera': job['camera'], 'capture_s': job['capture_s']},
                activated=update['activated'],
                expired=update['expired'],
            )
            if update['activated']:
                metrics['updates_eligible'] += 1
                metrics['updates_activated'] += 1
            else:
                metrics['updates_expired'] += 1
            dispatch(now)
    trace.sort(key=lambda x: (x['start_s'], x['end_s'], x['stage']))
    observations.sort(key=lambda o: (o['capture_s'], str(o['camera']), str(o['id'])))
    execution = {}
    if acquisition is not None:
        not_acquired = [d for d in deliveries if not acquisition.accepts(d['capture_s'])]
        deliveries = [d for d in deliveries if acquisition.accepts(d['capture_s'])]
        metrics.update(captures=len(deliveries), captures_not_acquired=len(not_acquired))
        execution['receive_acquisition'] = dict(
            commitment=acquisition.commitment, not_acquired_ids=[d['id'] for d in not_acquired]
        )
    return {
        'trace': trace,
        'jobs': jobs,
        'updates': updates,
        'metrics': metrics,
        'execution': execution,
        'estimates': estimates,
        'observations': observations,
        'deliveries': sorted(deliveries, key=lambda d: (d['arrival_s'], str(d['id']))),
    }


def run_pipeline(
    captures,
    config=TimingConfig(),
    detect=None,
    solve=None,
    seed=0,
    *,
    realtime=False,
    plan=None,
    refresh=None,
    process_callbacks=None,
    capture_provider=None,
):
    """Concurrent lanes; explicit factories enable persistent process isolation.

    With plan supplied, solve is an estimator over completed observation history;
    plan consumes a private copy of its newest completed non-None result. Both
    callbacks return (value, duration_s). A dict with blocks_previous_plan=True
    publishes a hold without planning and invalidates older in-flight plans.
    Legacy solver_* trace/job keys identify the return-planning lane in this mode.
    Serial mode composes the callbacks without concurrency for baseline fixtures.
    Deterministic virtual callbacks are for modeled-cost tests, not a contention benchmark.
    """
    if config.rail_loops and (not realtime or plan is None):
        raise ValueError('rail_loops requires actual threaded physical estimation/planning lanes')
    if config.scheduler == 'serial':
        if capture_provider is not None:
            raise ValueError('live acquisition requires concurrent scheduling')
        if refresh is not None:
            raise ValueError('cooperative refresh requires the concurrent scheduler')
        if plan is not None:
            estimate = solve or (lambda obs: (list(obs), 0.0))
            planning_cost_s = 0.04

            def combined(observations):
                nonlocal planning_cost_s
                estimated = estimate(observations)
                if estimated is None:
                    return None
                value, cost = estimated
                if value is None:
                    return None, cost
                from copy import deepcopy

                estimate_stages = (
                    deepcopy(value.get('processing_stages', [])) if isinstance(value, dict) else []
                )
                if config.receive_after_bounce and isinstance(value, dict):
                    value['_planning_dispatch_s'] = (
                        max(o['available_s'] for o in observations) + cost
                    )
                    value['_planning_allowance_s'] = max(0.01, 1.25 * planning_cost_s)
                planned, plan_cost = plan(deepcopy(value))
                planning_cost_s = plan_cost
                if any(not math.isfinite(float(t)) or float(t) < 0 for t in (cost, plan_cost)):
                    raise ValueError('callback duration must be finite and nonnegative')
                if isinstance(planned, dict) and estimate_stages:
                    planned['processing_stages'] = estimate_stages + [
                        dict(
                            s,
                            start_offset_s=s['start_offset_s'] + cost,
                            end_offset_s=s['end_offset_s'] + cost,
                        )
                        for s in planned.get('processing_stages', [])
                    ]
                return planned, cost + plan_cost

            solve = combined
        return _run_serial_pipeline(captures, config, detect, solve, seed)
    from .concurrent_pipeline import run_concurrent

    return run_concurrent(
        captures,
        config,
        detect,
        solve,
        seed,
        realtime=realtime,
        plan=plan,
        refresh=refresh,
        anytime=config.anytime,
        process_callbacks=process_callbacks,
        capture_provider=capture_provider,
    )
