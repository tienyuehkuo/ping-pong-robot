"""Causal perception/solver lanes with virtual fixtures and actual threaded execution."""
from concurrent.futures import ThreadPoolExecutor, wait, FIRST_COMPLETED
from copy import deepcopy
from collections import deque
import heapq
import math
import random
import time


def run_concurrent(captures, config, detect, solve, seed, *, realtime=False):
    from .virtual_time import _validate
    _validate(config)
    detect = detect or (lambda c: (c.get('payload'), 0.))
    solve = solve or (lambda obs: (list(obs), 0.))
    captures = sorted((dict(c) for c in captures), key=lambda c: (float(c['capture_s']), str(c['id'])))
    if len({c['id'] for c in captures}) != len(captures):
        raise ValueError('capture ids must be unique')
    if any(not math.isfinite(float(c['capture_s'])) or c['capture_s'] < 0 for c in captures):
        raise ValueError('capture time must be finite and nonnegative')
    rng = random.Random(seed)
    deliveries = [dict(id=c['id'], camera=c.get('camera'), capture_s=float(c['capture_s']),
        arrival_s=max(float(c['capture_s']), c['capture_s']+(config.delivery_ms+rng.uniform(-config.jitter_ms,config.jitter_ms))/1000)) for c in captures]
    events = []
    serial = 0
    def push(t, priority, kind, data):
        nonlocal serial
        serial += 1
        heapq.heappush(events, (t, priority, serial, kind, data))
    for c,d in zip(captures, deliveries):
        push(d['arrival_s'], 1, 'delivery', (c,d))
    jobs, updates, trace, observations = [], [], [], []
    queue_history = []
    pending = {}
    fifo = deque()
    last = {}
    busy = {'detection':False, 'solver':False}
    dirty = False
    version = 0
    metrics = dict(captures=len(captures), delivered=0, stale_dropped=0, queue_dropped=0,
        detections_completed=0, solves_completed=0, updates_eligible=0, updates_activated=0,
        updates_expired=0, worker_busy_s=0., detection_busy_s=0., solver_busy_s=0., solver_requests_coalesced=0)
    execution = dict(backend='threaded' if realtime else 'virtual',
        timing='monotonic elapsed time including concurrent callback contention and dispatch; rendering excluded' if realtime else
               'modeled concurrent lanes using callback-reported costs; not measured concurrent throughput',
        lanes=['perception','estimation_planning'])
    pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix='ping-pong') if realtime else None
    futures = {}
    epoch = time.perf_counter()

    def invoke(fn, value):
        start = time.perf_counter()-epoch
        result = fn(value)
        return result, start, time.perf_counter()-epoch

    def schedule(stage, job, value, fn, now):
        busy[stage] = True
        # Private ownership: callbacks may mutate their copy, never published history.
        value = deepcopy(value)
        if realtime:
            futures[pool.submit(invoke, fn, value)] = (stage, job)
        else:
            complete(stage, job, fn(value), now, now)

    def complete(stage, job, result, start, actual_end):
        if stage == 'solver' and result is None:
            value, duration = None, 0.
        else:
            value, duration = result
        duration = float(duration)
        if not math.isfinite(duration) or duration < 0:
            raise ValueError('callback duration must be finite and nonnegative')
        extra = (config.detection_extra_ms if stage == 'detection' else config.solver_extra_ms)/1000
        end = max(actual_end, start+duration)+extra
        job[stage+'_start_s'] = start
        job[stage+'_end_s'] = end
        job[stage if stage=='detection' else 'solver_result'] = value
        trace.append(dict(stage=stage, lane='perception' if stage=='detection' else 'estimation_planning',
            start_s=start,end_s=end,id=job['id'],camera=job['camera'],capture_s=job['capture_s'],
            age_s=start-job['capture_s'],consumed_capture_ids=job.get('consumed_capture_ids',[])))
        metrics[stage+'_busy_s'] += end-start
        metrics['worker_busy_s'] += end-start  # Sum of lane occupancy, NOT elapsed time.
        push(end,0,stage,(job,value))

    def dispatch_detection(now):
        if busy['detection']:
            return
        while pending if config.queue_policy=='latest' else fifo:
            if config.queue_policy=='latest':
                c,d = min(pending.values(),key=lambda item:(item[1]['arrival_s'],str(item[0]['id'])))
                del pending[str(c.get('camera',''))]
            else:
                c,d = fifo.popleft()
            cam = str(c.get('camera',''))
            if c['capture_s'] <= last.get(cam,-math.inf):
                metrics['stale_dropped'] += 1
                jobs.append(dict(id=c['id'],status='stale_dropped',drop_s=now))
                continue
            last[cam] = c['capture_s']
            job = dict(id=c['id'],camera=cam,capture_s=c['capture_s'],arrival_s=d['arrival_s'],status='detecting')
            jobs.append(job)
            schedule('detection',job,c,detect,now)
            return

    def dispatch_solver(now):
        nonlocal dirty, version
        if busy['solver'] or not dirty:
            return
        dirty = False
        version += 1
        snapshot = deepcopy(observations)
        latest = snapshot[-1]
        # Separate job: detection and solve no longer have a one-to-one relationship.
        job = dict(id='solve:'+str(version),camera=latest['camera'],capture_s=latest['capture_s'],
            observation_version=version,consumed_capture_ids=[o['id'] for o in snapshot],
            latest_capture_s=max(o['capture_s'] for o in snapshot),status='solving')
        jobs.append(job)
        schedule('solver',job,snapshot,solve,now)

    try:
        while events or futures:
            if realtime:
                # Discover completed callbacks before advancing availability. No future inputs.
                for future in list(futures):
                    if future.done():
                        stage,job = futures.pop(future)
                        result,start,end = future.result()  # Propagate failures; finally drains workers.
                        complete(stage,job,result,start,end)
                now = time.perf_counter()-epoch
                if not events or events[0][0] > now:
                    timeout = max(0.,events[0][0]-now) if events else None
                    if futures:
                        wait(tuple(futures),timeout=timeout,return_when=FIRST_COMPLETED)
                    elif timeout is not None:
                        time.sleep(timeout)
                    continue
            at,_,_,kind,data = heapq.heappop(events)
            now = max(at,time.perf_counter()-epoch) if realtime else at
            if kind == 'delivery':
                c,d = data
                metrics['delivered'] += 1
                cam = str(c.get('camera',''))
                if c['capture_s'] <= last.get(cam,-math.inf):
                    metrics['stale_dropped'] += 1
                    jobs.append(dict(id=c['id'],status='stale_delivery',drop_s=now))
                    continue
                if config.queue_policy=='latest':
                    old = pending.get(cam)
                    if old is not None:
                        if old[0]['capture_s'] >= c['capture_s']:
                            metrics['stale_dropped'] += 1
                            jobs.append(dict(id=c['id'],status='stale_pending',drop_s=now))
                            continue
                        metrics['queue_dropped'] += 1
                        jobs.append(dict(id=old[0]['id'],status='superseded_pending',drop_s=now))
                    pending[cam] = (c,d)
                else:
                    fifo.append((c,d))
                dispatch_detection(now)
            elif kind == 'detection':
                job,value = data
                busy['detection'] = False
                job['status'] = 'detected'
                metrics['detections_completed'] += 1
                observations.append(dict(id=job['id'],camera=job['camera'],capture_s=job['capture_s'],available_s=now,observation=deepcopy(value)))
                if dirty:
                    metrics['solver_requests_coalesced'] += 1
                dirty = True
                dispatch_solver(now)
                dispatch_detection(now)
            elif kind == 'solver':
                job,result = data
                busy['solver'] = False
                job['status'] = 'solved'
                if result is not None:
                    metrics['solves_completed'] += 1
                    effective = now+(config.command_ms+config.reaction_ms)/1000
                    expired = effective>config.hit_time_s
                    update = dict(id=job['id'],available_s=now,effective_s=effective,
                        capture_s=job['capture_s'],latest_capture_s=job['latest_capture_s'],
                        observation_version=job['observation_version'],consumed_capture_ids=job['consumed_capture_ids'],
                        result=result,expired=expired,activated=not expired)
                    updates.append(update)
                    metrics['updates_expired' if expired else 'updates_activated'] += 1
                    metrics['updates_eligible'] += int(not expired)
                    trace.append(dict(stage='command',lane='command',start_s=now,end_s=effective,
                        id=job['id'],camera=job['camera'],capture_s=job['capture_s'],activated=not expired,expired=expired))
                dispatch_solver(now)
            queued_items = list(pending.values()) if config.queue_policy=='latest' else list(fifo)
            queue_history.append(dict(time_s=now,pending_ids=[c['id'] for c,_ in queued_items],
                                      depth=len(queued_items),solver_pending=dirty))
        return dict(jobs=jobs,updates=updates,trace=sorted(trace,key=lambda t:(t['start_s'],t['end_s'])),
            deliveries=sorted(deliveries,key=lambda d:(d['arrival_s'],str(d['id']))),metrics=metrics,execution=execution,
            observations=observations,queue_history=queue_history)
    finally:
        if pool is not None:
            pool.shutdown(wait=True,cancel_futures=True)
