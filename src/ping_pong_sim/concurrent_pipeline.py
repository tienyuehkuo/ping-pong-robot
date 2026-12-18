"""Causal lanes with virtual fixtures, isolated processes and legacy threads."""
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from collections import deque
import heapq
import math
import random
import time
from queue import SimpleQueue, Empty
from threading import Event
from .process_lanes import ProcessCallback, ProcessLanes


def run_concurrent(captures, config, detect, solve, seed, *, realtime=False, plan=None, refresh=None, anytime=False, process_callbacks=None, capture_provider=None):
    if capture_provider is not None and realtime:
        raise ValueError("live stepped-world acquisition uses modeled scheduling, not realtime replay")
    from .virtual_time import _validate
    _validate(config)
    loops = config.rail_loops
    if loops and (not realtime or plan is None or refresh is not None):
        raise ValueError('rail_loops requires threaded separate lanes without refresh')
    if refresh is not None and plan is None:
        raise ValueError('refresh requires separate estimation/planning lanes')
    if anytime and (not realtime or plan is None):
        raise ValueError('anytime requires actual threaded separate lanes')
    detect = detect or (lambda c: (c.get('payload'), 0.))
    solve = solve or (lambda obs: (list(obs), 0.))
    callbacks = {'detection': detect, 'estimation' if plan is not None else 'solver': solve}
    if plan is not None:
        callbacks['solver'] = plan
    if realtime and process_callbacks is not None:
        if set(process_callbacks) != set(callbacks):
            raise ValueError('process callback stages must match scheduler lanes')
        if not all(isinstance(fn, ProcessCallback) for fn in process_callbacks.values()):
            raise ValueError('process callbacks require spawn-safe ProcessCallback factories')
        callbacks = process_callbacks
    isolated = any(isinstance(fn, ProcessCallback) for fn in callbacks.values())
    if isolated and (not realtime or anytime or loops or refresh is not None or
                     not all(isinstance(fn, ProcessCallback) for fn in callbacks.values())):
        raise ValueError('isolated lanes require realtime plain callbacks in every lane')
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
        if capture_provider is not None:
            push(c['capture_s'], .75, 'capture', c)
        push(d['arrival_s'], 1, 'delivery', (c,d))
    jobs, updates, trace, observations = [], [], [], []
    queue_history = []
    fifo = deque()
    estimate_stage = 'estimation' if plan is not None else 'solver'
    busy = {'detection':False, 'solver':False, 'estimation':False}
    estimates, pending_plan = [], None
    from .bounce_receive import ReceiveAcquisition
    acquisition = ReceiveAcquisition(config,updates,estimates) if config.receive_after_bounce else None
    blocked_version = -1
    estimate_revision = 0
    dirty = False
    version = 0
    metrics = dict(captures=len(captures), delivered=0, stale_dropped=0, queue_dropped=0,
        detections_completed=0, solves_completed=0, updates_eligible=0, updates_activated=0,
        updates_expired=0, worker_busy_s=0., detection_busy_s=0., solver_busy_s=0., solver_requests_coalesced=0)
    metrics.update(estimation_busy_s=0., estimates_completed=0, planner_requests_coalesced=0,
                   estimation_interruptions=0, interrupted_nfev=0, interrupted_rollouts=0)
    execution = dict(backend='threaded' if realtime else 'virtual',
        timing='monotonic elapsed time including concurrent callback contention and dispatch; rendering excluded' if realtime else
               'modeled concurrent lanes using callback-reported costs; not measured concurrent throughput',
        lanes=['perception','estimation','return_planning'] if plan is not None else ['perception','estimation_planning'])
    execution['anytime'] = anytime
    execution['rail_loops'] = dict(enabled=loops, max_steps_per_input=16, max_steps_per_lane=128,
        continuation='warm-started public SciPy slices; optimizer internal state is not retained')
    loop_steps = {'estimation': 0, 'solver': 0}
    input_steps = {}
    metrics.update(rail_budget_stops=0, rail_deadline_stops=0)
    metrics.update(provisional_estimates=0, provisional_solutions=0, superseded_solutions=0)
    execution['estimator_refresh'] = dict(enabled=refresh is not None,
        min_iterations=None if refresh is None else refresh.min_iterations,
        max_consecutive_interruptions=None if refresh is None else refresh.max_interruptions)
    pool = (ProcessLanes(callbacks) if isolated else
            ThreadPoolExecutor(max_workers=3 if plan is not None else 2, thread_name_prefix='ping-pong') if realtime else None)
    if isolated:
        execution.update(backend='process', process_isolation=pool.metadata,
            timing='monotonic callback time plus IPC/dispatch/result receipt; warmed workers; rendering/startup excluded')
    futures = {}
    epoch = time.perf_counter()
    publications = SimpleQueue()
    wake = Event()
    publication_serial = 0
    planning_cost_s = .04

    def invoke(fn, value, stage, job):
        start = time.perf_counter()-epoch
        def emit(candidate):
            # Copy before crossing the worker/scheduler ownership boundary.
            publications.put((stage, job, deepcopy(candidate), time.perf_counter()-epoch))
            wake.set()
        try:
            result = fn(value, emit) if anytime and stage != 'detection' else fn(value)
            return result, start, time.perf_counter()-epoch
        finally:
            wake.set()

    def schedule(stage, job, value, fn, now):
        busy[stage] = True
        # Private ownership: callbacks may mutate their copy, never published history.
        value = deepcopy(value)
        if stage == 'solver' and config.receive_after_bounce and isinstance(value, dict):
            value['_planning_dispatch_s'] = time.perf_counter()-epoch if realtime else now
            value['_planning_allowance_s'] = max(.01,1.25*planning_cost_s)
        job[stage+'_dispatch_s'] = time.perf_counter()-epoch if realtime else now
        if realtime:
            future = pool.submit(stage, value, epoch) if isolated else pool.submit(invoke, fn, value, stage, job)
            futures[future] = (stage, job)
            future.add_done_callback(lambda completed: wake.set())
        else:
            complete(stage, job, fn(value), now, now)

    def complete(stage, job, result, start, actual_end):
        nonlocal planning_cost_s
        if stage != 'detection' and result is None:
            value, duration = None, 0.
        else:
            value, duration = result
        duration = float(duration)
        if not math.isfinite(duration) or duration < 0:
            raise ValueError('callback duration must be finite and nonnegative')
        extra = (config.detection_extra_ms if stage == 'detection' else
                 config.solver_extra_ms if stage == 'solver' else 0.)/1000
        end = max(actual_end, start+duration)+extra
        if stage == 'solver' and config.receive_after_bounce:
            planning_cost_s = max(actual_end-start,duration)
        job[stage+'_start_s'] = start
        job[stage+'_end_s'] = end
        job[stage if stage=='detection' else stage+'_result'] = value
        if loops and stage != 'detection':
            job['rail_step'] = loop_steps[stage]
            if isinstance(value, dict):
                detail = value.get('estimator', {}).get('evaluations', {}) if stage == 'estimation' else (value.get('return_plan') or {})
                job['optimizer_iterations'] = detail.get('iterations') if stage == 'estimation' else detail.get('optimizer_iterations')
                job['optimizer_converged'] = detail.get('optimizer_converged', False)
                job['provisional'] = bool(value.get('provisional'))
        lane = ('perception' if stage == 'detection' else
                'estimation' if stage == 'estimation' else
                'return_planning' if plan is not None else 'estimation_planning')
        trace.append(dict(stage=stage, lane=lane,
            start_s=start,end_s=end,id=job['id'],camera=job['camera'],capture_s=job['capture_s'],
            age_s=start-job['capture_s'],consumed_capture_ids=job.get('consumed_capture_ids',[]),
            source_revision=job.get('source_revision'), rail_step=job.get('rail_step'),
            optimizer_iterations=job.get('optimizer_iterations')))
        metrics[stage+'_busy_s'] += end-start
        metrics['worker_busy_s'] += end-start  # Sum of lane occupancy, NOT elapsed time.
        push(end,0,stage,(job,value))

    def dispatch_detection(now):
        if busy['detection']:
            return
        while fifo:
            c,d = fifo.popleft()
            cam = str(c.get('camera',''))
            job = dict(id=c['id'],camera=cam,capture_s=c['capture_s'],arrival_s=d['arrival_s'],status='detecting')
            jobs.append(job)
            schedule('detection',job,c,detect,now)
            return

    def dispatch_solver(now):
        nonlocal dirty, version
        if busy[estimate_stage] or not dirty:
            return
        dirty = False
        if loops and not allow_step('estimation', len(observations), now):
            return
        version += 1
        snapshot = deepcopy(observations)
        latest = snapshot[-1]
        # Separate job: detection and solve no longer have a one-to-one relationship.
        job = dict(id=('estimate:' if plan is not None else 'solve:')+str(version),camera=latest['camera'],capture_s=latest['capture_s'],
            observation_version=version,consumed_capture_ids=[o['id'] for o in snapshot],
            latest_capture_s=max(o['capture_s'] for o in snapshot),status='solving')
        job['source_revision'] = len(observations)
        jobs.append(job)
        if refresh is not None:
            refresh.start()
        schedule(estimate_stage,job,snapshot,solve,now)

    def dispatch_plan(now):
        nonlocal pending_plan, publication_serial
        if acquisition is not None and acquisition.commitment is not None:
            pending_plan = None
            return
        if busy['solver'] or pending_plan is None:
            return
        source, value = pending_plan
        pending_plan = None
        if loops and not allow_step('solver', source.get('estimate_revision'), now):
            return
        job = {k:deepcopy(source[k]) for k in ('camera','capture_s','observation_version',
               'consumed_capture_ids','latest_capture_s')}
        publication_serial += 1
        job.update(id=('plan:'+str(source['observation_version'])+':'+str(publication_serial)) if anytime else 'plan:'+str(source['observation_version']), status='planning',
                   estimate_id=source['id'], estimate_available_s=source['estimation_available_s'],
                   estimate_revision=source.get('estimate_revision'))
        if loops:
            value['rail_source_revision'] = source.get('estimate_revision')
            job['source_revision'] = source.get('estimate_revision')
            job['id'] += ':step:'+str(loop_steps['solver'])
        jobs.append(job)
        if (anytime or loops) and isinstance(value, dict):
            value['plan_epoch'] = blocked_version
        schedule('solver',job,value,plan,now)

    def allow_step(stage, source, now):
        # No new numerical work after the physical command deadline. Already
        # running work and the lossless frame FIFO still drain and are charged.
        key = (stage, source)
        if now+(config.command_ms+config.reaction_ms)/1000 >= config.hit_time_s:
            metrics['rail_deadline_stops'] += 1
            return False
        if loop_steps[stage] >= 128 or input_steps.get(key, 0) >= 16:
            metrics['rail_budget_stops'] += 1
            return False
        loop_steps[stage] += 1
        input_steps[key] = input_steps.get(key, 0)+1
        return True

    def publish(job, result, now):
        effective = now+(config.command_ms+config.reaction_ms)/1000
        expired = effective>config.hit_time_s
        update = dict(id=job['id'],available_s=now,effective_s=effective,
            capture_s=job['capture_s'],latest_capture_s=job['latest_capture_s'],
            observation_version=job['observation_version'],consumed_capture_ids=job['consumed_capture_ids'],
            result=deepcopy(result),expired=expired,activated=not expired)
        update['estimate_id'] = job.get('estimate_id')
        update['estimate_revision'] = job.get('estimate_revision')
        update['provisional'] = job.get('provisional', False)
        updates.append(update)
        if acquisition is not None:
            for when in acquisition.prepare(update):
                if when >= now:
                    push(when,.5,'receive_check',None)
        metrics['updates_expired' if expired else 'updates_activated'] += 1
        metrics['updates_eligible'] += int(not expired)
        trace.append(dict(stage='command',lane='command',start_s=now,end_s=effective,
            id=job['id'],camera=job['camera'],capture_s=job['capture_s'],activated=not expired,expired=expired))

    def accept_estimate(job, result, now):
        nonlocal blocked_version, pending_plan, estimate_revision
        estimate_revision += 1
        job['estimate_revision'] = estimate_revision
        estimates.append(dict(id=job['id'], available_s=now,
            provisional=job.get('provisional', False),
            observation_version=job['observation_version'], result=deepcopy(result)))
        if acquisition is not None:
            push(now+(config.command_ms+config.reaction_ms)/1000,.5,'receive_check',None)
        if isinstance(result, dict) and result.get('blocks_previous_plan'):
            blocked_version = job['observation_version']
            publish(job, result, now)
            pending_plan = None
        elif job['observation_version'] > blocked_version:
            if pending_plan is not None:
                metrics['planner_requests_coalesced'] += 1
            pending_plan = (job, deepcopy(result))
        dispatch_plan(now)

    try:
        while events or futures or not publications.empty():
            if realtime:
                wake.clear()
                while True:
                    try:
                        stage, source, candidate, available = publications.get_nowait()
                    except Empty:
                        break
                    publication_serial += 1
                    job = {k:deepcopy(source[k]) for k in ('camera','capture_s',
                        'observation_version','consumed_capture_ids','latest_capture_s')}
                    job.update(id=source['id']+':update:'+str(publication_serial),
                        provisional=True, parent_job_id=source['id'])
                    if stage == 'estimation':
                        job['estimation_available_s'] = available
                    else:
                        job['estimate_id'] = source['estimate_id']
                        job['estimate_revision'] = source.get('estimate_revision')
                        available += config.solver_extra_ms/1000
                    jobs.append(job)
                    push(available, 0, 'estimate_update' if stage == 'estimation' else 'plan_update', (job,candidate))
                # Discover completed callbacks before advancing availability. No future inputs.
                for future in list(futures):
                    if future.done():
                        stage,job = futures.pop(future)
                        result,start,end = future.result()  # Propagate failures; finally drains workers.
                        if isolated:
                            job[stage+'_callback_end_s'] = end
                            # Include serialization, IPC and scheduler receipt in availability.
                            end = max(end, time.perf_counter()-epoch)
                        complete(stage,job,result,start,end)
                now = time.perf_counter()-epoch
                if not events or events[0][0] > now:
                    timeout = max(0.,events[0][0]-now) if events else None
                    if futures:
                        wake.wait(timeout=timeout)
                    elif timeout is not None:
                        time.sleep(timeout)
                    continue
            at,_,_,kind,data = heapq.heappop(events)
            now = max(at,time.perf_counter()-epoch) if realtime else at
            if kind == 'capture':
                if acquisition is None or acquisition.accepts(data['capture_s']):
                    data['payload'] = capture_provider(data)
            elif kind == 'delivery':
                c,d = data
                if acquisition is not None and not acquisition.accepts(c['capture_s']):
                    continue
                metrics['delivered'] += 1
                fifo.append((c,d))
                dispatch_detection(now)
            elif kind == 'receive_check':
                previous = acquisition.commitment
                commitment = acquisition.check(now)
                if capture_provider is not None and previous is None and commitment is not None:
                    chosen = next(u for u in updates if u['id'] == commitment['update_id'])
                    capture_provider.commit(deepcopy(chosen), commitment['capture_end_s'])
            elif kind == 'detection':
                job,value = data
                busy['detection'] = False
                job['status'] = 'detected'
                metrics['detections_completed'] += 1
                observations.append(dict(id=job['id'],camera=job['camera'],capture_s=job['capture_s'],available_s=now,observation=deepcopy(value)))
                observations.sort(key=lambda o:(o['capture_s'],str(o['camera']),str(o['id'])))
                if dirty:
                    metrics['solver_requests_coalesced'] += 1
                dirty = True
                if refresh is not None and busy['estimation']:
                    refresh.request()
                dispatch_solver(now)
                dispatch_detection(now)
            elif kind == 'estimate_update':
                job, result = data
                job['status'] = 'provisional_estimate'
                metrics['provisional_estimates'] += 1
                accept_estimate(job, result, now)
            elif kind == 'plan_update':
                job, result = data
                job['status'] = 'provisional_solution'
                if job['observation_version'] > blocked_version and job.get('estimate_revision') == estimate_revision:
                    metrics['provisional_solutions'] += 1
                    publish(job, result, now)
                else:
                    job['status'] = 'invalidated_by_estimate'
                    metrics['superseded_solutions'] += 1
            elif kind == 'estimation':
                job, result = data
                busy['estimation'] = False
                job['status'] = 'estimated'
                job['estimation_available_s'] = now
                if refresh is not None:
                    detail = refresh.finish(result)
                    job['refresh'] = detail
                    if detail['interrupted']:
                        job['status'] = 'interrupted_for_refresh'
                        metrics['estimation_interruptions'] += 1
                        costs = detail['interrupted_evaluations']
                        metrics['interrupted_nfev'] += costs['solver_nfev']
                        metrics['interrupted_rollouts'] += costs['sensitivity_rollouts']
                if result is not None:
                    metrics['estimates_completed'] += 1
                    if not (loops and isinstance(result, dict) and result.get('rail_publish') is False):
                        accept_estimate(job, result, now)
                    if loops and isinstance(result, dict) and result.get('rail_continue', False):
                        dirty = True
                dispatch_solver(now)
            elif kind == 'solver':
                job,result = data
                busy['solver'] = False
                job['status'] = 'solved'
                if result is not None:
                    metrics['solves_completed'] += 1
                    if (plan is None or job['observation_version'] > blocked_version) and (
                            not (anytime or loops) or job.get('estimate_revision') == estimate_revision):
                        if loops and isinstance(result, dict) and 'return_plan' in result and result['return_plan'] is None and not result.get('blocks_previous_plan'):
                            job['status'] = 'no_feasible_candidate'
                        else:
                            publish(job, result, now)
                    else:
                        job['status'] = 'invalidated_by_estimate'
                        if loops:
                            job['rejected_candidate'] = dict(reason='newer_estimate_requires_revalidation',
                                source_revision=job.get('estimate_revision'), newest_revision=estimate_revision,
                                had_feasible_plan=isinstance(result, dict) and result.get('return_plan') is not None)
                        metrics['superseded_solutions'] += int(anytime or loops)
                if loops and result is not None and result.get('rail_continue', False) and pending_plan is None and job.get('estimate_revision') == estimate_revision:
                    # Retain the immutable source fit, not a worker-mutated result.
                    source = dict(job, id=job['estimate_id'], estimation_available_s=job['estimate_available_s'])
                    pending_plan = (source, deepcopy(result))
                if plan is not None:
                    dispatch_plan(now)
                else:
                    dispatch_solver(now)
            queued_items = list(fifo)
            queue_history.append(dict(time_s=now,pending_ids=[c['id'] for c,_ in queued_items],
                                      depth=len(queued_items),solver_pending=dirty,planner_pending=pending_plan is not None))
        if acquisition is not None:
            not_acquired = [d for d in deliveries if not acquisition.accepts(d['capture_s'])]
            deliveries = [d for d in deliveries if acquisition.accepts(d['capture_s'])]
            metrics.update(captures=len(deliveries),captures_not_acquired=len(not_acquired))
            execution['receive_acquisition'] = dict(commitment=acquisition.commitment,
                not_acquired_ids=[d['id'] for d in not_acquired],
                scope='Acquisition stops at commitment; all earlier captured frames retain delivery/history.')
        return dict(jobs=jobs,updates=updates,trace=sorted(trace,key=lambda t:(t['start_s'],t['end_s'])),
            deliveries=sorted(deliveries,key=lambda d:(d['arrival_s'],str(d['id']))),metrics=metrics,execution=execution,
            observations=observations,estimates=estimates,queue_history=queue_history)
    finally:
        if pool is not None:
            if isolated:
                pool.shutdown()
            else:
                pool.shutdown(wait=True,cancel_futures=True)
