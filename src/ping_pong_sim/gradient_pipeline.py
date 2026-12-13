"""Latest-input worker-owned numerical iteration loops.

Inputs are immutable during ONE public numerical step, never a full solve.
Numerical sessions belong to their worker callable and retain their best state.
The scheduler owns causal acceptance and execution permission, not iterations.
"""
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from collections import deque
from queue import SimpleQueue, Empty
from threading import Condition, Event, get_native_id
import heapq
import math
import sys
import os
import random
import time


def run_gradient(captures, config, detect, solve, seed, *, realtime=False, plan=None):
    if not realtime or plan is None:
        raise ValueError('gradient_rails requires real independent estimation and return-hit workers')
    captures=[dict(c) for c in captures]
    if len({c['id'] for c in captures})!=len(captures):raise ValueError('capture ids must be unique')
    if any(not math.isfinite(float(c['capture_s'])) or c['capture_s']<0 for c in captures):raise ValueError('capture times must be finite and nonnegative')
    rng = random.Random(seed)
    deliveries = [dict(id=c['id'], camera=c['camera'], capture_s=c['capture_s'],
        arrival_s=max(float(c['capture_s']), c['capture_s'] +
            (config.delivery_ms+rng.uniform(-config.jitter_ms, config.jitter_ms))/1000)) for c in captures]
    events = []
    serial = 0
    def push(at, kind, value):
        nonlocal serial
        serial += 1
        heapq.heappush(events, (at, serial, kind, value))
    for c, d in zip(captures, deliveries):
        push(d['arrival_s'], 'delivery', (c, d))
    jobs, trace, observations, estimates, updates, handoffs, queue_history = [], [], [], [], [], [], []
    metrics = dict(captures=len(captures), delivered=0, stale_dropped=0, queue_dropped=0,
        detections_completed=0, solves_completed=0, estimates_completed=0,
        updates_eligible=0, updates_activated=0, updates_expired=0,
        worker_busy_s=0., detection_busy_s=0., estimation_busy_s=0., solver_busy_s=0.,
        solver_requests_coalesced=0, planner_requests_coalesced=0,
        stale_estimates_rejected=0, superseded_solutions=0,
        provisional_estimates=0, provisional_solutions=0,
        estimation_interruptions=0, interrupted_nfev=0, interrupted_rollouts=0,
        rail_budget_stops=0, rail_deadline_stops=0,
        gradient_worker_submissions=2, gradient_steps=0,
        numerical_backlog_deferrals=0, numerical_backlog_allowances=0)
    if not sys.platform.startswith('linux') or not hasattr(os, 'setpriority'):
        raise RuntimeError('gradient_rails requires Linux per-thread nice priorities; no equal-priority fallback')
    base_nice = os.getpriority(os.PRIO_PROCESS, get_native_id())
    increment = min(5, (19-base_nice)//2)
    if increment < 1:
        raise RuntimeError('Cannot establish image > flight > return thread priority from current nice level')
    requested_nice = dict(perception=base_nice, estimation=base_nice+increment, solver=base_nice+2*increment)
    execution = dict(backend='threaded', timing='monotonic wall time; rendering excluded; gradient, validation, export and handling charged',
        lanes=['perception','estimation','return_planning'],
        gradient_rails=dict(enabled=True, worker_model='two continuous worker-owned gradient loops; latest full snapshot at every boundary',
            numerical_update='one fixed-rate projected gradient-descent proposal per numerical iteration; no optimizer calls',
            stop='finite-demo command/reaction deadline only; no convergence wait or iteration-count cap'),
        priority=dict(backend='Linux per-thread nice', requested=requested_nice, observed={},
            guarantee='OS weighted scheduling priority, not strict real-time preemption; Python GIL can cause priority inversion',
            library_thread_environment={k:os.environ.get(k) for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS')}))
    def set_lane_priority(lane):
        tid=get_native_id()
        os.setpriority(os.PRIO_PROCESS,tid,requested_nice[lane])
        observed=os.getpriority(os.PRIO_PROCESS,tid)
        if observed!=requested_nice[lane]:
            raise RuntimeError('Requested per-thread priority was not applied')
        execution['priority']['observed'][lane]=dict(native_thread_id=tid,nice=observed,
            scheduling_policy=os.sched_getscheduler(tid))
        return observed
    condition, wake = Condition(), Event()
    completed = SimpleQueue()
    latest = dict(estimation=None, solver=None)
    state = {lane:dict(active=False, revision=None, wait_for_input=False, input_steps=0, total=0)
             for lane in ('estimation','solver')}
    shared = dict(stop=False, backlog=False, detections=0)
    fifo = deque()
    detector_future = None
    detector_job = None
    detector_pending = False
    estimate_revision = 0
    blocked_revision = 0
    accepted_segment = None
    epoch = time.perf_counter()
    deadline = epoch+max(0., config.hit_time_s-(config.command_ms+config.reaction_ms)/1000)
    pool = ThreadPoolExecutor(max_workers=3, thread_name_prefix='gradient-rail')

    def needs_step(lane):
        source = latest[lane]
        st = state[lane]
        return (source is not None and time.perf_counter() < deadline and
                (source[0] != st['revision'] or not st['wait_for_input']))

    def worker(lane, fn):
        try:
            nice=set_lane_priority(lane)
            while True:
                with condition:
                    while not shared['stop']:
                        st=state[lane]
                        if needs_step(lane):
                            revision,value,source=latest[lane]
                            changed=revision!=st['revision']
                            st['input_steps']=1 if changed else st['input_steps']+1
                            st['revision']=revision
                            st['total']+=1
                            st['active']=True
                            step,input_step=st['total'],st['input_steps']
                            read_s=time.perf_counter()-epoch
                            break
                        condition.wait()
                    else:
                        return
                start=time.perf_counter()-epoch
                job=dict(source,id=('estimate:' if lane=='estimation' else 'plan:')+str(step),
                    status='estimating' if lane=='estimation' else 'planning',
                    rail_step=step,input_step=input_step,input_changed=changed,
                    read_revision=revision,read_s=read_s,worker_owned_iteration=True,
                    native_thread_id=get_native_id(),thread_nice=nice)
                job['source_revision' if lane=='estimation' else 'estimate_revision']=revision
                result=fn(deepcopy(value))
                value_out,duration=(None,0.) if result is None else result
                duration=float(duration)
                if not math.isfinite(duration) or duration<0:
                    raise ValueError('step duration must be finite and nonnegative')
                extra=config.solver_extra_ms/1000 if lane=='solver' else 0.
                value_out=deepcopy(value_out)
                end=max(time.perf_counter()-epoch,start+duration)+extra
                job[lane+'_start_s'],job[lane+'_end_s']=start,end
                job[lane+'_result']=value_out
                if isinstance(value_out,dict):
                    job['gradient_step']=deepcopy(value_out.get('gradient_step'))
                completed.put(('step',(lane,job,value_out,end)))
                wake.set()
                with condition:
                    while not shared['stop'] and time.perf_counter()-epoch<end:
                        condition.wait(timeout=max(0.,epoch+end-time.perf_counter()))
                    st['active']=False
                    st['wait_for_input']=(value_out is None or bool(value_out.get('rail_wait_for_input')))
                    if time.perf_counter()>=deadline:
                        metrics['rail_deadline_stops']+=1
                wake.set()
                # Cooperative GIL handoff, not a scheduler resubmission or fixed sleep budget.
                time.sleep(0)
        except BaseException as exc:
            with condition:
                state[lane]['active']=False
                shared['stop']=True
                condition.notify_all()
            completed.put(('error',exc))
            wake.set()

    pool.submit(worker, 'estimation', solve)
    pool.submit(worker, 'solver', plan)

    def queue_input(lane, revision, value, source):
        with condition:
            if latest[lane] is not None and latest[lane][0] != state[lane]['revision']:
                metrics['solver_requests_coalesced' if lane=='estimation' else 'planner_requests_coalesced'] += 1
            latest[lane] = (revision, deepcopy(value), deepcopy(source))
            condition.notify_all()

    def update_backlog():
        with condition:
            shared['backlog'] = bool(fifo or detector_future is not None or detector_pending)
            shared['detections'] = len(observations)
            condition.notify_all()

    def start_detection():
        nonlocal detector_future, detector_job
        if detector_future is not None or detector_pending or not fifo:
            return
        c, d = fifo.popleft()
        detector_job = dict(id=c['id'], camera=c['camera'], capture_s=c['capture_s'],
            arrival_s=d['arrival_s'], status='detecting', detection_start_s=time.perf_counter()-epoch)
        def detect_in_lane():
            if 'perception' not in execution['priority']['observed']:
                set_lane_priority('perception')
            return detect(c)
        detector_future = pool.submit(detect_in_lane)
        detector_future.add_done_callback(lambda done: wake.set())
        update_backlog()

    def publish(job, result, now, *, control=False):
        effective = now+(config.command_ms+config.reaction_ms)/1000
        expired = effective > config.hit_time_s
        uid = job['id']+':awaiting-revalidation' if control else job['id']
        update = dict(id=uid, available_s=now, effective_s=effective,
            capture_s=job['capture_s'], latest_capture_s=job['latest_capture_s'],
            observation_version=job['observation_version'], consumed_capture_ids=job['consumed_capture_ids'],
            estimate_id=job.get('estimate_id'), estimate_revision=job.get('estimate_revision'),
            result=deepcopy(result), expired=expired, activated=not expired,
            provisional=bool(result.get('provisional')), control_only=control)
        updates.append(update)
        metrics['updates_expired' if expired else 'updates_activated'] += 1
        metrics['updates_eligible'] += int(not expired)
        trace.append(dict(stage='command', lane='command', start_s=now, end_s=effective,
            id=uid, camera=job['camera'], capture_s=job['capture_s'], activated=not expired, expired=expired))

    try:
        while True:
            wake.clear()
            while True:
                try:
                    kind, value = completed.get_nowait()
                except Empty:
                    break
                if kind == 'error':
                    raise value
                lane, job, result, available = value
                jobs.append(job)
                metrics['gradient_steps'] += 1
                metrics[lane+'_busy_s'] += job[lane+'_end_s']-job[lane+'_start_s']
                metrics['worker_busy_s'] += job[lane+'_end_s']-job[lane+'_start_s']
                trace.append(dict(stage=lane, lane='estimation' if lane=='estimation' else 'return_planning',
                    id=job['id'], camera=job['camera'], capture_s=job['capture_s'],
                    start_s=job[lane+'_start_s'], end_s=job[lane+'_end_s'],
                    source_revision=job.get('source_revision'), estimate_revision=job.get('estimate_revision'),
                    consumed_capture_ids=job['consumed_capture_ids'], rail_step=job['rail_step']))
                push(available, 'step', (lane, job, result))
            if detector_future is not None and detector_future.done():
                result, duration = detector_future.result()
                duration = float(duration)
                if not math.isfinite(duration) or duration < 0:
                    raise ValueError('detector duration must be finite and nonnegative')
                job = detector_job
                job['detection_end_s'] = max(time.perf_counter()-epoch,job['detection_start_s']+float(duration))+config.detection_extra_ms/1000
                job['detection'] = result
                job['thread_priority']=deepcopy(execution['priority']['observed'].get('perception'))
                jobs.append(job)
                metrics['detection_busy_s'] += job['detection_end_s']-job['detection_start_s']
                metrics['worker_busy_s'] += job['detection_end_s']-job['detection_start_s']
                trace.append(dict(stage='detection',lane='perception',id=job['id'],camera=job['camera'],capture_s=job['capture_s'],
                    start_s=job['detection_start_s'],end_s=job['detection_end_s']))
                # Keep the detector logically busy until its charged availability event.
                detector_future = None
                detector_job = None
                detector_pending = True
                push(job['detection_end_s'], 'detection', (job,result))
                update_backlog()
            now = time.perf_counter()-epoch
            if events and events[0][0] <= now:
                _, _, kind, data = heapq.heappop(events)
                now = time.perf_counter()-epoch
                if kind == 'delivery':
                    metrics['delivered'] += 1
                    fifo.append(data)
                    start_detection()
                elif kind == 'detection':
                    detector_pending = False
                    job, value = data
                    job['status'] = 'detected'
                    metrics['detections_completed'] += 1
                    observations.append(dict(id=job['id'],camera=job['camera'],capture_s=job['capture_s'],
                        available_s=now,observation=deepcopy(value)))
                    observations.sort(key=lambda o:(o['capture_s'],str(o['camera']),str(o['id'])))
                    handoffs.append(dict(source='image',destination='incoming_estimation',available_s=now,id=job['id'],kind='observation',provisional=False))
                    source = dict(camera=job['camera'],capture_s=job['capture_s'], latest_capture_s=max(o['capture_s'] for o in observations),
                        observation_version=len(observations), consumed_capture_ids=[o['id'] for o in observations])
                    queue_input('estimation',len(observations),observations,source)
                    start_detection()
                elif kind == 'step':
                    lane, job, result = data
                    if result is None or result.get('rail_publish') is False:
                        job['status'] = 'no_publishable_candidate'
                    elif lane == 'estimation':
                        metrics['estimates_completed'] += 1
                        job['newer_upstream_at_completion']=job['source_revision']<len(observations)
                        estimate_revision += 1
                        job.update(status='estimated',estimation_available_s=now,estimate_revision=estimate_revision,
                            publication_available_s=now, provisional=bool(result.get('provisional')))
                        estimates.append(dict(id=job['id'],available_s=now,provisional=job['provisional'],
                            observation_version=job['observation_version'],result=deepcopy(result)))
                        hold = bool(result.get('blocks_previous_plan'))
                        handoffs.append(dict(source='incoming_estimation',destination='return_hit',available_s=now,
                            id=job['id'],kind='safety_hold' if hold else 'estimate',provisional=job['provisional']))
                        segment=((result.get('table_hit') or {}).get('segment'),result.get('plan_epoch'))
                        if hold:
                            blocked_revision=estimate_revision
                            publish(job,result,now)
                        elif accepted_segment is not None and segment!=accepted_segment:
                            blocked_revision=estimate_revision-1
                            publish(job,dict(result,blocks_previous_plan=True,return_plan=None),now,control=True)
                        if not hold:
                            accepted_segment=segment
                        value = deepcopy(result)
                        value['rail_source_revision'] = estimate_revision
                        source = {k:deepcopy(job[k]) for k in ('camera','capture_s','observation_version','consumed_capture_ids','latest_capture_s','source_revision')}
                        source.update(estimate_id=job['id'],estimate_available_s=now)
                        queue_input('solver',estimate_revision,value,source)
                    else:
                        metrics['solves_completed'] += 1
                        job['newer_upstream_at_completion']=job['estimate_revision']!=estimate_revision
                        if job['estimate_revision'] <= blocked_revision:
                            job['status'] = 'invalidated_by_segment_hold'
                            metrics['superseded_solutions'] += 1
                        elif result.get('return_plan') is not None:
                            job.update(status='solved',publication_available_s=now)
                            publish(job,result,now)
                        else:
                            job['status'] = 'no_feasible_candidate'
                update_backlog()
                queue_history.append(dict(time_s=now,pending_ids=[c['id'] for c,_ in fifo],depth=len(fifo),
                    solver_pending=needs_step('estimation'),planner_pending=needs_step('solver')))
                continue
            with condition:
                pending = any(st['active'] or needs_step(lane) for lane,st in state.items())
            if not events and detector_future is None and not fifo and completed.empty() and not pending:
                break
            timeout = max(0.,events[0][0]-now) if events else (max(0.,deadline-time.perf_counter()) if time.perf_counter()<deadline else None)
            wake.wait(timeout=timeout)
        return dict(jobs=jobs,updates=updates,trace=sorted(trace,key=lambda t:(t['start_s'],t['end_s'])),
            deliveries=sorted(deliveries,key=lambda d:(d['arrival_s'],str(d['id']))),metrics=metrics,execution=execution,
            observations=observations,estimates=estimates,handoffs=handoffs,queue_history=queue_history)
    finally:
        with condition:
            shared['stop'] = True
            condition.notify_all()
        pool.shutdown(wait=True,cancel_futures=True)
