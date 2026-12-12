"""Causal perception/solver lanes with virtual fixtures and actual threaded execution."""
from concurrent.futures import ThreadPoolExecutor, ProcessPoolExecutor
import multiprocessing
import os
from copy import deepcopy
from collections import deque
import heapq
import inspect
import math
import random
import time
from queue import SimpleQueue, Empty, Queue
from threading import Event


_DETECTOR_INIT = {'affinity_cpus': None, 'threadpool_limit': None}


class PersistentBoundaryControl:
    """Cooperative public-optimizer boundary policy for one immutable input."""

    def __init__(self, *, deadline, source_revision, current_revision, backlog, changed):
        self.deadline = deadline
        self.source_revision = source_revision
        self.current_revision = current_revision
        self.backlog = backlog
        self.changed = changed

    def check(self):
        while True:
            if self.current_revision() > self.source_revision:
                return 'newer_input'
            remaining = self.deadline - time.perf_counter()
            if remaining <= 0:
                return 'deadline'
            if not self.backlog():
                return None
            # Preserve this SciPy call while the independent detector drains.
            self.changed.clear()
            if self.current_revision() > self.source_revision or not self.backlog():
                continue
            self.changed.wait(timeout=remaining)


def _detector_process_init():
    """Apply best-effort worker-local limits; never alter the parent process."""
    try:
        allowed = sorted(os.sched_getaffinity(0))
        if len(allowed) >= 2:
            os.sched_setaffinity(0, {allowed[0]})
        _DETECTOR_INIT['affinity_cpus'] = sorted(os.sched_getaffinity(0))
    except (AttributeError, OSError):
        pass
    try:
        from threadpoolctl import threadpool_limits
        threadpool_limits(limits=1)
        _DETECTOR_INIT['threadpool_limit'] = 1
    except ImportError:
        pass


def _process_warmup(detector):
    # Unpickling the actual callable imports its numerical modules before time0.
    # Apply limits again now that those native libraries have been loaded.
    from threadpoolctl import threadpool_limits
    threadpool_limits(limits=1)
    _DETECTOR_INIT['threadpool_limit'] = 1
    return dict(pid=os.getpid(), **_DETECTOR_INIT)


def run_concurrent(captures, config, detect, solve, seed, *, realtime=False, plan=None, refresh=None, anytime=False):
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
    handoffs = []
    queue_history = []
    fifo = deque()
    estimate_stage = 'estimation' if plan is not None else 'solver'
    busy = {'detection':False, 'solver':False, 'estimation':False}
    estimates, pending_plan = [], None
    blocked_version = -1
    estimate_revision = 0
    dirty = False
    version = 0
    metrics = dict(captures=len(captures), delivered=0, stale_dropped=0, queue_dropped=0,
        detections_completed=0, solves_completed=0, updates_eligible=0, updates_activated=0,
        updates_expired=0, worker_busy_s=0., detection_busy_s=0., solver_busy_s=0., solver_requests_coalesced=0,
        stale_estimates_rejected=0)
    metrics.update(estimation_busy_s=0., estimates_completed=0, planner_requests_coalesced=0,
                   estimation_interruptions=0, interrupted_nfev=0, interrupted_rollouts=0)
    execution = dict(backend='threaded' if realtime else 'virtual',
        timing='monotonic elapsed time including concurrent callback contention and dispatch; rendering excluded' if realtime else
               'modeled concurrent lanes using callback-reported costs; not measured concurrent throughput',
        lanes=['perception','estimation','return_planning'] if plan is not None else ['perception','estimation_planning'])
    execution['anytime'] = anytime
    execution['persistent_rails'] = dict(enabled=bool(config.persistent_rails),
        worker_model='one scheduler-submitted, worker-owned mailbox loop per numerical lane; idle workers block until work or shutdown',
        solver_calls='one uninterrupted public SciPy solve per immutable input snapshot; callbacks publish without ending the call',
        successor_policy='worker consumes coalesced newest immutable snapshot after current call; observations remain FIFO')
    execution['protect_detection'] = dict(enabled=bool(config.protect_detection),
        backend='spawn_process' if config.protect_detection else 'thread',
        startup_excluded_s=None, worker_pid=None, affinity='best_effort_worker_local',
        affinity_cpus=None, worker_threadpool_limit=None,
        note='startup is measured separately after worker warmup; process dispatch/serialization is in parent wall time')
    execution['rail_loops'] = dict(enabled=loops, max_steps_per_input=16, max_steps_per_lane=128,
        continuation='warm-started public SciPy slices; optimizer internal state is not retained')
    loop_steps = {'estimation': 0, 'solver': 0}
    input_steps = {}
    metrics.update(rail_budget_stops=0, rail_deadline_stops=0)
    metrics.update(provisional_estimates=0, provisional_solutions=0, superseded_solutions=0,
                   persistent_worker_submissions=0, persistent_objectives=0)
    execution['estimator_refresh'] = dict(enabled=refresh is not None,
        min_iterations=None if refresh is None else refresh.min_iterations,
        max_consecutive_interruptions=None if refresh is None else refresh.max_interruptions)
    pool = ThreadPoolExecutor(max_workers=3 if plan is not None else 2, thread_name_prefix='ping-pong') if realtime else None
    detector_pool = None
    numerical_cpus = None
    if config.protect_detection:
        try:
            allowed = sorted(os.sched_getaffinity(0))
            if len(allowed) >= 2:
                numerical_cpus = allowed[1:]
        except (AttributeError, OSError):
            pass
    numerical_thread_env = {name: os.environ.get(name) for name in
        ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')}
    startup_thread_limit = (1 if all(value == '1' for value in numerical_thread_env.values()) else None)
    execution['protect_detection'].update(numerical_affinity_cpus=numerical_cpus,
        numerical_threadpool_limit=startup_thread_limit,
        numerical_thread_environment=numerical_thread_env,
        backlog_allowance_every_detections=4,
        isolation='application affinity separation only; not exclusive host CPUs')
    metrics.update(numerical_backlog_deferrals=0, numerical_backlog_allowances=0)
    backlog_last = {'estimation': -4, 'solver': -4}
    detector_startup_s = 0.
    if realtime and config.protect_detection:
        detector_start = time.perf_counter()
        detector_pool = ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context('spawn'),
                                            initializer=_detector_process_init)
        # Force spawn and initialization before the measured scheduler epoch.
        try:
            detector_info = detector_pool.submit(_process_warmup, detect).result()
        except BaseException:
            detector_pool.shutdown(wait=True, cancel_futures=True)
            raise
        detector_pid = detector_info['pid']
        detector_startup_s = time.perf_counter()-detector_start
    futures = {}
    persistent_mailboxes = {}
    persistent_done = SimpleQueue()
    epoch = time.perf_counter()
    publications = SimpleQueue()
    wake = Event()
    boundary_wake = Event()
    publication_serial = 0

    def invoke(fn, value, stage, job, control=None):
        start = time.perf_counter()-epoch
        def emit(candidate):
            # Copy before crossing the worker/scheduler ownership boundary.
            publications.put((stage, job, deepcopy(candidate), time.perf_counter()-epoch))
            wake.set()
        original_affinity = None
        if numerical_cpus is not None and stage != 'detection':
            try:
                original_affinity = os.sched_getaffinity(0)
                os.sched_setaffinity(0, numerical_cpus)
                job['worker_affinity_cpus'] = sorted(os.sched_getaffinity(0))
            except (AttributeError, OSError) as exc:
                job['affinity_error'] = str(exc)
        try:
            if control is not None:
                try:
                    params = inspect.signature(fn).parameters.values()
                    accepts_control = any(p.kind is p.VAR_POSITIONAL for p in params) or sum(
                        p.kind in (p.POSITIONAL_ONLY, p.POSITIONAL_OR_KEYWORD) for p in params) >= 3
                except (TypeError, ValueError):
                    accepts_control = False
                result = fn(value, emit, control) if accepts_control else fn(value, emit)
            else:
                result = fn(value, emit) if anytime and stage != 'detection' else fn(value)
            return result, start, time.perf_counter()-epoch
        finally:
            if original_affinity is not None:
                os.sched_setaffinity(0, original_affinity)
            wake.set()

    def persistent_worker(stage, mailbox):
        """Own a numerical lane across objectives and wait while its mailbox is empty."""
        while True:
            item = mailbox.get()
            if item is None:
                return
            job, fn, value, control = item
            try:
                persistent_done.put((stage, job, invoke(fn, value, stage, job, control), None))
            except BaseException as exc:
                persistent_done.put((stage, job, None, exc))
            wake.set()

    def schedule(stage, job, value, fn, now):
        busy[stage] = True
        dispatched = time.perf_counter()
        # Private ownership: callbacks may mutate their copy, never published history.
        value = deepcopy(value)
        if realtime:
            if stage == 'detection' and detector_pool is not None:
                submitted = dispatched
                future = detector_pool.submit(fn, value)
                futures[future] = (stage, job, submitted)
                future.add_done_callback(lambda completed: wake.set())
            elif config.persistent_rails and stage in ('estimation', 'solver'):
                mailbox = persistent_mailboxes.get(stage)
                if mailbox is None:
                    mailbox = Queue()
                    persistent_mailboxes[stage] = mailbox
                    pool.submit(persistent_worker, stage, mailbox)
                    metrics['persistent_worker_submissions'] += 1
                metrics['persistent_objectives'] += 1
                control = PersistentBoundaryControl(
                    deadline=epoch + max(0., config.hit_time_s -
                        (config.command_ms + config.reaction_ms)/1000),
                    source_revision=(job.get('estimate_revision', 0) if stage == 'solver'
                                     else job.get('source_revision', 0)),
                    current_revision=(lambda: estimate_revision) if stage == 'solver' else (lambda: len(observations)),
                    backlog=lambda: bool(config.protect_detection and (fifo or busy['detection'])),
                    changed=boundary_wake)
                mailbox.put((job, fn, value, control))
            else:
                future = pool.submit(invoke, fn, value, stage, job)
                futures[future] = (stage, job, None)
                future.add_done_callback(lambda completed: wake.set())
        else:
            complete(stage, job, fn(value), now, now)

    def complete(stage, job, result, start, actual_end):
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
            boundary_wake.set()
            cam = str(c.get('camera',''))
            job = dict(id=c['id'],camera=cam,capture_s=c['capture_s'],arrival_s=d['arrival_s'],status='detecting')
            jobs.append(job)
            schedule('detection',job,c,detect,now)
            return

    def dispatch_solver(now):
        nonlocal dirty, version
        if busy[estimate_stage] or not dirty:
            return
        if config.persistent_rails and now+(config.command_ms+config.reaction_ms)/1000 >= config.hit_time_s:
            dirty = False
            metrics['rail_deadline_stops'] += 1
            return
        if defer_for_detection('estimation'):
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
        if busy['solver'] or pending_plan is None:
            return
        if defer_for_detection('solver'):
            return
        source, value = pending_plan
        pending_plan = None
        if config.persistent_rails and now+(config.command_ms+config.reaction_ms)/1000 >= config.hit_time_s:
            metrics['rail_deadline_stops'] += 1
            return
        if loops and not allow_step('solver', source.get('estimate_revision'), now):
            return
        job = {k:deepcopy(source[k]) for k in ('camera','capture_s','observation_version',
               'consumed_capture_ids','latest_capture_s')}
        publication_serial += 1
        job.update(id=('plan:'+str(source['observation_version'])+':'+str(publication_serial)) if anytime else 'plan:'+str(source['observation_version']), status='planning',
                   estimate_id=source['id'], estimate_available_s=source['estimation_available_s'],
                   estimate_revision=source.get('estimate_revision'),
                   source_revision=source.get('source_revision', 0))
        if loops:
            value['rail_source_revision'] = source.get('estimate_revision')
            job['source_revision'] = source.get('estimate_revision')
            job['id'] += ':step:'+str(loop_steps['solver'])
        jobs.append(job)
        if (anytime or loops) and isinstance(value, dict):
            value['plan_epoch'] = blocked_version
        schedule('solver',job,value,plan,now)

    def defer_for_detection(stage):
        # A busy detector alone is not backlog: preserve useful overlap.
        if not config.protect_detection or not fifo:
            return False
        completed = metrics['detections_completed']
        if completed-backlog_last[stage] >= 4:
            backlog_last[stage] = completed
            metrics['numerical_backlog_allowances'] += 1
            return False
        metrics['numerical_backlog_deferrals'] += 1
        return True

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
        metrics['updates_expired' if expired else 'updates_activated'] += 1
        metrics['updates_eligible'] += int(not expired)
        trace.append(dict(stage='command',lane='command',start_s=now,end_s=effective,
            id=job['id'],camera=job['camera'],capture_s=job['capture_s'],activated=not expired,expired=expired))

    def accept_estimate(job, result, now):
        nonlocal blocked_version, pending_plan, estimate_revision
        estimate_revision += 1
        boundary_wake.set()
        job['estimate_revision'] = estimate_revision
        estimates.append(dict(id=job['id'], available_s=now,
            provisional=job.get('provisional', False),
            observation_version=job['observation_version'], result=deepcopy(result)))
        if isinstance(result, dict) and result.get('blocks_previous_plan'):
            blocked_version = job['observation_version']
            handoffs.append(dict(source='incoming_estimation', destination='return_hit',
                available_s=now, id=job['id'], kind='safety_hold',
                provisional=job.get('provisional', False)))
            publish(job, result, now)
            pending_plan = None
        elif job['observation_version'] > blocked_version:
            if pending_plan is not None:
                metrics['planner_requests_coalesced'] += 1
            pending_plan = (job, deepcopy(result))
            handoffs.append(dict(source='incoming_estimation', destination='return_hit',
                available_s=now, id=job['id'], kind='estimate',
                provisional=job.get('provisional', False)))
        dispatch_plan(now)

    if detector_pool is not None:
        execution['protect_detection'].update(startup_excluded_s=detector_startup_s, worker_pid=detector_pid,
            affinity_cpus=detector_info['affinity_cpus'],
            worker_threadpool_limit=detector_info['threadpool_limit'])
    try:
        while events or futures or not publications.empty() or any(busy.values()):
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
                    job['source_revision'] = source.get('source_revision', 0)
                    job.update(id=source['id']+':update:'+str(publication_serial),
                        provisional=True, parent_job_id=source['id'], callback_available_s=available)
                    if stage == 'estimation':
                        job['estimation_available_s'] = available
                    else:
                        job['estimate_id'] = source['estimate_id']
                        job['estimate_revision'] = source.get('estimate_revision')
                        available += config.solver_extra_ms/1000
                    jobs.append(job)
                    push(available, 0, 'estimate_update' if stage == 'estimation' else 'plan_update', (job,candidate))
                while True:
                    try:
                        stage, job, result, error = persistent_done.get_nowait()
                    except Empty:
                        break
                    if error is not None:
                        raise error
                    result, start, end = result
                    complete(stage, job, result, start, end)
                # Discover completed callbacks before advancing availability. No future inputs.
                for future in list(futures):
                    if future.done():
                        stage,job,submitted = futures.pop(future)
                        result = future.result()  # Propagate failures; finally drains workers.
                        if submitted is not None:
                            end = time.perf_counter()-epoch
                            job['detector_ipc_wall_s'] = max(0., end-(submitted-epoch))
                            job['detector_worker_pid'] = detector_pid
                            complete(stage,job,result,submitted-epoch,end)
                        else:
                            result,start,end = result
                            complete(stage,job,result,start,end)
                now = time.perf_counter()-epoch
                if not events or events[0][0] > now:
                    timeout = max(0.,events[0][0]-now) if events else None
                    if futures or any(busy.values()):
                        wake.wait(timeout=timeout)
                    elif timeout is not None:
                        time.sleep(timeout)
                    continue
            at,_,_,kind,data = heapq.heappop(events)
            now = max(at,time.perf_counter()-epoch) if realtime else at
            if kind == 'delivery':
                c,d = data
                metrics['delivered'] += 1
                fifo.append((c,d))
                boundary_wake.set()
                dispatch_detection(now)
            elif kind == 'detection':
                job,value = data
                busy['detection'] = False
                boundary_wake.set()
                job['status'] = 'detected'
                metrics['detections_completed'] += 1
                observations.append(dict(id=job['id'],camera=job['camera'],capture_s=job['capture_s'],available_s=now,observation=deepcopy(value)))
                observations.sort(key=lambda o:(o['capture_s'],str(o['camera']),str(o['id'])))
                handoffs.append(dict(source='image', destination='incoming_estimation' if plan is not None else 'return_hit',
                    available_s=now, id=job['id'], kind='observation', provisional=False))
                boundary_wake.set()
                if dirty:
                    metrics['solver_requests_coalesced'] += 1
                dirty = True
                if refresh is not None and busy['estimation']:
                    refresh.request()
                dispatch_solver(now)
                dispatch_detection(now)
            elif kind == 'estimate_update':
                job, result = data
                current_source = job.get('source_revision', 0) >= len(observations)
                preserve_hold = isinstance(result, dict) and result.get('blocks_previous_plan')
                if config.persistent_rails and not current_source and not preserve_hold:
                    job['status'] = 'rejected_stale_source'
                    metrics['stale_estimates_rejected'] += 1
                else:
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
                    current_source = job.get('source_revision', 0) >= len(observations)
                    preserve_hold = isinstance(result, dict) and result.get('blocks_previous_plan')
                    if (not config.persistent_rails or current_source or preserve_hold):
                        if not ((loops or config.persistent_rails) and isinstance(result, dict) and result.get('rail_publish') is False):
                            accept_estimate(job, result, now)
                    else:
                        job['status'] = 'rejected_stale_source'
                        metrics['stale_estimates_rejected'] += 1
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
            if config.protect_detection:
                # Deferred immutable inputs resume when the FIFO clears or a
                # bounded progress allowance opens, even without a new fit.
                dispatch_detection(now)
                dispatch_solver(now)
                dispatch_plan(now)
            queued_items = list(fifo)
            queue_history.append(dict(time_s=now,pending_ids=[c['id'] for c,_ in queued_items],
                                      depth=len(queued_items),solver_pending=dirty,planner_pending=pending_plan is not None))
        return dict(jobs=jobs,updates=updates,trace=sorted(trace,key=lambda t:(t['start_s'],t['end_s'])),
            deliveries=sorted(deliveries,key=lambda d:(d['arrival_s'],str(d['id']))),metrics=metrics,execution=execution,
            observations=observations,estimates=estimates,queue_history=queue_history,handoffs=handoffs)
    finally:
        for mailbox in persistent_mailboxes.values():
            mailbox.put(None)
        if pool is not None:
            pool.shutdown(wait=True,cancel_futures=True)
        if detector_pool is not None:
            detector_pool.shutdown(wait=True,cancel_futures=True)
