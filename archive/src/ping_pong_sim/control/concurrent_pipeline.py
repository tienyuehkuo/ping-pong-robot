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
from ping_pong_sim.control.process_lanes import ProcessCallback, ProcessLanes


def run_concurrent(
    captures,
    config,
    detect,
    solve,
    seed,
    *,
    realtime=False,
    plan=None,
    refresh=None,
    anytime=False,
    process_callbacks=None,
    capture_provider=None,
):
    """Run causal perception/estimation/planning lanes and return their history."""
    scheduler = _ConcurrentScheduler(
        captures,
        config,
        detect,
        solve,
        seed,
        realtime=realtime,
        plan=plan,
        refresh=refresh,
        anytime=anytime,
        process_callbacks=process_callbacks,
        capture_provider=capture_provider,
    )
    return scheduler.run()


class _ConcurrentScheduler:
    """Own one run's mutable state; workers receive only private snapshots.

    Event handlers execute on the scheduler thread. Workers publish copies via
    the queue and wake event; they do not mutate scheduling/history state.

    Detection history is lossless and capture-ordered. Estimation requests may
    coalesce; each dispatched estimate and plan owns a private input snapshot.
    """

    def __init__(
        self,
        captures,
        config,
        detect,
        solve,
        seed,
        *,
        realtime,
        plan,
        refresh,
        anytime,
        process_callbacks,
        capture_provider,
    ):
        self.config = config
        self.detect_callback = detect
        self.estimate_callback = solve
        self.realtime = realtime
        self.plan_callback = plan
        self.refresh = refresh
        self.anytime = anytime
        self.capture_provider = capture_provider
        self._configure_callbacks(process_callbacks)
        self._prepare_captures(captures, seed)
        self._seed_events()
        self._initialize_history()
        self._start_workers()

    def _configure_callbacks(self, process_callbacks):
        if self.capture_provider is not None and self.realtime:
            raise ValueError(
                'live stepped-world acquisition uses modeled scheduling, not realtime replay'
            )
        from ping_pong_sim.control.timing_config import _validate

        _validate(self.config)
        self.rail_loops = self.config.rail_loops
        if self.rail_loops and (
            not self.realtime or self.plan_callback is None or self.refresh is not None
        ):
            raise ValueError('rail_loops requires threaded separate lanes without refresh')
        if self.refresh is not None and self.plan_callback is None:
            raise ValueError('refresh requires separate estimation/planning lanes')
        if self.anytime and (not self.realtime or self.plan_callback is None):
            raise ValueError('anytime requires actual threaded separate lanes')
        self.detect_callback = self.detect_callback or (lambda c: (c.get('payload'), 0.0))
        self.estimate_callback = self.estimate_callback or (lambda obs: (list(obs), 0.0))
        estimate_stage = 'estimation' if self.plan_callback is not None else 'solver'
        self.callbacks = {
            'detection': self.detect_callback,
            estimate_stage: self.estimate_callback,
        }
        if self.plan_callback is not None:
            self.callbacks['solver'] = self.plan_callback
        if self.realtime and process_callbacks is not None:
            if set(process_callbacks) != set(self.callbacks):
                raise ValueError('process callback stages must match scheduler lanes')
            if not all(isinstance(fn, ProcessCallback) for fn in process_callbacks.values()):
                raise ValueError('process callbacks require spawn-safe ProcessCallback factories')
            self.callbacks = process_callbacks
        self.isolated = any(isinstance(fn, ProcessCallback) for fn in self.callbacks.values())
        if self.isolated and (
            not self.realtime
            or self.anytime
            or self.rail_loops
            or self.refresh is not None
            or not all(isinstance(fn, ProcessCallback) for fn in self.callbacks.values())
        ):
            raise ValueError('isolated lanes require realtime plain callbacks in every lane')

    def _prepare_captures(self, captures, seed):
        self.captures = sorted(
            (dict(capture) for capture in captures),
            key=lambda capture: (float(capture['capture_s']), str(capture['id'])),
        )
        if len({c['id'] for c in self.captures}) != len(self.captures):
            raise ValueError('capture ids must be unique')
        if any(
            not math.isfinite(float(c['capture_s'])) or c['capture_s'] < 0 for c in self.captures
        ):
            raise ValueError('capture time must be finite and nonnegative')
        rng = random.Random(seed)
        self.deliveries = []
        for capture in self.captures:
            delay_ms = self.config.delivery_ms + rng.uniform(
                -self.config.jitter_ms,
                self.config.jitter_ms,
            )
            arrival_s = max(
                float(capture['capture_s']),
                capture['capture_s'] + delay_ms / 1000,
            )
            self.deliveries.append(
                dict(
                    id=capture['id'],
                    camera=capture.get('camera'),
                    capture_s=float(capture['capture_s']),
                    arrival_s=arrival_s,
                )
            )

    def _seed_events(self):
        self.events = []
        self.serial = 0
        for capture, delivery in zip(self.captures, self.deliveries):
            if self.capture_provider is not None:
                self._push(capture['capture_s'], 0.75, 'capture', capture)
            self._push(delivery['arrival_s'], 1, 'delivery', (capture, delivery))

    def _initialize_history(self):
        self.jobs, self.updates, self.trace, self.observations = [], [], [], []
        self.queue_history = []
        self.detection_queue = deque()
        self.estimation_stage = 'estimation' if self.plan_callback is not None else 'solver'
        self.busy = {'detection': False, 'solver': False, 'estimation': False}
        self.estimates, self.pending_plan = [], None
        from ping_pong_sim.control.bounce_receive import ReceiveAcquisition

        self.acquisition = (
            ReceiveAcquisition(self.config, self.updates, self.estimates)
            if self.config.receive_after_bounce
            else None
        )
        self.blocked_observation_version = -1
        self.estimate_revision = 0
        self.estimation_pending = False
        self.observation_version = 0
        self.metrics = dict(
            captures=len(self.captures),
            delivered=0,
            stale_dropped=0,
            queue_dropped=0,
            detections_completed=0,
            solves_completed=0,
            updates_eligible=0,
            updates_activated=0,
            updates_expired=0,
            worker_busy_s=0.0,
            detection_busy_s=0.0,
            solver_busy_s=0.0,
            solver_requests_coalesced=0,
        )
        self.metrics.update(
            estimation_busy_s=0.0,
            estimates_completed=0,
            planner_requests_coalesced=0,
            estimation_interruptions=0,
            interrupted_nfev=0,
            interrupted_rollouts=0,
        )
        self.execution = dict(
            backend='threaded' if self.realtime else 'virtual',
            timing='monotonic elapsed time including concurrent callback contention and dispatch; rendering excluded'
            if self.realtime
            else 'modeled concurrent lanes using callback-reported costs; not measured concurrent throughput',
            lanes=['perception', 'estimation', 'return_planning']
            if self.plan_callback is not None
            else ['perception', 'estimation_planning'],
        )
        self.execution['anytime'] = self.anytime
        self.execution['rail_loops'] = dict(
            enabled=self.rail_loops,
            max_steps_per_input=16,
            max_steps_per_lane=128,
            continuation='warm-started public SciPy slices; optimizer internal state is not retained',
        )
        self.loop_steps = {'estimation': 0, 'solver': 0}
        self.input_steps = {}
        self.metrics.update(rail_budget_stops=0, rail_deadline_stops=0)
        self.metrics.update(
            provisional_estimates=0, provisional_solutions=0, superseded_solutions=0
        )
        self.execution['estimator_refresh'] = dict(
            enabled=self.refresh is not None,
            min_iterations=None if self.refresh is None else self.refresh.min_iterations,
            max_consecutive_interruptions=None
            if self.refresh is None
            else self.refresh.max_interruptions,
        )

    def _start_workers(self):
        if self.isolated:
            self.pool = ProcessLanes(self.callbacks)
        elif self.realtime:
            self.pool = ThreadPoolExecutor(
                max_workers=3 if self.plan_callback is not None else 2,
                thread_name_prefix='ping-pong',
            )
        else:
            self.pool = None
        if self.isolated:
            self.execution.update(
                backend='process',
                process_isolation=self.pool.metadata,
                timing='monotonic callback time plus IPC/dispatch/result receipt; warmed workers; rendering/startup excluded',
            )
        self.futures = {}
        self.epoch = time.perf_counter()
        self.publications = SimpleQueue()
        self.wake = Event()
        self.publication_serial = 0
        self.planning_cost_s = 0.04

    def _push(self, t, priority, kind, data):
        self.serial += 1
        heapq.heappush(self.events, (t, priority, self.serial, kind, data))

    def _invoke(self, fn, value, stage, job):
        start = time.perf_counter() - self.epoch

        def emit(candidate):
            # Copy before crossing the worker/scheduler ownership boundary.
            self.publications.put(
                (stage, job, deepcopy(candidate), time.perf_counter() - self.epoch)
            )
            self.wake.set()

        try:
            result = fn(value, emit) if self.anytime and stage != 'detection' else fn(value)
            return result, start, time.perf_counter() - self.epoch
        finally:
            self.wake.set()

    def _schedule(self, stage, job, value, fn, now):
        self.busy[stage] = True
        # Private ownership: callbacks may mutate their copy, never published history.
        value = deepcopy(value)
        if stage == 'solver' and self.config.receive_after_bounce and isinstance(value, dict):
            value['_planning_dispatch_s'] = (
                time.perf_counter() - self.epoch if self.realtime else now
            )
            value['_planning_allowance_s'] = max(0.01, 1.25 * self.planning_cost_s)
        job[stage + '_dispatch_s'] = time.perf_counter() - self.epoch if self.realtime else now
        if self.realtime:
            future = (
                self.pool.submit(stage, value, self.epoch)
                if self.isolated
                else self.pool.submit(self._invoke, fn, value, stage, job)
            )
            self.futures[future] = (stage, job)
            future.add_done_callback(lambda completed: self.wake.set())
        else:
            self._complete(stage, job, fn(value), now, now)

    def _complete(self, stage, job, result, start, actual_end):
        if stage != 'detection' and result is None:
            value, duration = None, 0.0
        else:
            value, duration = result
        duration = float(duration)
        if not math.isfinite(duration) or duration < 0:
            raise ValueError('callback duration must be finite and nonnegative')
        extra = (
            self.config.detection_extra_ms
            if stage == 'detection'
            else self.config.solver_extra_ms
            if stage == 'solver'
            else 0.0
        ) / 1000
        end = max(actual_end, start + duration) + extra
        if stage == 'solver' and self.config.receive_after_bounce:
            self.planning_cost_s = max(actual_end - start, duration)
        job[stage + '_start_s'] = start
        job[stage + '_end_s'] = end
        job[stage if stage == 'detection' else stage + '_result'] = value
        if self.rail_loops and stage != 'detection':
            job['rail_step'] = self.loop_steps[stage]
            if isinstance(value, dict):
                detail = (
                    value.get('estimator', {}).get('evaluations', {})
                    if stage == 'estimation'
                    else (value.get('return_plan') or {})
                )
                job['optimizer_iterations'] = (
                    detail.get('iterations')
                    if stage == 'estimation'
                    else detail.get('optimizer_iterations')
                )
                job['optimizer_converged'] = detail.get('optimizer_converged', False)
                job['provisional'] = bool(value.get('provisional'))
        lane = (
            'perception'
            if stage == 'detection'
            else 'estimation'
            if stage == 'estimation'
            else 'return_planning'
            if self.plan_callback is not None
            else 'estimation_planning'
        )
        self.trace.append(
            dict(
                stage=stage,
                lane=lane,
                start_s=start,
                end_s=end,
                id=job['id'],
                camera=job['camera'],
                capture_s=job['capture_s'],
                age_s=start - job['capture_s'],
                consumed_capture_ids=job.get('consumed_capture_ids', []),
                source_revision=job.get('source_revision'),
                rail_step=job.get('rail_step'),
                optimizer_iterations=job.get('optimizer_iterations'),
            )
        )
        self.metrics[stage + '_busy_s'] += end - start
        self.metrics['worker_busy_s'] += end - start  # Sum of lane occupancy, NOT elapsed time.
        self._push(end, 0, stage, (job, value))

    def _dispatch_detection(self, now):
        if self.busy['detection'] or not self.detection_queue:
            return
        capture, delivery = self.detection_queue.popleft()
        job = dict(
            id=capture['id'],
            camera=str(capture.get('camera', '')),
            capture_s=capture['capture_s'],
            arrival_s=delivery['arrival_s'],
            status='detecting',
        )
        self.jobs.append(job)
        self._schedule('detection', job, capture, self.detect_callback, now)

    def _dispatch_solver(self, now):
        if self.busy[self.estimation_stage] or not self.estimation_pending:
            return
        self.estimation_pending = False
        if self.rail_loops and not self._allow_step('estimation', len(self.observations), now):
            return
        self.observation_version += 1
        snapshot = deepcopy(self.observations)
        latest = snapshot[-1]
        # Separate job: detection and solve no longer have a one-to-one relationship.
        job = dict(
            id=('estimate:' if self.plan_callback is not None else 'solve:')
            + str(self.observation_version),
            camera=latest['camera'],
            capture_s=latest['capture_s'],
            observation_version=self.observation_version,
            consumed_capture_ids=[o['id'] for o in snapshot],
            latest_capture_s=max(o['capture_s'] for o in snapshot),
            status='solving',
        )
        job['source_revision'] = len(self.observations)
        self.jobs.append(job)
        if self.refresh is not None:
            self.refresh.start()
        self._schedule(self.estimation_stage, job, snapshot, self.estimate_callback, now)

    def _dispatch_plan(self, now):
        if self.acquisition is not None and self.acquisition.commitment is not None:
            self.pending_plan = None
            return
        if self.busy['solver'] or self.pending_plan is None:
            return
        source, value = self.pending_plan
        self.pending_plan = None
        if self.rail_loops and not self._allow_step('solver', source.get('estimate_revision'), now):
            return
        job = {
            k: deepcopy(source[k])
            for k in (
                'camera',
                'capture_s',
                'observation_version',
                'consumed_capture_ids',
                'latest_capture_s',
            )
        }
        self.publication_serial += 1
        job.update(
            id=('plan:' + str(source['observation_version']) + ':' + str(self.publication_serial))
            if self.anytime
            else 'plan:' + str(source['observation_version']),
            status='planning',
            estimate_id=source['id'],
            estimate_available_s=source['estimation_available_s'],
            estimate_revision=source.get('estimate_revision'),
        )
        if self.rail_loops:
            value['rail_source_revision'] = source.get('estimate_revision')
            job['source_revision'] = source.get('estimate_revision')
            job['id'] += ':step:' + str(self.loop_steps['solver'])
        self.jobs.append(job)
        if (self.anytime or self.rail_loops) and isinstance(value, dict):
            value['plan_epoch'] = self.blocked_observation_version
        self._schedule('solver', job, value, self.plan_callback, now)

    def _allow_step(self, stage, source, now):
        # No new numerical work after the physical command deadline. Already
        # running work and the lossless frame FIFO still drain and are charged.
        key = (stage, source)
        if (
            now + (self.config.command_ms + self.config.reaction_ms) / 1000
            >= self.config.hit_time_s
        ):
            self.metrics['rail_deadline_stops'] += 1
            return False
        if self.loop_steps[stage] >= 128 or self.input_steps.get(key, 0) >= 16:
            self.metrics['rail_budget_stops'] += 1
            return False
        self.loop_steps[stage] += 1
        self.input_steps[key] = self.input_steps.get(key, 0) + 1
        return True

    def _publish(self, job, result, now):
        effective = now + (self.config.command_ms + self.config.reaction_ms) / 1000
        expired = effective > self.config.hit_time_s
        update = dict(
            id=job['id'],
            available_s=now,
            effective_s=effective,
            capture_s=job['capture_s'],
            latest_capture_s=job['latest_capture_s'],
            observation_version=job['observation_version'],
            consumed_capture_ids=job['consumed_capture_ids'],
            result=deepcopy(result),
            expired=expired,
            activated=not expired,
        )
        update['estimate_id'] = job.get('estimate_id')
        update['estimate_revision'] = job.get('estimate_revision')
        update['provisional'] = job.get('provisional', False)
        self.updates.append(update)
        if self.acquisition is not None:
            for when in self.acquisition.prepare(update):
                if when >= now:
                    self._push(when, 0.5, 'receive_check', None)
        self.metrics['updates_expired' if expired else 'updates_activated'] += 1
        self.metrics['updates_eligible'] += int(not expired)
        self.trace.append(
            dict(
                stage='command',
                lane='command',
                start_s=now,
                end_s=effective,
                id=job['id'],
                camera=job['camera'],
                capture_s=job['capture_s'],
                activated=not expired,
                expired=expired,
            )
        )

    def _accept_estimate(self, job, result, now):
        self.estimate_revision += 1
        job['estimate_revision'] = self.estimate_revision
        self.estimates.append(
            dict(
                id=job['id'],
                available_s=now,
                provisional=job.get('provisional', False),
                observation_version=job['observation_version'],
                result=deepcopy(result),
            )
        )
        if self.acquisition is not None:
            self._push(
                now + (self.config.command_ms + self.config.reaction_ms) / 1000,
                0.5,
                'receive_check',
                None,
            )
        if isinstance(result, dict) and result.get('blocks_previous_plan'):
            self.blocked_observation_version = job['observation_version']
            self._publish(job, result, now)
            self.pending_plan = None
        elif job['observation_version'] > self.blocked_observation_version:
            if self.pending_plan is not None:
                self.metrics['planner_requests_coalesced'] += 1
            self.pending_plan = (job, deepcopy(result))
        self._dispatch_plan(now)

    def run(self):
        """Drain scheduled events and workers, always releasing the backend."""
        try:
            while self.events or self.futures or not self.publications.empty():
                if self.realtime and not self._realtime_event_ready():
                    continue
                at, _, _, kind, data = heapq.heappop(self.events)
                now = max(at, time.perf_counter() - self.epoch) if self.realtime else at
                if self._handle_event(kind, data, now):
                    self._record_queue(now)
            return self._build_result()
        finally:
            self._shutdown_workers()

    def _realtime_event_ready(self):
        self.wake.clear()
        self._collect_publications()
        self._collect_completed_workers()
        now = time.perf_counter() - self.epoch
        if self.events and self.events[0][0] <= now:
            return True
        timeout = max(0.0, self.events[0][0] - now) if self.events else None
        if self.futures:
            self.wake.wait(timeout=timeout)
        elif timeout is not None:
            time.sleep(timeout)
        return False

    def _collect_publications(self):
        while True:
            try:
                stage, source, candidate, available = self.publications.get_nowait()
            except Empty:
                break
            self.publication_serial += 1
            job = {
                k: deepcopy(source[k])
                for k in (
                    'camera',
                    'capture_s',
                    'observation_version',
                    'consumed_capture_ids',
                    'latest_capture_s',
                )
            }
            job.update(
                id=source['id'] + ':update:' + str(self.publication_serial),
                provisional=True,
                parent_job_id=source['id'],
            )
            if stage == 'estimation':
                job['estimation_available_s'] = available
            else:
                job['estimate_id'] = source['estimate_id']
                job['estimate_revision'] = source.get('estimate_revision')
                available += self.config.solver_extra_ms / 1000
            self.jobs.append(job)
            self._push(
                available,
                0,
                'estimate_update' if stage == 'estimation' else 'plan_update',
                (job, candidate),
            )

    def _collect_completed_workers(self):
        # Discover completed callbacks before advancing availability. No future inputs.
        for future in list(self.futures):
            if future.done():
                stage, job = self.futures.pop(future)
                result, start, end = future.result()  # Propagate failures; finally drains workers.
                if self.isolated:
                    job[stage + '_callback_end_s'] = end
                    # Include serialization, IPC and scheduler receipt in availability.
                    end = max(end, time.perf_counter() - self.epoch)
                self._complete(stage, job, result, start, end)

    def _handle_event(self, kind, data, now):
        """Return whether this event belongs in the acquired queue history."""
        if kind == 'capture':
            self._on_capture(data, now)
        elif kind == 'delivery':
            return self._on_delivery(data, now)
        elif kind == 'receive_check':
            self._on_receive_check(data, now)
        elif kind == 'detection':
            self._on_detection_completed(data, now)
        elif kind == 'estimate_update':
            self._on_estimate_update(data, now)
        elif kind == 'plan_update':
            self._on_plan_update(data, now)
        elif kind == 'estimation':
            self._on_estimation_completed(data, now)
        elif kind == 'solver':
            self._on_plan_completed(data, now)
        return True

    def _on_capture(self, data, now):
        if self.acquisition is None or self.acquisition.accepts(data['capture_s']):
            data['payload'] = self.capture_provider(data)

    def _on_delivery(self, data, now):
        c, d = data
        if self.acquisition is not None and not self.acquisition.accepts(c['capture_s']):
            return False
        self.metrics['delivered'] += 1
        self.detection_queue.append((c, d))
        self._dispatch_detection(now)
        return True

    def _on_receive_check(self, data, now):
        previous = self.acquisition.commitment
        commitment = self.acquisition.check(now)
        if self.capture_provider is not None and previous is None and commitment is not None:
            chosen = next(u for u in self.updates if u['id'] == commitment['update_id'])
            self.capture_provider.commit(deepcopy(chosen), commitment['capture_end_s'])

    def _on_detection_completed(self, data, now):
        job, value = data
        self.busy['detection'] = False
        job['status'] = 'detected'
        self.metrics['detections_completed'] += 1
        self.observations.append(
            dict(
                id=job['id'],
                camera=job['camera'],
                capture_s=job['capture_s'],
                available_s=now,
                observation=deepcopy(value),
            )
        )
        self.observations.sort(key=lambda o: (o['capture_s'], str(o['camera']), str(o['id'])))
        if self.estimation_pending:
            self.metrics['solver_requests_coalesced'] += 1
        self.estimation_pending = True
        if self.refresh is not None and self.busy['estimation']:
            self.refresh.request()
        self._dispatch_solver(now)
        self._dispatch_detection(now)

    def _on_estimate_update(self, data, now):
        job, result = data
        job['status'] = 'provisional_estimate'
        self.metrics['provisional_estimates'] += 1
        self._accept_estimate(job, result, now)

    def _on_plan_update(self, data, now):
        job, result = data
        job['status'] = 'provisional_solution'
        if (
            job['observation_version'] > self.blocked_observation_version
            and job.get('estimate_revision') == self.estimate_revision
        ):
            self.metrics['provisional_solutions'] += 1
            self._publish(job, result, now)
        else:
            job['status'] = 'invalidated_by_estimate'
            self.metrics['superseded_solutions'] += 1

    def _on_estimation_completed(self, data, now):
        job, result = data
        self.busy['estimation'] = False
        job['status'] = 'estimated'
        job['estimation_available_s'] = now
        if self.refresh is not None:
            detail = self.refresh.finish(result)
            job['refresh'] = detail
            if detail['interrupted']:
                job['status'] = 'interrupted_for_refresh'
                self.metrics['estimation_interruptions'] += 1
                costs = detail['interrupted_evaluations']
                self.metrics['interrupted_nfev'] += costs['solver_nfev']
                self.metrics['interrupted_rollouts'] += costs['sensitivity_rollouts']
        if result is not None:
            self.metrics['estimates_completed'] += 1
            if not (
                self.rail_loops and isinstance(result, dict) and result.get('rail_publish') is False
            ):
                self._accept_estimate(job, result, now)
            if self.rail_loops and isinstance(result, dict) and result.get('rail_continue', False):
                self.estimation_pending = True
        self._dispatch_solver(now)

    def _on_plan_completed(self, data, now):
        job, result = data
        self.busy['solver'] = False
        job['status'] = 'solved'
        if result is not None:
            self.metrics['solves_completed'] += 1
            if self._plan_is_current(job):
                no_candidate = (
                    self.rail_loops
                    and isinstance(result, dict)
                    and 'return_plan' in result
                    and result['return_plan'] is None
                    and not result.get('blocks_previous_plan')
                )
                if no_candidate:
                    job['status'] = 'no_feasible_candidate'
                else:
                    self._publish(job, result, now)
            else:
                job['status'] = 'invalidated_by_estimate'
                if self.rail_loops:
                    job['rejected_candidate'] = dict(
                        reason='newer_estimate_requires_revalidation',
                        source_revision=job.get('estimate_revision'),
                        newest_revision=self.estimate_revision,
                        had_feasible_plan=isinstance(result, dict)
                        and result.get('return_plan') is not None,
                    )
                self.metrics['superseded_solutions'] += int(self.anytime or self.rail_loops)
        if (
            self.rail_loops
            and result is not None
            and result.get('rail_continue', False)
            and self.pending_plan is None
            and job.get('estimate_revision') == self.estimate_revision
        ):
            # Retain the immutable source fit, not a worker-mutated result.
            source = dict(
                job, id=job['estimate_id'], estimation_available_s=job['estimate_available_s']
            )
            self.pending_plan = (source, deepcopy(result))
        if self.plan_callback is not None:
            self._dispatch_plan(now)
        else:
            self._dispatch_solver(now)

    def _plan_is_current(self, job):
        """Respect blocking estimates and same-revision provisional/rail plans."""
        newer_than_block = (
            self.plan_callback is None
            or job['observation_version'] > self.blocked_observation_version
        )
        current_revision = (
            not (self.anytime or self.rail_loops)
            or job.get('estimate_revision') == self.estimate_revision
        )
        return newer_than_block and current_revision

    def _record_queue(self, now):
        queued_items = list(self.detection_queue)
        self.queue_history.append(
            dict(
                time_s=now,
                pending_ids=[c['id'] for c, _ in queued_items],
                depth=len(queued_items),
                solver_pending=self.estimation_pending,
                planner_pending=self.pending_plan is not None,
            )
        )

    def _build_result(self):
        if self.acquisition is not None:
            not_acquired = [
                d for d in self.deliveries if not self.acquisition.accepts(d['capture_s'])
            ]
            self.deliveries = [
                d for d in self.deliveries if self.acquisition.accepts(d['capture_s'])
            ]
            self.metrics.update(
                captures=len(self.deliveries), captures_not_acquired=len(not_acquired)
            )
            self.execution['receive_acquisition'] = dict(
                commitment=self.acquisition.commitment,
                not_acquired_ids=[d['id'] for d in not_acquired],
                scope='Acquisition stops at commitment; all earlier captured frames retain delivery/history.',
            )
        return dict(
            jobs=self.jobs,
            updates=self.updates,
            trace=sorted(self.trace, key=lambda t: (t['start_s'], t['end_s'])),
            deliveries=sorted(self.deliveries, key=lambda d: (d['arrival_s'], str(d['id']))),
            metrics=self.metrics,
            execution=self.execution,
            observations=self.observations,
            estimates=self.estimates,
            queue_history=self.queue_history,
        )

    def _shutdown_workers(self):
        if self.pool is not None:
            if self.isolated:
                self.pool.shutdown()
            else:
                self.pool.shutdown(wait=True, cancel_futures=True)
