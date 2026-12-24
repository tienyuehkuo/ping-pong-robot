"""Live, simulator-clock-driven adapter for two independent camera-only rally peers."""

from bisect import bisect_right
from collections import deque
from copy import deepcopy
import heapq
from threading import Condition, RLock, Thread

import numpy as np

from ping_pong_sim.control.autonomous_return import AutonomousReturnPeer
from ping_pong_sim.control.gazebo_rally_arm import FEEDBACK_MAX_AGE_S
from ping_pong_sim.control.timing_config import TimingConfig

SIMULATOR_TICK_S = 0.016  # normal native ball telemetry cadence, independent of physics step
ROBOT_CHECK_MOTION_THRESHOLD_RAD = 0.005
JOINT_HISTORY_LIMIT = 256  # >5 seconds at the native 50 Hz feedback rate


def quantize_live_cutoff(absolute_s):
    """Choose the latest simulator tick not after an absolute receive cutoff."""
    return int((float(absolute_s) + 1e-12) / SIMULATOR_TICK_S) * SIMULATOR_TICK_S


class LivePeerScheduler:
    """Small event queue drained only by observed Gazebo clock updates."""

    def __init__(self, on_error):
        self.lock = RLock()
        self.events = []
        self.serial = 0
        self.generation = 0
        self.now = None
        self.paused = False
        self.closed = False
        self.on_error = on_error
        self.dispatch_lag = deque(maxlen=64)
        self.ready = {1: deque(), -1: deque(), 0: deque()}
        self.condition = Condition(self.lock)
        self.workers = []
        for side in (1, -1, 0):
            worker = Thread(
                target=self._run, args=(side,), daemon=True, name=f'gazebo-live-events-{side}'
            )
            worker.start()
            self.workers.append(worker)

    def reset(self, now=None):
        with self.lock:
            self.generation += 1
            self.events.clear()
            for queue in self.ready.values():
                queue.clear()
            self.now = now
            self.condition.notify_all()
            return self.generation

    def post(self, when, priority, callback, *, side=0):
        with self.lock:
            self.serial += 1
            generation = self.generation
            heapq.heappush(
                self.events, (float(when), float(priority), self.serial, generation, side, callback)
            )

    def completion(self, due, callback, detail, *, side=0, extra_delay_s=0.0):
        with self.lock:
            generation = self.generation
            # Work has already run while Gazebo advanced. Publish completion
            # on the next observable tick (or after a larger configured delay),
            # without charging that measured work again as modeled time.
            actual_due = (self.now if self.now is not None else due) + max(
                float(extra_delay_s), SIMULATOR_TICK_S
            )

        def fire():
            now = self.now
            if generation != self.generation or now is None:
                return
            lag = max(0.0, now - actual_due)
            self.dispatch_lag.append(
                dict(due_s=actual_due, actual_s=now, lag_s=lag, modeled_due_s=due, **detail)
            )
            callback(now)

        self.post(actual_due, 0.0, fire, side=side)

    def _run(self, side):
        while True:
            with self.condition:
                self.condition.wait_for(
                    lambda: self.closed or (bool(self.ready[side]) and not self.paused)
                )
                if self.closed:
                    return
                _, token, callback = self.ready[side].popleft()
                if token != self.generation:
                    continue
            try:
                callback()
            except Exception as exc:
                self.on_error(f'live scheduler: {type(exc).__name__}: {exc}')

    def update(self, now, paused):
        if now is None:
            return
        due = []
        with self.lock:
            self.paused = bool(paused)
            if self.paused:
                return
            if self.now is not None and now < self.now:
                # Stats and telemetry are independent-rate streams; ignore small
                # stale samples instead of treating them as a simulator reset.
                if self.now - now <= 0.25:
                    return
                self.generation += 1
                self.events.clear()
            self.now = now
            while self.events and self.events[0][0] <= now:
                due.append(heapq.heappop(self.events))
            generation = self.generation
            for due_s, _, _, token, side, callback in due:
                if token == generation:
                    self.ready[side].append((due_s, token, callback))
            self.condition.notify_all()

    def close(self):
        with self.condition:
            self.closed = True
            self.events.clear()
            for queue in self.ready.values():
                queue.clear()
            self.condition.notify_all()

    def status(self):
        with self.lock:
            return dict(
                queued=len(self.events),
                generation=self.generation,
                dispatch_lag=list(self.dispatch_lag),
            )


class LiveGazeboRally:
    """Two AutonomousReturnPeer instances with isolated camera and robot interfaces."""

    def __init__(
        self,
        transport,
        arm_factory,
        camera_calibrations,
        *,
        duration_s=30.0,
        command_budget=24,
        seed=0,
        case=0,
        timing=None,
    ):
        if not 2 <= duration_s <= 300:
            raise ValueError('duration_s must be 2..300')
        if type(command_budget) is not int or not 1 <= command_budget <= 24:
            raise ValueError('command_budget must be 1..24')
        self.transport = transport
        self.arm_factory = arm_factory
        self.duration_s, self.command_budget = float(duration_s), command_budget
        self.seed, self.case = seed, case
        self.timing = timing or TimingConfig()
        self.lock = RLock()
        self.lifecycle_lock = RLock()
        self.clock_s = None
        self.hold_after_reset = set()
        self.paused = False
        self.generation = 0
        self.running = False
        self.started_s = None
        self.stop_reason = 'not_started'
        self.errors = deque(maxlen=32)
        self.joint_states = {1: None, -1: None}
        self.joint_history = {1: [], -1: []}
        self.robot_checks = {}
        self.camera_stats = {
            f'{s}:{c}': dict(capture_s=None, frames=0) for s in (1, -1) for c in (0, 1)
        }
        self.peer_stats = {
            str(s): dict(processed_frames=0, acquired_frames=0, rejected_commands=0, commands=[])
            for s in (1, -1)
        }
        self.evaluator = dict(
            contacts=[],
            telemetry_count=0,
            latest_telemetry=None,
            accepted_commands=[],
            rejected_commands=[],
            physical_hits=0,
            alternating_hits=0,
            legal_receives=0,
            opponent_table_landings=0,
        )
        self._contact_keys = {}
        self._last_hit_side = None
        self._last_bounce_side = None
        self._landing_counted_for_hit = False
        self._bounce_consumed = True
        self._bounces_since_hit = 0
        self.scheduler = LivePeerScheduler(self._error)
        self.arms = {}
        self.peers = {}
        self.frame_queues = {s: deque() for s in (1, -1)}
        self.frame_locks = {s: RLock() for s in (1, -1)}
        self.workers = {}
        self.calibrations = camera_calibrations
        self._new_generation()

    def _error(self, error):
        with self.lock:
            self.errors.append(str(error))

    def _new_generation(self):
        with self.lock:
            self.generation += 1
            self.robot_checks.clear()
            generation = self.generation
            self.scheduler.reset(self.clock_s)
        for side in (1, -1):

            def publish(command, g=generation):
                with self.lock:
                    if g != self.generation:
                        raise RuntimeError('stale executor generation')
                    self.transport.publish(command)

            arm = self.arm_factory(
                side,
                lambda: self.clock_s,
                lambda s=side: self._feedback(s),
                publish,
                generation_valid=lambda g=generation: g == self.generation,
                feedback_at=lambda now, s=side: self._feedback(s, at_s=now),
            )
            self.arms[side] = arm

            def sink(command, s=side, g=generation):
                if g != self.generation:
                    return
                self._command(s, command)

            def prep(command, g=generation, executor=arm):
                if g == self.generation:
                    executor.prepare(command) if command['kind'] == 'prepare' else executor.cancel(
                        command
                    )

            def post(when, priority, callback, s=side, g=generation):
                with self.lock:
                    if g == self.generation:
                        self.scheduler.post(when, priority, callback, side=s)

            def complete(due, callback, detail, s=side, g=generation):
                with self.lock:
                    if g != self.generation:
                        return
                    extra = (
                        self.timing.detection_extra_ms / 1000
                        if detail.get('stage') == 'detection'
                        else self.timing.solver_extra_ms / 1000
                        if detail.get('stage') == 'planning'
                        else 0.0
                    )
                    self.scheduler.completion(due, callback, detail, side=s, extra_delay_s=extra)

            self.peers[side] = AutonomousReturnPeer(
                side,
                self.calibrations[side],
                self.timing,
                post,
                sink,
                seed=self.seed,
                case=self.case,
                preparation_sink=prep,
                completion_scheduler=complete,
                cutoff_quantizer=quantize_live_cutoff,
                live_clock=lambda: self.scheduler.now,
            )

    def _feedback(self, side, *, at_s=None):
        """Select measured joints at a causal cutoff, never a newer callback arrival."""
        with self.lock:
            if self.clock_s is None:
                return None
            cutoff = self.clock_s if at_s is None else min(float(at_s), self.clock_s)
            history = self.joint_history[side]
            index = bisect_right(history, cutoff, key=lambda sample: sample['time_s']) - 1
            if index < 0:
                return None
            value = history[index]
            # Executors enforce their unchanged age gate against their captured
            # time; retain the stale sample so their rejection can report its age.
            if at_s is None and cutoff - value['time_s'] > FEEDBACK_MAX_AGE_S:
                return None
            return deepcopy(value)

    def start(self):
        with self.lifecycle_lock:
            with self.lock:
                if self.running:
                    raise RuntimeError(
                        'a rally is already running; stop it before starting another'
                    )
                if self.clock_s is None or self.paused:
                    raise RuntimeError('Gazebo clock must be connected and unpaused')
            self._new_generation()
            with self.lock:
                self.started_s = self.clock_s
                self.running = True
                self.stop_reason = 'running'
                self.peer_stats = {
                    str(side): dict(
                        processed_frames=0, acquired_frames=0, rejected_commands=0, commands=[]
                    )
                    for side in (1, -1)
                }
                self.evaluator = dict(
                    contacts=[],
                    telemetry_count=0,
                    latest_telemetry=None,
                    accepted_commands=[],
                    rejected_commands=[],
                    physical_hits=0,
                    alternating_hits=0,
                    legal_receives=0,
                    opponent_table_landings=0,
                )
                self._contact_keys.clear()
                self._last_hit_side = None
                self._last_bounce_side = None
                self._landing_counted_for_hit = False
                self._bounce_consumed = True
                self._bounces_since_hit = 0
                self.hold_after_reset.clear()
            return dict(
                stage='rally_started',
                generation=self.generation,
                duration_s=self.duration_s,
                command_budget=self.command_budget,
            )

    def stop(self, reason='stopped'):
        with self.lifecycle_lock:
            # Invalidate first. Generation-bound publishers prevent an in-flight
            # preparation/commit from publishing after the next measured hold.
            with self.lock:
                self.running = False
                self.stop_reason = reason
                self.generation += 1
                self.scheduler.reset(self.clock_s)
                for queue in self.frame_queues.values():
                    queue.clear()
            self._new_generation()
            for side, arm in tuple(self.arms.items()):
                try:
                    if not arm.hold():
                        self.hold_after_reset.add(side)
                except Exception as exc:
                    self.hold_after_reset.add(side)
                    self._error(f'arm hold: {exc}')

    def clock_update(self, value, paused):
        reset = False
        holds = []
        with self.lifecycle_lock:
            with self.lock:
                reset = self.clock_s is not None and value < self.clock_s - 0.25
                stale = self.clock_s is not None and value < self.clock_s and not reset
                if not stale:
                    self.clock_s = float(value)
                if paused is not None:
                    self.paused = bool(paused)
                if reset:
                    self.running = False
                    self.stop_reason = 'clock_reset'
                    self.generation += 1
                    self.scheduler.reset(self.clock_s)
                    self.joint_states = {1: None, -1: None}
                    self.joint_history = {1: [], -1: []}
                    self.hold_after_reset = {1, -1}
                    for queue in self.frame_queues.values():
                        queue.clear()
                if not reset:
                    holds = [
                        arm
                        for side in (1, -1)
                        if (arm := self._promote_joint_feedback(side)) is not None
                    ]
            if reset:
                self._new_generation()
        for arm in holds:
            arm.hold()
        self.scheduler.update(self.clock_s, self.paused)
        if not self.paused:
            if (
                self.running
                and self.started_s is not None
                and self.clock_s - self.started_s >= self.duration_s
            ):
                self.stop('duration_limit')

    def _command(self, side, command):
        if not self.running:
            self.evaluator['rejected_commands'].append(dict(side=side, reason='rally_not_running'))
            return
        entry = dict(side=side, time_s=self.clock_s, update_id=command['update']['id'])
        if len(self.evaluator['accepted_commands']) >= self.command_budget:
            self.evaluator['rejected_commands'].append(dict(entry, reason='command_budget'))
            self.peer_stats[str(side)]['rejected_commands'] += 1
            return
        due = command['origin_s'] + command['cutoff_s']
        if self.clock_s is None or abs(self.clock_s - due) > 0.012:
            self.evaluator['rejected_commands'].append(
                dict(entry, reason='late_live_dispatch', due_s=due)
            )
            self.peer_stats[str(side)]['rejected_commands'] += 1
            return
        result = self.arms[side].commit(command)
        if not result:
            reason = self.arms[side].status().get('latest_reason', 'executor_rejected')
            self.evaluator['rejected_commands'].append(dict(entry, reason=str(reason)))
            self.peer_stats[str(side)]['rejected_commands'] += 1
            return
        accepted = dict(entry, arm_result=result, dispatch_lag_s=self.clock_s - due)
        self.evaluator['accepted_commands'].append(accepted)
        self.peer_stats[str(side)]['commands'].append(accepted)

    def frame(self, side, camera, image, capture_s):
        with self.lock:
            key = f'{side}:{camera}'
            stat = self.camera_stats[key]
            stat['capture_s'], stat['frames'] = capture_s, stat['frames'] + 1
            running, generation = self.running, self.generation
            peer, frame_count = self.peers[side], stat['frames']
        if not running:
            return
        q = self.frame_queues[side]
        with self.frame_locks[side]:
            q.append(
                (
                    generation,
                    side,
                    camera,
                    np.asarray(image).copy(),
                    float(capture_s),
                    f'{generation}:{side}:{camera}:{frame_count}',
                    peer,
                )
            )
            if side not in self.workers or not self.workers[side].is_alive():
                from threading import Thread

                self.workers[side] = Thread(
                    target=self._drain, args=(side,), daemon=True, name=f'rally-peer-{side}'
                )
                self.workers[side].start()

    def _drain(self, side):
        q = self.frame_queues[side]
        while True:
            with self.frame_locks[side]:
                if not q:
                    self.workers.pop(side, None)
                    return
                item = q.popleft()
            generation, _, camera, image, capture_s, capture_id, peer = item
            if generation != self.generation or not self.running:
                continue
            try:
                delivered = max(capture_s, self.clock_s) + self.timing.delivery_ms / 1000
                peer.capture(
                    dict(id=capture_id, camera=camera, capture_s=capture_s, payload=image),
                    delivered,
                )
                self.peer_stats[str(side)]['acquired_frames'] += 1
            except Exception as exc:
                self._error(f'peer {side} capture: {type(exc).__name__}: {exc}')

    def joint_state(self, side, state):
        with self.lock:
            when = state['time_s']
            if not np.isfinite(when):
                return
            if self.clock_s is not None and when > self.clock_s + 0.02:
                return
            history = self.joint_history[side]
            index = bisect_right(history, when, key=lambda sample: sample['time_s'])
            if index and history[index - 1]['time_s'] == when:
                history[index - 1] = deepcopy(state)
            else:
                history.insert(index, deepcopy(state))
            del history[:-JOINT_HISTORY_LIMIT]
            arm = self._promote_joint_feedback(side)
        if arm is not None:
            arm.hold()

    def _promote_joint_feedback(self, side):
        """Under the rally lock, expose buffered samples only after clock catch-up."""
        if self.clock_s is None:
            return None
        advanced = False
        for sample in self.joint_history[side]:
            if sample['time_s'] > self.clock_s:
                break
            previous = self.joint_states[side]
            if previous is sample or (
                previous is not None and sample['time_s'] < previous['time_s']
            ):
                continue
            self.joint_states[side] = sample
            self._observe_robot_check(side, sample)
            advanced = True
        if advanced and side in self.hold_after_reset:
            self.hold_after_reset.discard(side)
            return self.arms[side]
        return None

    def _observe_robot_check(self, side, state):
        """Accumulate measured base motion only within this diagnostic's window."""
        check = self.robot_checks.get(side)
        if check is None:
            return
        try:
            q = np.asarray(state['positions'], float)
            when = float(state['time_s'])
            if (
                q.shape != (6,)
                or not np.isfinite(q).all()
                or not np.isfinite(when)
                or when < check['last_feedback_s']
                or when < check['start_s']
                or when > check['end_s'] + FEEDBACK_MAX_AGE_S
            ):
                return
            check['max_excursion_rad'] = max(
                check['max_excursion_rad'], abs(float(q[0]) - check['start_position_rad'])
            )
            check['last_feedback_s'] = when
            check['samples'] += 1
        except (KeyError, TypeError, ValueError):
            return

    def _robot_check_status(self, side):
        check = self.robot_checks.get(side)
        if check is None:
            return None
        result = dict(check)
        now = self.clock_s
        fresh = now is not None and 0 <= now - check['last_feedback_s'] <= FEEDBACK_MAX_AGE_S
        completed = check['last_feedback_s'] >= check['end_s']
        result.update(
            phase='finished'
            if completed
            else 'feedback_stale'
            if not fresh
            else 'awaiting_end_feedback'
            if now >= check['end_s']
            else 'running',
            feedback_fresh=fresh,
            movement_detected=check['max_excursion_rad'] >= ROBOT_CHECK_MOTION_THRESHOLD_RAD,
            motion_threshold_rad=ROBOT_CHECK_MOTION_THRESHOLD_RAD,
        )
        return result

    def telemetry(self, value):
        self.evaluator['telemetry_count'] = self.evaluator.get('telemetry_count', 0) + 1
        self.evaluator['latest_telemetry'] = dict(value)

    def contacts(self, rows):
        # Evaluator-only classification from native contact packets. Never read
        # this state in frame(), peer callbacks, preparation, or command paths.
        for row in rows:
            names = [str(name) for name in row.get('collisions', [])]
            lowered = [name.lower() for name in names]
            if not any('ball' in name for name in lowered):
                continue
            time_s = float(row['time_s'])
            positions = row.get('positions', [])
            pair = tuple(sorted(lowered))
            previous = self._contact_keys.get(pair)
            self._contact_keys[pair] = max(time_s, previous) if previous is not None else time_s
            if previous is not None and time_s - previous < 0.04:
                continue
            saved = dict(row)
            if len(self.evaluator['contacts']) < 10000:
                self.evaluator['contacts'].append(saved)
            racket_side = next(
                (
                    side
                    for side, model in ((1, 'fanuc_positive'), (-1, 'fanuc_negative'))
                    if any(
                        model in name and ('racket' in name or '::face' in name) for name in lowered
                    )
                ),
                None,
            )
            is_table = any(
                'table' in name and ('::top' in name or name.endswith('top')) for name in lowered
            )
            if racket_side is not None:
                self.evaluator['physical_hits'] += 1
                if (self._last_hit_side is None and racket_side == 1) or (
                    self._last_hit_side is not None and racket_side == -self._last_hit_side
                ):
                    self.evaluator['alternating_hits'] += 1
                expected_side = 1 if self._last_hit_side is None else -self._last_hit_side
                if (
                    not self._bounce_consumed
                    and self._bounces_since_hit == 1
                    and self._last_bounce_side == racket_side == expected_side
                ):
                    self.evaluator['legal_receives'] += 1
                self._bounce_consumed = True
                self._bounces_since_hit = 0
                self._last_hit_side = racket_side
                self._landing_counted_for_hit = False
            elif is_table and positions:
                x = float(positions[0][0])
                bounce_side = 1 if x > 0 else -1 if x < 0 else 0
                if (
                    self._last_hit_side is not None
                    and not self._landing_counted_for_hit
                    and bounce_side == -self._last_hit_side
                ):
                    self.evaluator['opponent_table_landings'] += 1
                    self._landing_counted_for_hit = True
                self._last_bounce_side = bounce_side
                self._bounce_consumed = False
                self._bounces_since_hit += 1

    def robot_check(self):
        with self.lifecycle_lock:
            with self.lock:
                if self.running:
                    raise RuntimeError('stop rally before robot-only check')
                if self.clock_s is None or self.paused:
                    raise RuntimeError('Gazebo clock must be connected and unpaused')
                self.robot_checks.clear()
            results = {}
            for side in (1, -1):
                command = self.arms[side].robot_check()
                results[str(side)] = command
                if isinstance(command, dict) and command.get('action') == 'joint_trajectory':
                    with self.lock:
                        self.robot_checks[side] = dict(
                            start_s=command['start_time_s'],
                            end_s=command['start_time_s']
                            + command['points'][-1]['time_from_start_s'],
                            start_position_rad=command['points'][0]['positions'][0],
                            max_excursion_rad=0.0,
                            last_feedback_s=self.joint_states[side]['time_s'],
                            samples=0,
                        )
            return dict(stage='robot_check_sent', arms=results)

    def status(self):
        # Executor work reads feedback and uses generation-guarded publishers.
        # Never wait for its lock while owning the application lock.
        with self.lock:
            owners = dict(self.arms)
        arm_statuses = {side: arm.status() for side, arm in owners.items()}
        with self.lock:
            clock = dict(
                time_s=self.clock_s, paused=self.paused, connected=self.clock_s is not None
            )
            arms = {}
            for side in (1, -1):
                arms[str(side)] = dict(
                    feedback=self._feedback(side),
                    executor=arm_statuses[side],
                    robot_check=self._robot_check_status(side),
                )
            peers = {key: dict(value) for key, value in self.peer_stats.items()}
            for side, peer in self.peers.items():
                peers[str(side)]['processed_frames'] = len(peer.observations)
                peers[str(side)]['acquired_frames'] = len(peer.acquisition)
            evaluation = {
                key: self.evaluator[key]
                for key in (
                    'physical_hits',
                    'alternating_hits',
                    'legal_receives',
                    'opponent_table_landings',
                    'telemetry_count',
                    'latest_telemetry',
                )
            }
            evaluation['contact_count'] = len(self.evaluator['contacts'])
            evaluation['recent_contacts'] = self.evaluator['contacts'][-16:]
            return dict(
                clock=clock,
                arms=arms,
                cameras=self.camera_stats,
                peers=peers,
                running=self.running,
                generation=self.generation,
                stop_reason=self.stop_reason,
                scheduler=self.scheduler.status(),
                evaluation=evaluation,
                errors=list(self.errors),
            )
