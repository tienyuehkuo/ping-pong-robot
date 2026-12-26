"""Camera-only continuous return peer with independently scheduled logical lanes.

No world, opponent or contact interfaces are accepted. The owner supplies RGB
captures and executes this peer's commands. Costs model lane occupancy; these
are not six operating-system processes or an IPC throughput benchmark.
"""

from collections import deque
from copy import deepcopy
from dataclasses import asdict, replace
from time import perf_counter
import math

from ping_pong_sim.control.bounce_receive import (
    ReceiveAcquisition,
    STROKE_BUFFER_S,
)
from ping_pong_sim.control.controller_callbacks import controller_callbacks
from ping_pong_sim.control.incoming_flight import IncomingFlightDetector
from ping_pong_sim.scenarios.return_targets import scenario_target


class AutonomousReturnPeer:
    def __init__(
        self,
        side,
        cameras,
        config,
        post,
        command_sink,
        seed=0,
        case=0,
        callback_factory=controller_callbacks,
        incoming_factory=IncomingFlightDetector,
        preparation_sink=None,
    ):
        self.side, self.cameras = side, cameras
        self.config = replace(
            config,
            receiving_side=side,
            receive_after_bounce=True,
            scheduler='concurrent',
            hit_time_s=1.2,
            anytime=False,
            rail_loops=False,
            estimator_refresh=False,
        )
        self.post, self.command_sink = post, command_sink
        self.preparation_sink = preparation_sink
        self.preparation_commands = []
        self.seed, self.case, self.factory = seed, case, callback_factory
        self.detector = incoming_factory(dict(enumerate(cameras)), side)
        self.detect = callback_factory(
            cameras, self.config, True, scenario_target(seed, case, side)
        )['detect']
        self.frames = deque()
        self.acquisition, self.observations, self.legs, self.commands = [], [], [], []
        self.busy = dict(detection=False, estimation=False, planning=False)
        self.active = None
        self.pending_plan = None
        self.planning_cost_s = 0.04
        self.trace = []
        self.detection_events = []

    def _schedule(self, stage, now, cost, action, detail):
        if not math.isfinite(cost) or cost < 0:
            raise ValueError('invalid callback cost')
        self.busy[stage] = True
        end = now + cost
        self.trace.append(dict(stage=stage, start_s=now, end_s=end, **detail))
        self.post(end, 0, lambda: action(end))

    def _calculate(self, stage, leg, value, now, finish, detail):
        """Run a leg's calculation, then finish it once its measured time has passed."""
        name = dict(estimation='solve', planning='plan')[stage]
        result = leg['_callbacks'][name](value)
        output, cost = (None, 0.0) if result is None else result
        extra = self.config.solver_extra_ms / 1000 if stage == 'planning' else 0.0
        self._schedule(stage, now, cost + extra, lambda end: finish(output, cost, end), detail)

    def capture(self, capture, delivery_s):
        # Every acquired image delivers, even after commitment or segment reset.
        self.acquisition.append(
            dict(
                id=capture['id'],
                camera=capture['camera'],
                capture_s=capture['capture_s'],
                world_time_s=capture['capture_s'],
                arrival_s=delivery_s,
            )
        )
        self.post(delivery_s, 1, lambda: self._deliver(capture, delivery_s))

    def _deliver(self, capture, now):
        self.frames.append(capture)
        self._detect_next(now)

    def _detect_next(self, now):
        if self.busy['detection'] or not self.frames:
            return
        capture = self.frames.popleft()
        value, cost = self.detect(capture)
        observation = dict(
            id=capture['id'],
            camera=capture['camera'],
            capture_s=capture['capture_s'],
            available_s=now + cost,
            observation=deepcopy(value),
        )
        began = perf_counter()
        notice = self.detector.observe(observation)
        direction = getattr(self.detector, 'direction', 0)
        cost += perf_counter() - began + self.config.detection_extra_ms / 1000

        def completed(end):
            self.busy['detection'] = False
            observation['available_s'] = end
            self.observations.append(observation)
            self.observations.sort(key=lambda o: (o['capture_s'], str(o['id'])))
            if notice is not None:
                self._start_segment(notice, end)
            elif self.active is not None and direction * self.side < 0:
                self._cancel_preparation(self.active, end, 'camera_observed_outgoing', delayed=True)
                self.active['closed_reason'] = 'camera_observed_outgoing'
                self.active = None
            for leg in self.legs:
                self._retain(leg, observation)
            self._estimate_next(end)
            self._detect_next(end)

        self._schedule('detection', now, cost, completed, dict(id=capture['id']))

    def _start_segment(self, notice, now):
        origin = float(notice['segment_start_s'])
        if origin > now:
            raise ValueError('incoming-flight evidence is not causal')
        if self.active is not None:
            self._cancel_preparation(self.active, now, 'new_camera_incoming_segment', delayed=True)
            self.active['closed_reason'] = 'new_camera_incoming_segment'
        number = len(self.legs)
        target = scenario_target(self.seed, self.case + 2 * number, self.side)
        callbacks = self.factory(self.cameras, self.config, True, target)
        leg = dict(
            turn=number,
            side=self.side,
            origin_s=origin,
            target=asdict(target),
            config=asdict(self.config),
            incoming_detection=dict(notice, available_s=now),
            acquisition=[],
            observations=[],
            estimates=[],
            updates=[],
            trace=[],
            commitment=None,
            failure=None,
            metrics={},
            drain_until_s=now,
            _callbacks=callbacks,
            _dirty=False,
            _blocked=-1,
            _version=0,
            _ids=set(),
            _closed=False,
            _prepared=None,
            _alarm_s=None,
        )
        leg['_acquisition'] = ReceiveAcquisition(self.config, leg['updates'], leg['estimates'])
        self.legs.append(leg)
        self.active = leg
        # Bootstrap from this peer's already completed camera history only.
        for observation in self.observations:
            self._retain(leg, observation)
        self.detection_events.append(dict(notice, available_s=now, side=self.side))

    def _retain(self, leg, observation):
        origin = leg['origin_s']
        local = observation['capture_s'] - origin
        if local < -1e-9 or local > self.config.hit_time_s or observation['id'] in leg['_ids']:
            return
        if not leg['_acquisition'].accepts(local):
            return
        leg['_ids'].add(observation['id'])
        row = deepcopy(observation)
        row['capture_s'] = local
        row['available_s'] -= origin
        row['observation']['capture_s'] = local
        if row['observation'].get('row') is not None:
            row['observation']['row'] = list(row['observation']['row'])
            row['observation']['row'][2] -= origin
        leg['observations'].append(row)
        leg['observations'].sort(key=lambda o: (o['capture_s'], str(o['id'])))
        leg['_dirty'] = True

    def _estimate_next(self, now):
        if self.busy['estimation']:
            return
        leg = next((l for l in self.legs if l['_dirty']), None)
        if leg is None:
            return
        leg['_dirty'] = False
        leg['_version'] += 1
        version = leg['_version']
        snapshot = deepcopy(leg['observations'])

        def completed(value, _cost, end):
            self.busy['estimation'] = False
            leg['drain_until_s'] = max(leg['drain_until_s'], end)
            if value is not None:
                entry = dict(
                    id='estimate:' + str(version),
                    available_s=end - leg['origin_s'],
                    observation_version=version,
                    result=deepcopy(value),
                )
                leg['estimates'].append(entry)
                if value.get('blocks_previous_plan'):
                    leg['_blocked'] = version
                    if self.pending_plan and self.pending_plan[0] is leg:
                        self.pending_plan = None
                elif leg is self.active and leg['commitment'] is None:
                    self.pending_plan = (leg, version, deepcopy(value), snapshot)
                self._check_later(
                    leg, end + (self.config.command_ms + self.config.reaction_ms) / 1000
                )
            self._plan_next(end)
            self._estimate_next(end)

        self._calculate(
            'estimation',
            leg,
            snapshot,
            now,
            completed,
            dict(side=self.side, segment=len(self.legs) - 1, version=version),
        )

    def _plan_next(self, now):
        if self.busy['planning'] or self.pending_plan is None:
            return
        leg, version, value, snapshot = self.pending_plan
        self.pending_plan = None
        if leg is not self.active or leg['commitment'] is not None:
            return
        origin = leg['origin_s']
        if now >= origin + self.config.hit_time_s:
            return
        value['_planning_dispatch_s'] = now - origin
        value['_planning_allowance_s'] = max(0.01, 1.25 * self.planning_cost_s)

        def completed(planned, cost, end):
            self.planning_cost_s = cost
            self.busy['planning'] = False
            leg['drain_until_s'] = max(leg['drain_until_s'], end)
            if planned is not None and version > leg['_blocked']:
                available = end - origin
                effective = available + (self.config.command_ms + self.config.reaction_ms) / 1000
                update = dict(
                    id='plan:' + str(version),
                    available_s=available,
                    effective_s=effective,
                    capture_s=snapshot[-1]['capture_s'],
                    latest_capture_s=max(o['capture_s'] for o in snapshot),
                    observation_version=version,
                    consumed_capture_ids=[o['id'] for o in snapshot],
                    result=deepcopy(planned),
                    expired=effective > self.config.hit_time_s,
                    activated=effective <= self.config.hit_time_s,
                )
                leg['updates'].append(update)
                leg['_acquisition'].prepare(update)
                self._check_later(leg, origin + effective)
            self._plan_next(end)

        self._calculate(
            'planning', leg, value, now, completed, dict(side=self.side, version=version)
        )

    def _check_later(self, leg, when):
        self.post(when, 0.5, lambda: self._check(leg, when))

    def _check(self, leg, now):
        if leg is not self.active or leg['commitment'] is not None:
            return
        acquisition = leg['_acquisition']
        # Subtracting a segment origin can round a scheduled cutoff down.
        commitment = acquisition.check(now - leg['origin_s'] + 1e-9)
        if commitment is None:
            self._prepare(leg, now)
            self._set_alarm(leg, now)
            return
        # Existing policy may replay an earlier cutoff. A live world cannot
        # retrospectively execute it: reject rather than time-travel a stroke.
        cutoff = commitment['capture_end_s']
        if abs(leg['origin_s'] + cutoff - now) > 1e-7:
            self._cancel_preparation(leg, now, 'late_commitment_rejected')
            leg['closed_reason'] = 'late_commitment_rejected'
            self.active = None
            return
        chosen = next(u for u in leg['updates'] if u['id'] == commitment['update_id'])
        leg['commitment'] = dict(
            update_id=chosen['id'], cutoff_s=cutoff, source='own_completed_camera_history'
        )
        planned_hit_s = leg['origin_s'] + chosen['result']['return_plan']['deadline_s']
        self.detector.own_shot_lands_s = planned_hit_s + leg['target']['duration_s']
        # Exclude newer captures from this immutable receive segment, while
        # retaining and processing them in the continuous camera history.
        leg['observations'] = [o for o in leg['observations'] if o['capture_s'] < cutoff]
        command = dict(
            side=self.side, origin_s=leg['origin_s'], cutoff_s=cutoff, update=deepcopy(chosen)
        )
        self.commands.append(command)
        self.command_sink(command)

    def _set_alarm(self, leg, now):
        """Check again when the current plan is due; an alarm for an older plan is ignored."""
        cutoff = leg['_acquisition'].selector.next_cutoff_s()
        if cutoff == leg['_alarm_s'] or cutoff is None or leg['origin_s'] + cutoff < now:
            return
        leg['_alarm_s'] = cutoff
        when = leg['origin_s'] + cutoff

        def ring():
            if leg['_alarm_s'] == cutoff:
                self._check(leg, when)

        self.post(when, 0.5, ring)

    def _prepare(self, leg, now):
        if self.preparation_sink is None:
            return
        chosen = leg['_acquisition'].plan_to_prepare(now - leg['origin_s'] + 1e-9)
        if chosen is None:
            self._cancel_preparation(leg, now, 'no_eligible_plan')
            return
        if (
            now
            >= leg['origin_s']
            + chosen['result']['return_plan']['deadline_s']
            - STROKE_BUFFER_S
            - 0.01
        ):
            return
        if chosen['id'] == leg['_prepared']:
            return
        leg['_prepared'] = chosen['id']
        command = dict(
            kind='prepare',
            side=self.side,
            time_s=now,
            origin_s=leg['origin_s'],
            update=deepcopy(chosen),
            segment=leg['turn'],
        )
        self.preparation_commands.append(command)
        self.preparation_sink(command)

    def _cancel_preparation(self, leg, now, reason, delayed=False):
        if (
            self.preparation_sink is None
            or leg['commitment'] is not None
            or leg['_prepared'] is None
        ):
            return
        previous = leg['_prepared']
        leg['_prepared'] = None
        effective = (
            now + (self.config.command_ms + self.config.reaction_ms) / 1000 if delayed else now
        )
        command = dict(
            kind='cancel_preparation',
            side=self.side,
            time_s=effective,
            origin_s=leg['origin_s'],
            segment=leg['turn'],
            update_id=previous,
            reason=reason,
        )

        def send():
            self.preparation_commands.append(command)
            self.preparation_sink(command)

        if delayed:
            self.post(effective, 0.5, send)
        else:
            send()

    def export(self):
        for leg in self.legs:
            for entry in leg['estimates'] + leg['updates']:
                if isinstance(entry.get('result'), dict):
                    entry['result'].pop('_fit', None)
            leg['acquisition'] = [
                dict(c, capture_s=c['capture_s'] - leg['origin_s'])
                for c in self.acquisition
                if c['id'] in leg['_ids']
                and leg['_acquisition'].accepts(c['capture_s'] - leg['origin_s'])
            ]
            leg['trace'] = [
                dict(t, start_s=t['start_s'] - leg['origin_s'], end_s=t['end_s'] - leg['origin_s'])
                for t in self.trace
                if t['start_s'] >= leg['origin_s']
            ]
            leg['metrics'] = dict(
                captures=len(leg['acquisition']),
                detections_completed=len(leg['observations']),
                queue_dropped=0,
                stale_dropped=0,
            )
        return [dict((k, v) for k, v in leg.items() if not k.startswith('_')) for leg in self.legs]
