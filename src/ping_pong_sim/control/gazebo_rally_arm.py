"""Bounded measured-state FANUC executor for autonomous Gazebo return plans.

This adapter consumes only peer estimates and measured joint feedback. It does
not observe ball/world truth and never assumes a published command was followed.
"""

from copy import deepcopy
from threading import RLock

import numpy as np
from scipy.spatial.transform import Rotation

from ping_pong_sim.control.bounce_receive import STROKE_BUFFER_S
from ping_pong_sim.control.racket_motion import PersistentRacket, rest
from ping_pong_sim.planning.fanuc_lrmate import (
    JOINT_LOWER_RAD,
    JOINT_NAMES,
    JOINT_SPEED_LIMIT_RAD_S,
    JOINT_UPPER_RAD,
    forward_kinematics,
    inverse_kinematics,
)

RACKET_CENTER_OFFSET_M = 0.026
SAMPLE_STEP_S = 0.01
FEEDBACK_MAX_AGE_S = 0.25
# Native transport needs a future header; this is scheduling headroom, not
# extra strike time. Absolute hit times remain fixed when paths are sliced.
COMMAND_LEAD_S = 0.002
ROBOT_CHECK_EXCURSION_RAD = np.deg2rad(15.0)
ROBOT_CHECK_MOVE_S = 1.5
ROBOT_CHECK_PAUSE_S = 0.5
BASE_ROTATION = {1: Rotation.from_euler('z', np.pi).as_matrix(), -1: np.eye(3)}


class GazeboRallyArmExecutor:
    """Prepare, validate, and execute peer-selected six-joint trajectories."""

    def __init__(
        self, side, clock, joint_state, publish, *, generation_valid=None, feedback_at=None
    ):
        if side not in (-1, 1):
            raise ValueError('side must be +/-1')
        self.side, self.clock, self.joint_state, self.publish = side, clock, joint_state, publish
        self.feedback_at = feedback_at
        self.generation_valid = generation_valid or (lambda: True)
        self.base_position = np.array([side * 1.7, 0.0, 0.76])
        self.base_rotation = BASE_ROTATION[side]
        self.lock = RLock()
        self.cache = {}
        self.active_token = None
        self.cancelled = set()
        self.state = dict(
            stage='idle',
            accepted=0,
            rejected=0,
            committed=0,
            point_count=0,
            current_target=None,
            latest_reason=None,
            tracking_error_rad=None,
        )

    def _reject(self, reason):
        self.state.update(
            stage='rejected', rejected=self.state['rejected'] + 1, latest_reason=str(reason)
        )
        return False

    def _now(self):
        now = self.clock()
        if now is None or not np.isfinite(now):
            raise ValueError('simulation clock unavailable')
        return float(now)

    def _feedback(self, now):
        sample = self.feedback_at(now) if self.feedback_at is not None else self.joint_state()
        if not isinstance(sample, dict):
            raise ValueError('measured joint feedback unavailable')
        when = sample.get('time_s')
        q, qd = (
            np.asarray(sample.get('positions'), float),
            np.asarray(sample.get('velocities'), float),
        )
        if (
            q.shape != (6,)
            or qd.shape != (6,)
            or not np.isfinite(q).all()
            or not np.isfinite(qd).all()
        ):
            raise ValueError('feedback requires six finite positions and velocities')
        if when is None or not np.isfinite(when):
            raise ValueError('joint feedback timestamp is invalid')
        age = now - float(when)
        if age < -1e-9:
            raise ValueError(f'joint feedback is future-dated ({-age:.3f} s ahead)')
        if age > FEEDBACK_MAX_AGE_S:
            raise ValueError(
                f'joint feedback is stale ({age:.3f} s old; limit {FEEDBACK_MAX_AGE_S:.3f} s)'
            )
        if np.any(q < JOINT_LOWER_RAD) or np.any(q > JOINT_UPPER_RAD):
            raise ValueError('measured joints exceed sourced position bounds')
        return q, qd, float(when)

    def _pose_to_joints(self, position, rotation, seed):
        local_p = self.base_rotation.T @ (position - self.base_position)
        local_r = self.base_rotation.T @ rotation
        q = inverse_kinematics(local_p, local_r, seed_rad=seed)
        if (
            q.shape != (6,)
            or not np.isfinite(q).all()
            or np.any(q < JOINT_LOWER_RAD)
            or np.any(q > JOINT_UPPER_RAD)
        ):
            raise ValueError('IK returned invalid or out-of-bounds joints')
        fk = forward_kinematics(q)
        if (
            np.linalg.norm(fk['tool'] - local_p) > 0.001
            or Rotation.from_matrix(fk['rotation'].T @ local_r).magnitude() > 0.01
        ):
            raise ValueError('IK pose verification failed')
        return q

    def _trajectory(self, racket, now, end, q0, qd0, tool_roll=None):
        if end <= now:
            raise ValueError('trajectory end must follow its start')
        count = int(np.ceil((end - now) / SAMPLE_STEP_S))
        times = np.linspace(now, end, count + 1)
        boundaries = [
            t for segment in racket.segments for t in (segment.start, segment.end) if now < t < end
        ]
        times = np.unique(np.r_[times, boundaries])
        points, previous, previous_time = [], q0.copy(), now
        for index, sample_time in enumerate(times):
            state, phase = racket.evaluate(float(sample_time))
            # A JTC command begins from measured joints; solving the same pose at
            # t=0 can select an equivalent but physically distant IK branch.
            q = (
                q0.copy()
                if index == 0
                else self._pose_to_joints(
                    state.position,
                    state.rotation if tool_roll is None else state.rotation @ tool_roll,
                    previous,
                )
            )
            dt = float(sample_time - previous_time)
            if dt > 0:
                speeds = np.abs(q - previous) / dt
                joint = int(np.argmax(speeds / JOINT_SPEED_LIMIT_RAD_S))
                if speeds[joint] > JOINT_SPEED_LIMIT_RAD_S[joint]:
                    raise ValueError(
                        f'joint speed bound: {JOINT_NAMES[joint]} {speeds[joint]:.2f} > '
                        f'{JOINT_SPEED_LIMIT_RAD_S[joint]:.2f} rad/s ({phase})'
                    )
            points.append(
                dict(
                    positions=q.tolist(),
                    velocities=[0.0] * 6,
                    effort=[0.0] * 6,
                    time_from_start_s=float(sample_time - now),
                )
            )
            previous, previous_time = q, float(sample_time)
        # Explicitly check the measured initial velocity against the first interval.
        if len(points) > 1 and np.any(
            np.abs(np.asarray(points[1]['positions']) - q0) / (times[1] - now) + np.abs(qd0)
            > JOINT_SPEED_LIMIT_RAD_S
        ):
            raise ValueError('initial measured transition exceeds sourced joint speed bound')
        return points

    def _command(self, start, points, kind):
        return dict(
            action='joint_trajectory',
            side=self.side,
            kind=kind,
            start_time_s=float(start),
            joint_names=list(JOINT_NAMES),
            points=points,
        )

    def prepare(self, command):
        with self.lock:
            try:
                now = self._now()
                if command.get('side') != self.side:
                    raise ValueError('preparation side mismatch')
                if command.get('kind') == 'cancel_preparation':
                    update_id = command.get('update_id')
                    if update_id is None:
                        raise ValueError('cancellation lacks update id')
                    return self.cancel(command)
                update = command.get('update', {})
                update_id = update.get('id')
                if update_id is None:
                    raise ValueError('preparation lacks update id')
                plan = update.get('result', {}).get('return_plan')
                if command.get('kind') != 'prepare' or not isinstance(plan, dict):
                    raise ValueError('invalid preparation command or missing return plan')
                if update_id in self.cancelled:
                    raise ValueError('preparation token was cancelled')
                deadline = float(plan['deadline_s'])
                hit = float(command['origin_s']) + deadline
                if now >= hit - STROKE_BUFFER_S:
                    raise ValueError('preparation arrived after the 40 ms commit cutoff')
                q, qd, _ = self._feedback(now)
                contact = np.asarray(plan['contact_position'], float)
                normal = np.asarray(plan['normal'], float)
                velocity = np.asarray(plan['surface_velocity'], float)
                if any(
                    a.shape != (3,) or not np.isfinite(a).all() for a in (contact, normal, velocity)
                ):
                    raise ValueError('return plan contains invalid 3D values')
                norm = np.linalg.norm(normal)
                if norm <= 1e-9:
                    raise ValueError('return plan normal is zero')
                normal /= norm
                center = contact - RACKET_CENTER_OFFSET_M * normal
                measured_fk = forward_kinematics(q)
                measured_rotation = self.base_rotation @ measured_fk['rotation']
                # A disk has no preferred roll about its normal. Preserve the
                # closest equivalent roll instead of making the wrist follow the
                # floating-racket adapter's arbitrary canonical x/y axes.
                from ping_pong_sim.simulation.inverse_contact_dynamics import _quat_from_z

                canonical_rotation = Rotation.from_quat(
                    np.roll(_quat_from_z(normal), -1)
                ).as_matrix()
                relative = canonical_rotation.T @ measured_rotation
                roll_angle = np.arctan2(
                    relative[1, 0] - relative[0, 1], relative[0, 0] + relative[1, 1]
                )
                tool_roll = Rotation.from_euler('z', roll_angle).as_matrix()
                racket = PersistentRacket(
                    self.side,
                    ready_state=rest(
                        self.base_position + self.base_rotation @ measured_fk['tool'],
                        measured_rotation @ tool_roll.T,
                    ),
                )
                # Use the available approach time instead of forcing the
                # floating-racket default 180 ms motion onto a bounded arm.
                staging = racket.prepare(
                    now, hit, center, normal, velocity, arrival_s=hit - STROKE_BUFFER_S
                )
                if staging is None:
                    raise ValueError('no staging time remains')
                # Candidate is cached in full but only preposition motion is sent.
                final_racket = PersistentRacket(self.side, ready_state=racket.ready)
                final_racket.segments = list(racket.segments)
                final_racket.hold = racket.hold
                final_racket.install(hit - STROKE_BUFFER_S, hit, center, normal, velocity)
                final_racket.segments = list(racket.segments) + final_racket.segments
                full = self._trajectory(final_racket, now, hit + 0.665, q, qd, tool_roll)
                stage_points = self._trajectory(racket, now, staging['arrival_s'], q, qd, tool_roll)
                if not self.generation_valid():
                    raise ValueError('executor generation is no longer valid')
                if self._now() >= hit - STROKE_BUFFER_S:
                    raise ValueError('preparation computation missed the 40 ms cutoff')
                candidate = dict(
                    full=full,
                    staging=stage_points,
                    start=now,
                    plan=deepcopy(plan),
                    hit=hit,
                    origin=float(command['origin_s']),
                    segment=command.get('segment'),
                    side=self.side,
                )
                # Numerical work consumes real simulator time. Trim from fresh
                # feedback, rather than letting JTC silently rebase a past header.
                finished = self._now()
                measured, velocity_now, _ = self._feedback(finished)
                start = finished + COMMAND_LEAD_S
                if start > now:
                    stage_points = self._trajectory_from_cached(
                        dict(start=now, full=stage_points), start, measured, velocity_now
                    )
                if finished >= hit - STROKE_BUFFER_S or not self.generation_valid():
                    raise ValueError('preparation publication missed its deadline or generation')
                if self._now() >= start:
                    raise ValueError('preparation transport headroom expired')
                self.publish(self._command(start, stage_points, 'preposition'))
                self.cache[update_id] = candidate
                self.active_token = update_id
                self.state.update(
                    stage='prepared',
                    accepted=self.state['accepted'] + 1,
                    point_count=len(stage_points),
                    current_target=contact.tolist(),
                    latest_reason=None,
                )
                return True
            except (KeyError, TypeError, ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                return self._reject(exc)

    def commit(self, command):
        with self.lock:
            try:
                now = self._now()
                if command.get('side') != self.side:
                    raise ValueError('commit side mismatch')
                update = command.get('update', {})
                update_id = update.get('id')
                cached = self.cache.get(update_id)
                if cached is None or update_id in self.cancelled or update_id != self.active_token:
                    raise ValueError('no matching eligible prepared candidate')
                if command.get('origin_s') != cached['origin'] or command.get('cutoff_s') is None:
                    raise ValueError('commit does not match prepared segment')
                if command.get('segment') != cached['segment']:
                    raise ValueError('commit does not match prepared segment')
                if update.get('result', {}).get('return_plan') != cached['plan']:
                    raise ValueError('commit plan differs from prepared candidate')
                cutoff = float(command['cutoff_s'])
                if abs(cached['origin'] + cutoff - now) > 1e-7:
                    raise ValueError('commit missed its exact cutoff')
                if now > cached['hit'] - STROKE_BUFFER_S + 1e-9:
                    raise ValueError('commit arrived beyond the original 40 ms cutoff')
                if not self.generation_valid():
                    raise ValueError('executor generation is no longer valid')
                q, qd, _ = self._feedback(now)
                plan = cached['plan']
                # Fresh feedback tracking against the exact cached candidate.
                expected = self._cached_pose_at(cached, now)
                tracking = float(np.max(np.abs(expected - q)))
                if tracking > 0.35:
                    raise ValueError(f'measured tracking error {tracking:.3f} rad exceeds gate')
                start = now + COMMAND_LEAD_S
                points = self._trajectory_from_cached(cached, start, q, qd)
                if self._now() > cached['hit'] - STROKE_BUFFER_S + 1e-9:
                    raise ValueError('commit computation missed the original 40 ms cutoff')
                if not self.generation_valid():
                    raise ValueError('executor generation is no longer valid')
                if self._now() >= start:
                    raise ValueError('commit transport headroom expired')
                self.publish(self._command(start, points, 'committed_return'))
                self.cache.pop(update_id, None)
                self.active_token = update_id
                self.state.update(
                    stage='committed',
                    committed=self.state['committed'] + 1,
                    point_count=len(points),
                    current_target=plan['contact_position'],
                    tracking_error_rad=tracking,
                    latest_reason=None,
                )
                return True
            except (KeyError, TypeError, ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                return self._reject(exc)

    def _trajectory_from_cached(self, cached, now, q, qd):
        elapsed = now - cached['start']
        future = [p for p in cached['full'] if p['time_from_start_s'] > elapsed + 1e-8]
        if not future:
            raise ValueError('cached trajectory has no future points')
        points = [
            dict(
                positions=q.tolist(), velocities=[0.0] * 6, effort=[0.0] * 6, time_from_start_s=0.0
            )
        ]
        previous, previous_time = q, 0.0
        for original in future:
            relative = float(original['time_from_start_s'] - elapsed)
            target = np.asarray(original['positions'], float)
            if (
                relative <= previous_time
                or np.any(target < JOINT_LOWER_RAD)
                or np.any(target > JOINT_UPPER_RAD)
            ):
                raise ValueError('cached trajectory time or joint bounds are invalid')
            if np.any(
                np.abs(target - previous) / (relative - previous_time) > JOINT_SPEED_LIMIT_RAD_S
            ):
                raise ValueError('fresh measured transition exceeds sourced joint speed bound')
            points.append(
                dict(
                    positions=target.tolist(),
                    velocities=[0.0] * 6,
                    effort=[0.0] * 6,
                    time_from_start_s=relative,
                )
            )
            previous, previous_time = target, relative
        first_dt = points[1]['time_from_start_s']
        if np.any(
            np.abs(np.asarray(points[1]['positions']) - q) / first_dt + np.abs(qd)
            > JOINT_SPEED_LIMIT_RAD_S
        ):
            raise ValueError('initial measured transition exceeds sourced joint speed bound')
        return points

    @staticmethod
    def _cached_pose_at(cached, now):
        elapsed = now - cached['start']
        points = cached['staging']
        prior = points[0]
        for point in points[1:]:
            if point['time_from_start_s'] >= elapsed:
                span = point['time_from_start_s'] - prior['time_from_start_s']
                if span <= 0:
                    return np.asarray(point['positions'], float)
                f = max(0.0, (elapsed - prior['time_from_start_s']) / span)
                return (1 - f) * np.asarray(prior['positions']) + f * np.asarray(point['positions'])
            prior = point
        return np.asarray(points[-1]['positions'], float)

    def cancel(self, command=None):
        with self.lock:
            if command is None:
                ids = set(self.cache) | {self.active_token}
            else:
                if command.get('side', self.side) != self.side:
                    return self._reject('cancellation side mismatch')
                ids = [command.get('update_id')]
            for token in ids:
                if token is not None:
                    if token == self.active_token:
                        self.hold()
                        self.active_token = None
                    self.cancelled.add(token)
                    self.cache.pop(token, None)
            return True

    def hold(self):
        with self.lock:
            try:
                now = self._now()
                q, _, _ = self._feedback(now)
                if not self.generation_valid():
                    return self._reject('executor generation is no longer valid')
                self.publish(
                    self._command(
                        now + COMMAND_LEAD_S,
                        [
                            dict(
                                positions=q.tolist(),
                                velocities=[0.0] * 6,
                                effort=[0.0] * 6,
                                time_from_start_s=0.0,
                            )
                        ],
                        'hold',
                    )
                )
                self.state.update(stage='held', point_count=1, latest_reason=None)
                self.active_token = None
                return True
            except (ValueError, RuntimeError) as exc:
                return self._reject(exc)

    def robot_check(self):
        with self.lock:
            try:
                now = self._now()
                q, _, _ = self._feedback(now)
                # Base swivel only, seeded from measured joints; never teleport
                # links or substitute an assumed home pose for feedback.
                offset = np.array([ROBOT_CHECK_EXCURSION_RAD, 0, 0, 0, 0, 0])
                targets = [
                    q + offset,
                    q - offset,
                    q,
                ]
                if any(np.any(t < JOINT_LOWER_RAD) or np.any(t > JOINT_UPPER_RAD) for t in targets):
                    raise ValueError('diagnostic target exceeds joint bounds')
                points = [
                    dict(
                        positions=q.tolist(),
                        velocities=[0.0] * 6,
                        effort=[0.0] * 6,
                        time_from_start_s=0.0,
                    )
                ]
                prior, elapsed = q.copy(), now
                for target in targets:
                    distance = float(np.max(np.abs(target - prior)))
                    duration = max(
                        ROBOT_CHECK_MOVE_S,
                        distance / float(np.min(JOINT_SPEED_LIMIT_RAD_S)) * 2.0,
                    )
                    for step in range(1, int(np.ceil(duration / SAMPLE_STEP_S)) + 1):
                        fraction = step / int(np.ceil(duration / SAMPLE_STEP_S))
                        smooth = fraction**3 * (10 - 15 * fraction + 6 * fraction**2)
                        sample = prior + smooth * (target - prior)
                        points.append(
                            dict(
                                positions=sample.tolist(),
                                velocities=[0.0] * 6,
                                effort=[0.0] * 6,
                                time_from_start_s=elapsed - now + duration * fraction,
                            )
                        )
                    elapsed += duration
                    elapsed += ROBOT_CHECK_PAUSE_S
                    points.append(
                        dict(
                            positions=target.tolist(),
                            velocities=[0.0] * 6,
                            effort=[0.0] * 6,
                            time_from_start_s=elapsed - now,
                        )
                    )
                    prior = target
                if not self.generation_valid():
                    raise ValueError('executor generation is no longer valid')
                command = self._command(now + COMMAND_LEAD_S, points, 'robot_check')
                self.publish(command)
                self.state.update(
                    stage='robot_check',
                    point_count=len(points),
                    current_target=targets[-1].tolist(),
                    latest_reason=None,
                )
                return command
            except (ValueError, RuntimeError, KeyError, np.linalg.LinAlgError) as exc:
                self._reject(exc)
                return None

    def status(self):
        with self.lock:
            result = deepcopy(self.state)
            now = self.clock()
            sample = (
                self.feedback_at(now)
                if self.feedback_at is not None and now is not None
                else self.joint_state()
            )
            if isinstance(sample, dict) and now is not None:
                try:
                    q = np.asarray(sample['positions'], float)
                    if q.shape == (6,) and np.isfinite(q).all():
                        result['measured_positions'] = q.tolist()
                        result['feedback_age_s'] = float(now - sample['time_s'])
                except (KeyError, TypeError, ValueError):
                    pass
            result['prepared_tokens'] = list(self.cache)
            result['errors'] = result['rejected']
            return result
