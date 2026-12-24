"""RGB-estimated return planning with measured joint feedback for motion execution.

Ball truth, launch velocity and contact telemetry never enter estimation or
planning. Measured six-joint positions seed the bounded arm IK/executor only.
Simulation timestamps select deadlines; actual wall time is never hidden.
"""

from dataclasses import asdict
from threading import RLock
from time import perf_counter

import numpy as np
from scipy.spatial.transform import Rotation

from ping_pong_sim.planning.fanuc_lrmate import (
    JOINT_NAMES,
    JOINT_SPEED_LIMIT_RAD_S,
    forward_kinematics,
    inverse_kinematics,
)

from ping_pong_sim.estimation.multiview_bearing import estimate
from ping_pong_sim.perception.camera_bearing import frame_to_bearing
from ping_pong_sim.planning.return_planning import ReturnTarget, plan_return


class CameraReturnController:
    def __init__(
        self, cameras, clock, command_sink, *, joint_state, estimator=estimate, planner=plan_return
    ):
        self.cameras, self.clock, self.command_sink = cameras, clock, command_sink
        self.joint_state = joint_state
        self.estimator, self.planner = estimator, planner
        self.lock = RLock()
        self.trial = 0
        self.origin = None
        self.target = ReturnTarget(x=-0.8, y=0.2, z=0.78, duration_s=0.45)
        self.history = []
        self.seen = set()
        self.attempt_version = 0
        self.report = dict(stage='idle', observations=0, attempts=0, commands=0)

    def start(self, trial, origin):
        if not np.isfinite(origin) or origin < 0:
            raise ValueError('nonnegative simulation origin required')
        with self.lock:
            self.trial, self.origin = trial, float(origin)
            self.history, self.seen = [], set()
            self.attempt_version = 0
            self.report = dict(
                stage='observing',
                observations=0,
                attempts=0,
                commands=0,
                trial=trial,
                origin_s=origin,
                target=asdict(self.target),
            )

    def cancel(self):
        with self.lock:
            self.origin = None
            self.report['stage'] = 'cancelled'

    def accepts(self, capture_s):
        with self.lock:
            return self.origin is not None and self.origin <= capture_s <= self.origin + 4.0

    def observe(self, trial, camera, image, capture_s):
        with self.lock:
            if trial != self.trial or not self.accepts(capture_s):
                return
            key = (camera, capture_s)
            if key in self.seen:
                return
            self.seen.add(key)
            origin = self.origin
        began = perf_counter()
        observation = frame_to_bearing(image, 1 + capture_s - origin, self.cameras[camera])
        row = dict(
            camera=camera,
            capture_s=capture_s,
            row=observation.row,
            detection=asdict(observation.detection),
            wall_s=perf_counter() - began,
        )
        with self.lock:
            if trial == self.trial and self.origin == origin:
                self.history.append(row)
                self.history.sort(key=lambda item: (item['capture_s'], item['camera']))
                self.report['observations'] = sum(item['row'] is not None for item in self.history)
                self.report['processed_frames'] = len(self.history)
                self.report['last_detection'] = row['detection']['status']

    def _snapshot_for_solve(self):
        with self.lock:
            if self.origin is None or self.report['commands'] or len(self.history) < 8:
                return None
            streams = [
                np.asarray(
                    [
                        item['row']
                        for item in self.history
                        if item['camera'] == index and item['row'] is not None
                    ],
                    dtype=float,
                ).reshape(-1, 3)
                for index in range(len(self.cameras))
            ]
            count = sum(map(len, streams))
            if min(map(len, streams)) < 4 or count <= self.attempt_version:
                return None
            if min(stream[-1, 2] - stream[0, 2] for stream in streams) < 0.08:
                return None
            now = self.clock()
            if now is None or now > self.origin + 1.3:
                self.report['stage'] = 'missed_deadline'
                return None
            self.attempt_version = count
            self.report['attempts'] += 1
            self.report['stage'] = 'estimating'
            return self.trial, self.origin, streams

    def try_plan(self):
        snapshot = self._snapshot_for_solve()
        if snapshot is None:
            return
        trial, origin, streams = snapshot
        began = perf_counter()
        try:
            fit = self.estimator(
                streams,
                [camera.observer for camera in self.cameras],
                angular_sigma_rad=0.003,
                spin_sigma_rad_s=100,
                max_nfev=30,
            )
            now = self.clock()
            if now is None:
                raise ValueError('simulation clock unavailable')
            times = np.linspace(max(now - origin + 0.30, 0.45), 1.35, 121)
            if times[0] >= times[-1]:
                raise ValueError('no time left for a stroke')
            positions = fit.predict(1 + times)
            eligible = (
                (positions[:, 0] >= 0.45)
                & (positions[:, 0] <= 1.35)
                & (positions[:, 2] >= 0.90)
                & (positions[:, 2] <= 2.4)
            )
            if not eligible.any():
                raise ValueError('no predicted free-flight interception in receiving workspace')
            deadline = float(times[np.flatnonzero(eligible)[0]])
            with self.lock:
                if trial != self.trial or self.origin != origin:
                    return
                self.report.update(
                    stage='planning',
                    incoming_path=positions.tolist(),
                    angular_rms_rad=float(fit.angular_rms_rad),
                )
            plan = self.planner(fit, deadline, self.target)
            if plan is None:
                raise ValueError('planner found no verified candidate')
            dispatch = self.clock()
            if dispatch is None or dispatch + 0.12 >= origin + deadline:
                raise ValueError('plan completed too late to dispatch safely')
            if self.joint_state is None:
                raise ValueError('measured FANUC joint state unavailable')
            measured = self.joint_state()
            if measured is None or len(measured) != 6 or not np.isfinite(measured).all():
                raise ValueError('measured FANUC joint state unavailable or invalid')
            # Candidate IK is checked before dispatch; only reachable, bounded poses pass.
            normal = np.asarray(plan['normal'], float)
            normal /= np.linalg.norm(normal)
            center = np.asarray(plan['contact_position']) - 0.026 * normal
            start = dispatch + 0.10
            from ping_pong_sim.control.racket_motion import PersistentRacket, rest

            base = np.array([1.7, 0.0, 0.76])
            base_rotation = Rotation.from_euler('z', np.pi).as_matrix()
            measured_fk = forward_kinematics(measured)
            measured_pose = rest(
                base + base_rotation @ measured_fk['tool'],
                base_rotation @ measured_fk['rotation'],
            )
            racket = PersistentRacket(1, ready_state=measured_pose)
            racket.hold_phase = 'measured_joint_state'
            motion = racket.install(
                start, origin + deadline, center, normal, plan['surface_velocity']
            )
            sample_times = np.arange(start, origin + deadline + 0.665, 0.010)
            sample_times = np.r_[sample_times, origin + deadline + 0.665]
            joint_points = []
            seed = np.asarray(measured, dtype=float)
            world_to_base = base_rotation.T
            previous_time = dispatch
            for time in sample_times:
                state, _ = racket.evaluate(time)
                local_position = world_to_base @ (state.position - base)
                local_rotation = world_to_base @ state.rotation
                seed = inverse_kinematics(local_position, local_rotation, seed_rad=seed)
                dt = float(time - previous_time)
                previous_joints = (
                    np.asarray(joint_points[-1]['positions'])
                    if joint_points
                    else np.asarray(measured)
                )
                speed = np.abs(seed - previous_joints) / dt
                if np.any(speed > JOINT_SPEED_LIMIT_RAD_S):
                    raise ValueError(
                        'planned FANUC trajectory exceeds a sourced joint speed bound, including its initial transition'
                    )
                joint_points.append(
                    dict(positions=seed.tolist(), time_from_start_s=float(time - start))
                )
                previous_time = float(time)
            command = dict(
                action='joint_trajectory',
                trial=trial,
                start_time_s=float(start),
                joint_names=list(JOINT_NAMES),
                points=joint_points,
            )
            with self.lock:
                if trial != self.trial or self.origin != origin:
                    return
                if self.clock() + 0.02 >= start:
                    raise ValueError('trajectory serialization missed command start')
                self.command_sink(command)
                self.report.update(
                    stage='joint_trajectory_sent',
                    commands=1,
                    plan=plan,
                    motion=motion,
                    commanded_joints=joint_points[-1]['positions'],
                    measured_joints=list(map(float, measured)),
                    hit_time_s=origin + deadline,
                    command_time_s=dispatch,
                    controller_wall_s=perf_counter() - began,
                )
        except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
            with self.lock:
                if trial == self.trial and self.origin == origin:
                    self.report.update(
                        stage='no_command', error=str(exc), controller_wall_s=perf_counter() - began
                    )

    def status(self):
        from copy import deepcopy

        with self.lock:
            return deepcopy(self.report)
