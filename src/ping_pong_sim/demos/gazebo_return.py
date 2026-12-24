"""Live Gazebo camera/controller demo. Gazebo bindings are imported only at startup."""

import argparse
from bisect import bisect_left
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from io import BytesIO
import json
from queue import Queue
from threading import RLock, Thread
from time import monotonic
from urllib.parse import urlparse

import numpy as np
from PIL import Image

from ping_pong_sim.control.gazebo_return import CameraReturnController
from ping_pong_sim.evaluation.gazebo_return import GazeboReturnEvaluation
from ping_pong_sim.planning.fanuc_lrmate import (
    JOINT_LOWER_RAD,
    JOINT_SPEED_LIMIT_RAD_S,
    JOINT_UPPER_RAD,
)
from ping_pong_sim.simulation.gazebo_transport import GazeboTransport, return_camera_calibrations


class SimulationClock:
    def __init__(self):
        self.lock = RLock()
        self.time = None
        self.paused = False
        self.updated = None
        self.factor = None
        self.checkpoint = None

    def update(self, value, paused):
        if not np.isfinite(value) or value < 0:
            raise ValueError('invalid simulation timestamp')
        wall = monotonic()
        with self.lock:
            if self.time is not None and value < self.time:
                return  # Lower-rate statistics may arrive behind telemetry.
            self.time, self.updated = value, wall
            if paused is not None:
                self.paused = paused
            if self.checkpoint is None:
                self.checkpoint = (value, wall)
            elif wall - self.checkpoint[1] >= 1:
                self.factor = (value - self.checkpoint[0]) / (wall - self.checkpoint[1])
                self.checkpoint = (value, wall)

    def now(self):
        with self.lock:
            if self.updated is None or monotonic() - self.updated > 1:
                return None
            return self.time

    def status(self):
        with self.lock:
            return dict(
                time_s=self.time,
                paused=self.paused,
                real_time_factor=self.factor,
                connected=self.updated is not None and monotonic() - self.updated < 1,
            )


class GazeboReturnApplication:
    def __init__(self, transport_factory=GazeboTransport):
        self.lock = RLock()
        self.clock = SimulationClock()
        self.frames = Queue()
        self.images = {}
        self.joint_positions = None
        self.joint_velocities = None
        self.joint_state_time = None
        self.active_joint_command = None
        self.hold_required = False
        self.arm_hold_status = 'not_requested'
        self.errors = deque(maxlen=12)
        self.trial = 0
        self.pending_trial = None
        self.ready_trial = None
        self.native_status = 'waiting_for_plugin'
        self.closed = False
        self.cancelled_frames = 0
        self.evaluation = GazeboReturnEvaluation()
        self.controller = CameraReturnController(
            return_camera_calibrations(),
            self.clock.now,
            self._command,
            joint_state=self._measured_joint_positions,
        )
        self.transport = transport_factory(
            self._frame,
            self.clock.update,
            self._telemetry,
            self._contacts,
            self._error,
            self._joint_state,
        )
        self.worker = Thread(target=self._process_frames, name='gazebo-camera-fifo', daemon=True)
        self.worker.start()

    def _command(self, command):
        self.transport.publish(command)
        if command.get('action') == 'joint_trajectory':
            with self.lock:
                self.active_joint_command = command

    def _error(self, error):
        with self.lock:
            self.errors.append(str(error))

    def _frame(self, index, image, capture_s):
        if self.closed:
            return
        # Preview is display-only; the controller receives a separate FIFO item for every capture.
        buffer = BytesIO()
        Image.fromarray(image).save(buffer, format='JPEG', quality=75)
        with self.lock:
            self.images[index] = buffer.getvalue()
            trial = self.ready_trial
        if trial is not None and self.controller.accepts(capture_s):
            self.frames.put((trial, index, image, capture_s))

    def _telemetry(self, value):
        trial, native = value.get('trial'), str(value.get('plugin_status', 'unknown'))
        begin = False
        with self.lock:
            self.native_status = native
            if trial == self.pending_trial and native == 'launched':
                self.pending_trial = None
                begin = True
        if begin:
            origin = float(value['time_s'])
            self.controller.start(trial, origin)
            with self.lock:
                self.evaluation.start(trial, origin)
                self.ready_trial = trial
        with self.lock:
            self.evaluation.telemetry(value)

    def _contacts(self, rows):
        with self.lock:
            for row in rows:
                self.evaluation.contact(row)

    def _process_frames(self):
        while True:
            item = self.frames.get()
            try:
                if item is None:
                    return
                trial, camera, image, capture = item
                with self.lock:
                    current = self.ready_trial
                if trial != current:
                    with self.lock:
                        self.cancelled_frames += 1
                    continue
                self.controller.observe(trial, camera, image, capture)
                # Coalesce solver requests only. Every accepted frame is still detected.
                if self.frames.empty():
                    self.controller.try_plan()
                    report = self.controller.status()
                    with self.lock:
                        self.evaluation.set_plan(report)
            except Exception as exc:
                self._error(f'camera worker: {type(exc).__name__}: {exc}')
            finally:
                self.frames.task_done()

    def launch(self, seed=0):
        if type(seed) is not int or not 0 <= seed <= 1_000_000:
            raise ValueError('seed must be an integer in 0..1000000')
        if self.clock.now() is None:
            raise RuntimeError('Gazebo clock unavailable; wait for the native world to start')
        if self.clock.status()['paused']:
            raise RuntimeError('unpause Gazebo before launching a trial')
        self.controller.cancel()
        if not self._hold_arm():
            raise RuntimeError(
                'launch refused: current measured joint state is unavailable; arm hold pending'
            )
        rng = np.random.default_rng(seed)
        with self.lock:
            self.trial += 1
            trial = self.trial
            self.pending_trial, self.ready_trial = trial, None
        # Launch inputs belong to the external world, not the estimator or planner.
        command = dict(
            action='launch',
            trial=trial,
            position=[-1.1, float(rng.uniform(-0.15, 0.15)), 1.45],
            velocity=[2.8, float(rng.uniform(-0.1, 0.1)), 4.0],
            spin=[0, 0, 0],
        )
        self._command(command)
        return dict(trial=trial, stage='awaiting_launch_ack', seed=seed)

    def reset(self):
        self.controller.cancel()
        self._hold_arm()
        with self.lock:
            self.pending_trial, self.ready_trial = None, None
            self.evaluation = GazeboReturnEvaluation()
        self._command(dict(action='reset'))
        return dict(stage='reset_sent')

    def _joint_state(self, value):
        positions = np.asarray(value.get('positions'), dtype=float)
        velocities = np.asarray(value.get('velocities'), dtype=float)
        state_time = float(value.get('time_s', np.nan))
        if (
            positions.shape != (6,)
            or velocities.shape != (6,)
            or not np.isfinite(np.r_[positions, velocities, state_time]).all()
        ):
            raise ValueError('invalid FANUC joint-state sample')
        if np.any(positions < JOINT_LOWER_RAD) or np.any(positions > JOINT_UPPER_RAD):
            raise ValueError('measured FANUC joint position exceeds sourced bounds')
        now = self.clock.now()
        if now is not None and state_time > now + 0.02:
            raise ValueError('FANUC joint-state timestamp is in the future')
        with self.lock:
            if self.joint_state_time is not None and state_time < self.joint_state_time:
                return
            self.joint_positions = positions.tolist()
            self.joint_velocities = velocities.tolist()
            self.joint_state_time = state_time
            needs_hold = self.hold_required
            self.hold_required = False
        if needs_hold:
            self._hold_arm()

    def _measured_joint_positions(self):
        with self.lock:
            if self.joint_positions is None or self.joint_state_time is None:
                return None
            now = self.clock.now()
            if (
                now is None
                or now < self.joint_state_time - 0.02
                or now - self.joint_state_time > 0.25
            ):
                return None
            return list(self.joint_positions)

    def _hold_arm(self):
        measured = self._measured_joint_positions()
        if measured is None:
            with self.lock:
                self.native_status = 'joint_hold_unavailable_no_feedback'
                self.hold_required = True
                self.arm_hold_status = 'pending_feedback'
            return False
        now = self.clock.now()
        if now is None:
            return False
        self._command(
            dict(
                action='joint_trajectory',
                trial=self.trial,
                start_time_s=float(now + 0.02),
                joint_names=[f'joint_{index}' for index in range(1, 7)],
                points=[
                    dict(
                        positions=measured,
                        velocities=[0.0] * 6,
                        effort=[0.0] * 6,
                        time_from_start_s=0.001,
                    )
                ],
            )
        )
        with self.lock:
            self.arm_hold_status = 'hold_trajectory_published'
        return True

    def robot_check(self):
        if self.clock.status()['paused']:
            raise RuntimeError('unpause Gazebo before the robot-only check')
        measured = self._measured_joint_positions()
        if measured is None:
            raise RuntimeError('measured FANUC joint state unavailable or stale')
        start = self.clock.now()
        current = np.asarray(measured, dtype=float)
        targets = [
            np.array([0.12, -0.18, 0.20, 0.08, -0.18, 0.12]),
            np.array([-0.12, 0.12, -0.10, -0.08, 0.12, -0.12]),
            np.zeros(6),
        ]
        if np.any(current < JOINT_LOWER_RAD) or np.any(current > JOINT_UPPER_RAD):
            raise RuntimeError('measured FANUC joint state exceeds sourced position bounds')
        if any(
            np.any(target < JOINT_LOWER_RAD) or np.any(target > JOINT_UPPER_RAD)
            for target in targets
        ):
            raise RuntimeError('robot-check target exceeds sourced position bounds')
        self.controller.cancel()
        with self.lock:
            self.pending_trial = None
            self.ready_trial = None
        points = [
            dict(
                positions=current.tolist(),
                velocities=[0.0] * 6,
                effort=[0.0] * 6,
                time_from_start_s=0.0,
            )
        ]
        elapsed = 0.0
        for goal in targets:
            delta = goal - current
            duration = max(
                0.8,
                float(np.max(1.875 * np.abs(delta) / (0.25 * JOINT_SPEED_LIMIT_RAD_S))),
            )
            steps = max(1, int(np.ceil(duration / 0.01)))
            for step in range(1, steps + 1):
                u = step / steps
                blend = 10 * u**3 - 15 * u**4 + 6 * u**5
                blend_velocity = (30 * u**2 - 60 * u**3 + 30 * u**4) / duration
                q = current + blend * delta
                qd = blend_velocity * delta
                elapsed += duration / steps
                points.append(
                    dict(
                        positions=q.tolist(),
                        velocities=qd.tolist(),
                        effort=[0.0] * 6,
                        time_from_start_s=float(elapsed),
                    )
                )
            current = goal
        if np.any(
            np.abs(np.diff(np.asarray([point['positions'] for point in points]), axis=0))
            / np.diff([point['time_from_start_s'] for point in points])[:, None]
            > JOINT_SPEED_LIMIT_RAD_S
        ):
            raise RuntimeError('robot-check trajectory exceeds a sourced joint speed bound')
        command = dict(
            action='joint_trajectory',
            trial=self.trial,
            start_time_s=float(start + 0.1),
            joint_names=[f'joint_{index}' for index in range(1, 7)],
            points=points,
        )
        self._command(command)
        with self.lock:
            self.native_status = 'robot_check_sent'
            self.arm_hold_status = 'robot_check_trajectory_published'
        return dict(
            stage='robot_check_sent',
            measured_joints=measured,
            commanded_joints=targets[-1].tolist(),
            points=len(points),
        )

    def _joint_tracking_status(self):
        with self.lock:
            command = self.active_joint_command
            measured = self.joint_positions
            state_time = self.joint_state_time
        now = self.clock.now()
        if command is None or measured is None or state_time is None or now is None:
            return None
        if now < state_time - 0.02 or now - state_time > 0.25:
            return dict(stage='joint_feedback_stale', sample_time_s=state_time)
        elapsed = now - command['start_time_s']
        if elapsed < 0:
            return dict(stage='scheduled', starts_at_s=command['start_time_s'])
        rows = command['points']
        point_times = [point['time_from_start_s'] for point in rows]
        index = min(bisect_left(point_times, elapsed), len(rows) - 1)
        target = rows[index]['positions']
        errors = np.asarray(measured) - np.asarray(target)
        return dict(
            target_joints_rad=list(map(float, target)),
            measured_joints_rad=list(map(float, measured)),
            signed_error_rad=errors.tolist(),
            max_abs_error_rad=float(np.max(np.abs(errors))),
            sample_time_s=state_time,
            stage='measured_joint_tracking_error_not_controller_progress',
        )

    def status(self):
        controller = self.controller.status()
        with self.lock:
            return dict(
                clock=self.clock.status(),
                controller=controller,
                evaluation=self.evaluation.status(),
                native_status=self.native_status,
                pending_trial=self.pending_trial,
                backlog=self.frames.qsize(),
                cancelled_pending_frames=self.cancelled_frames,
                errors=list(self.errors),
                camera_frames=list(self.images),
                joint_positions=self.joint_positions,
                joint_velocities=self.joint_velocities,
                joint_state_time_s=self.joint_state_time,
                joint_tracking=self._joint_tracking_status(),
                arm_hold_status=self.arm_hold_status,
            )

    def close(self):
        self.closed = True
        self.transport.close()
        self.frames.put(None)
        self.worker.join(timeout=5)


def handler(application):
    class Handler(BaseHTTPRequestHandler):
        def _send(self, status, content, content_type):
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(content)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(content)

        def do_GET(self):
            path = urlparse(self.path).path
            if path == '/':
                self._send(
                    200,
                    files('ping_pong_sim.data').joinpath('web/gazebo_return.html').read_bytes(),
                    'text/html; charset=utf-8',
                )
            elif path == '/api/status':
                self._send(
                    200,
                    json.dumps(application.status(), allow_nan=False).encode(),
                    'application/json',
                )
            elif path in ('/camera/0.jpg', '/camera/1.jpg'):
                index = int(path.split('/')[2].split('.')[0])
                with application.lock:
                    image = application.images.get(index)
                self._send(
                    200 if image else 503,
                    image or b'camera not ready',
                    'image/jpeg' if image else 'text/plain',
                )
            else:
                self._send(404, b'not found', 'text/plain')

        def do_POST(self):
            path = urlparse(self.path).path
            if path not in ('/api/launch', '/api/reset', '/api/robot-check'):
                self._send(404, b'not found', 'text/plain')
                return
            try:
                # JSON content-type prevents cross-origin simple-form commands; no CORS enabled.
                if self.headers.get('Content-Type', '').split(';')[0] != 'application/json':
                    raise ValueError('application/json required')
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 1024:
                    raise ValueError('JSON request body required (maximum 1024 bytes)')
                request = json.loads(self.rfile.read(size))
                if not isinstance(request, dict):
                    raise ValueError('JSON object required')
                value = (
                    application.launch(request.get('seed', 0))
                    if path == '/api/launch'
                    else application.reset()
                    if path == '/api/reset'
                    else application.robot_check()
                )
                self._send(200, json.dumps(value).encode(), 'application/json')
            except (ValueError, RuntimeError) as exc:
                self._send(400, json.dumps(dict(error=str(exc))).encode(), 'application/json')

        def log_message(self, *args):
            pass

    return Handler


def legacy_main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8081)
    args = parser.parse_args()
    application = GazeboReturnApplication()
    server = ThreadingHTTPServer((args.host, args.port), handler(application))
    print(f'Gazebo return demo http://{args.host}:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        application.close()


def run_server(host='127.0.0.1', port=8081):
    application = GazeboReturnApplication()
    server = ThreadingHTTPServer((host, port), handler(application))
    try:
        server.serve_forever()
    finally:
        server.server_close()
        application.close()


def main():
    import sys

    if '--single-return' in sys.argv:
        sys.argv.remove('--single-return')
        legacy_main()
    else:
        from ping_pong_sim.demos.gazebo_rally import main as rally_main

        rally_main()


if __name__ == '__main__':
    main()
