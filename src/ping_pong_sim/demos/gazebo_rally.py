"""Live two-sided Gazebo rally application and HTTP controls."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from io import BytesIO
import json
import math
import numpy as np
from threading import RLock
from urllib.parse import urlparse

from PIL import Image

from ping_pong_sim.control.gazebo_live_rally import LiveGazeboRally
from ping_pong_sim.control.gazebo_rally_arm import GazeboRallyArmExecutor
from ping_pong_sim.simulation.gazebo_ball_diagnostic import BallBounceDiagnostic
from ping_pong_sim.simulation.gazebo_rally_transport import (
    GazeboRallyTransport,
    rally_camera_calibrations,
)


class GazeboRallyApplication:
    def __init__(
        self,
        transport_factory=GazeboRallyTransport,
        arm_factory=GazeboRallyArmExecutor,
        *,
        duration_s=30,
        command_budget=24,
    ):
        self.lock = RLock()
        self.images = {}
        self.joint_states = {1: None, -1: None}
        self.errors = []
        self.rally = None
        self.physics_probe = None
        self.pending_clock = None
        self.transport = transport_factory(
            self._frame,
            self._clock,
            self._telemetry,
            self._contacts,
            self._error,
            self._joint_state,
        )
        self.rally = LiveGazeboRally(
            self.transport,
            arm_factory,
            rally_camera_calibrations(),
            duration_s=duration_s,
            command_budget=command_budget,
        )
        with self.lock:
            early_clock = self.pending_clock
            early_joints = dict(self.joint_states)
        if early_clock is not None and self.rally.clock_s is None:
            self.rally.clock_update(*early_clock)
        for side, state in early_joints.items():
            if state is not None and self.rally.joint_states[side] is None:
                self.rally.joint_state(side, state)

    def _frame(self, side, camera, image, capture_s):
        data = BytesIO()
        Image.fromarray(image).save(data, format='JPEG', quality=75)
        with self.lock:
            self.images[f'{side}:{camera}'] = data.getvalue()
        if self.rally is not None:
            self.rally.frame(side, camera, image, capture_s)

    def _clock(self, value, paused):
        with self.lock:
            owner = self.rally
            if owner is not None and owner.clock_s is not None and value < owner.clock_s - 0.25:
                self.physics_probe = None
            if owner is None:
                self.pending_clock = (value, paused)
        if owner is not None:
            owner.clock_update(value, paused)

    def _telemetry(self, value):
        with self.lock:
            if self.physics_probe is not None:
                self.physics_probe.observe_telemetry(value)
        if self.rally is not None:
            self.rally.telemetry(value)

    def _contacts(self, rows):
        with self.lock:
            if self.physics_probe is not None:
                self.physics_probe.observe_contacts(rows)
        if self.rally is not None:
            self.rally.contacts(rows)

    def _joint_state(self, side, state):
        with self.lock:
            self.joint_states[side] = state
        if self.rally is not None:
            self.rally.joint_state(side, state)

    def _error(self, error):
        with self.lock:
            self.errors.append(str(error))
            self.errors[:] = self.errors[-32:]

    def launch(self, seed=0):
        if type(seed) is not int or not 0 <= seed <= 1_000_000:
            raise ValueError('seed must be an integer in 0..1000000')
        self.rally.seed = seed
        started = self.rally.start()
        with self.lock:
            self.physics_probe = None
        rng = np.random.default_rng(seed)
        try:
            # One initial feed; native DART owns all subsequent motion and contacts.
            # Release horizontally over the near half, not the former high lob.
            self.transport.publish(
                dict(
                    action='launch',
                    trial=started['generation'],
                    position=[-1.1, float(rng.uniform(-0.15, 0.15)), 1.10],
                    velocity=[2.8, float(rng.uniform(-0.1, 0.1)), 0.0],
                    spin=[0, 0, 0],
                )
            )
        except Exception:
            self.rally.stop('initial_launch_failed')
            raise
        return started

    def reset(self):
        with self.lock:
            self.physics_probe = None
        self.rally.stop('reset')
        self.transport.publish(dict(action='reset'))
        return dict(stage='reset_sent')

    def robot_check(self):
        return self.rally.robot_check()

    def physics_check(self, clearance_m=0.3):
        if (
            isinstance(clearance_m, bool)
            or not isinstance(clearance_m, (int, float))
            or not math.isfinite(clearance_m)
            or not 0.1 <= clearance_m <= 0.6
        ):
            raise ValueError('clearance_m must be 0.1..0.6 meters')
        with self.rally.lifecycle_lock:
            if self.rally.running:
                raise RuntimeError('stop rally before checking ball bounce')
            if self.rally.clock_s is None or self.rally.paused:
                raise RuntimeError('Gazebo clock must be connected and unpaused')
            self.rally.stop('physics_check')
            trial = self.rally.generation
            probe = BallBounceDiagnostic(trial, clearance_m=clearance_m)
            with self.lock:
                self.physics_probe = probe
            try:
                self.transport.publish(
                    dict(
                        action='launch',
                        trial=trial,
                        position=probe.launch_position,
                        velocity=[0.0, 0.0, 0.0],
                        spin=[0.0, 0.0, 0.0],
                        diagnostic=True,
                    )
                )
            except Exception:
                with self.lock:
                    self.physics_probe = None
                raise
            return dict(stage='physics_check_started', trial=trial, clearance_m=clearance_m)

    def status(self):
        result = self.rally.status()
        result['transport_errors'] = list(self.errors)
        with self.lock:
            result['physics_check'] = (
                self.physics_probe.status() if self.physics_probe is not None else None
            )
        return result

    def close(self):
        self.rally.stop('application_closed')
        self.rally.scheduler.close()
        self.transport.close()


def rally_handler(application):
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
                body = files('ping_pong_sim.data').joinpath('web/gazebo_rally.html').read_bytes()
                self._send(200, body, 'text/html; charset=utf-8')
            elif path == '/api/status':
                self._send(
                    200,
                    json.dumps(application.status(), allow_nan=False).encode(),
                    'application/json',
                )
            elif path.startswith('/camera/') and path.endswith('.jpg'):
                key = path.removeprefix('/camera/').removesuffix('.jpg')
                with application.lock:
                    image = application.images.get(key)
                self._send(
                    200 if image else 503,
                    image or b'camera not ready',
                    'image/jpeg' if image else 'text/plain',
                )
            else:
                self._send(404, b'not found', 'text/plain')

        def do_POST(self):
            path = urlparse(self.path).path
            if path not in ('/api/launch', '/api/reset', '/api/robot-check', '/api/physics-check'):
                self._send(404, b'not found', 'text/plain')
                return
            try:
                if self.headers.get('Content-Type', '').split(';')[0] != 'application/json':
                    raise ValueError('application/json required')
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 1024:
                    raise ValueError('JSON request body required (maximum 1024 bytes)')
                request = json.loads(self.rfile.read(size))
                if not isinstance(request, dict):
                    raise ValueError('JSON object required')
                result = (
                    application.launch(request.get('seed', 0))
                    if path == '/api/launch'
                    else application.reset()
                    if path == '/api/reset'
                    else application.physics_check(request.get('clearance_m', 0.3))
                    if path == '/api/physics-check'
                    else application.robot_check()
                )
                self._send(200, json.dumps(result).encode(), 'application/json')
            except (ValueError, RuntimeError) as exc:
                self._send(400, json.dumps(dict(error=str(exc))).encode(), 'application/json')

        def log_message(self, *args):
            pass

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=8081)
    parser.add_argument(
        '--single-return', action='store_true', help='run the legacy one-sided camera return demo'
    )
    parser.add_argument('--duration', type=float, default=30.0)
    parser.add_argument('--command-budget', type=int, default=24)
    args = parser.parse_args()
    if args.single_return:
        from ping_pong_sim.demos.gazebo_return import run_server

        run_server(args.host, args.port)
        return
    application = GazeboRallyApplication(
        duration_s=args.duration, command_budget=args.command_budget
    )
    server = ThreadingHTTPServer((args.host, args.port), rally_handler(application))
    print(f'Gazebo live rally http://{args.host}:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        application.close()


if __name__ == '__main__':
    main()
