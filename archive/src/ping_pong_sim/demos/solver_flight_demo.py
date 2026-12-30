"""Native paired playback of exact saved finite-difference/backprop solutions."""

import argparse
import base64
import io
import json
import os
from http.server import BaseHTTPRequestHandler, HTTPServer
from importlib.resources import files
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

import mujoco
import numpy as np
from PIL import Image
from ping_pong_sim.scenarios.saved_flights import load_pair, DEFAULT_TRACE
from ping_pong_sim.scenarios.flight_targets import make_case
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.planning.inverse_shot import score_state
from ping_pong_sim.simulation.playground_world import World

MODES = ('finite_difference', 'backprop')


def simulate(launch, duration, times, target):
    """Independent world integration; predictor states never enter this world."""
    world = World(seed=0)
    q, v = world.ball_q, world.ball_v
    world.data.qpos[q : q + 3] = launch.position
    world.data.qpos[q + 3 : q + 7] = [1, 0, 0, 0]
    world.data.qvel[v : v + 3] = launch.velocity
    world.data.qvel[v + 3 : v + 6] = launch.spin
    mujoco.mj_forward(world.model, world.data)
    step = float(world.model.opt.timestep)
    frames, contacts = [], {}
    ball_id = world.model.geom('ball_geom').id
    for t in times:
        end = min(float(t), duration)
        while world.data.time < end - 1e-12:
            world.model.opt.timestep = min(step, end - world.data.time)
            world.step()
            for c in world.data.contact:
                pair = (int(c.geom1), int(c.geom2))
                if ball_id in pair:
                    other = pair[1] if pair[0] == ball_id else pair[0]
                    name = mujoco.mj_id2name(world.model, mujoco.mjtObj.mjOBJ_GEOM, other)
                    contacts.setdefault(name, float(world.data.time))
        frames.append(world.data.qpos.copy())
    rotation = np.empty(9)
    mujoco.mju_quat2Mat(rotation, world.data.qpos[q + 3 : q + 7])
    actual = BallState(
        world.data.qpos[q : q + 3],
        world.data.qvel[v : v + 3],
        rotation.reshape(3, 3) @ world.data.qvel[v + 3 : v + 6],
    )
    cost, errors, _ = score_state(actual, duration, target)
    return dict(
        qpos=np.asarray(frames),
        path=np.asarray(frames)[:, q : q + 3],
        contacts=contacts,
        cost=cost,
        errors=errors,
    )


def prepare(trace, seed, index, frame_count=101):
    if (
        type(seed) is not int
        or type(index) is not int
        or seed not in range(20261203, 20261208)
        or not 0 <= index < 200
    ):
        raise ValueError('Use one of the five study seeds and case index 0–199')
    pair = load_pair(trace, seed, index)
    _, target, meta = make_case(seed, index)
    times = np.linspace(0, max(r['duration'] for r in pair.values()), frame_count)
    for row in pair.values():
        launch = BallState.from_vector(np.asarray(row['launch']))
        unique, inverse = np.unique(np.minimum(times, row['duration']), return_inverse=True)
        states = predict_states(launch, unique, dt=0.00025)
        row['predicted'] = np.asarray([s.position for s in states])[inverse]
        row['world'] = simulate(launch, row['duration'], times, target)
    public = dict(
        seed=seed,
        index=index,
        kind=meta['kind'],
        requested_duration=meta['duration'],
        target=target.position.value.tolist(),
        solvers={},
    )
    for mode, row in pair.items():
        public['solvers'][mode] = {
            k: row[k]
            for k in (
                'status',
                'termination',
                'elapsed_ms',
                'evaluations',
                'cost',
                'duration',
                'launch',
                'recovered_cost',
            )
        }
        public['solvers'][mode]['world'] = {
            k: row['world'][k] for k in ('contacts', 'cost', 'errors')
        }
        final = predict_states(
            BallState.from_vector(np.asarray(row['launch'])), [row['duration']], dt=0.00025
        )[0]
        public['solvers'][mode]['predicted_errors'] = score_state(final, row['duration'], target)[1]
    tracks = [np.asarray([public['target']]), np.asarray([[-1.37, -0.76, 0.76], [1.37, 0.76, 1.2]])]
    for row in pair.values():
        tracks.extend((row['predicted'], row['world']['path']))
    points = np.concatenate(tracks)
    return dict(
        pair=pair, times=times, report=public, bounds=(points.min(axis=0), points.max(axis=0))
    )


class NativeRenderer:
    def __init__(self):
        self.world = World(seed=0)
        self.renderer = mujoco.Renderer(self.world.model, width=640, height=480)
        self.camera = mujoco.MjvCamera()
        self.camera.type = mujoco.mjtCamera.mjCAMERA_FREE

    def frame(self, case, mode, i, playback, camera):
        w = self.world
        row = case['pair'][mode]
        if playback == 'world':
            w.data.qpos[:] = row['world']['qpos'][i]
        else:
            # Render-only visualization: no dynamics step or execution feedback.
            w.data.qpos[w.ball_q : w.ball_q + 3] = row['predicted'][i]
            w.data.qpos[w.ball_q + 3 : w.ball_q + 7] = [1, 0, 0, 0]
        mujoco.mj_forward(w.model, w.data)
        low, high = case['bounds']
        self.camera.lookat[:] = (low + high) / 2
        self.camera.distance = max(3.8, float(np.max(high - low)) * 1.65)
        self.camera.azimuth = {'oblique': 120, 'side': 90, 'top': 0}[camera]
        self.camera.elevation = -89 if camera == 'top' else -23
        self.renderer.update_scene(w.data, camera=self.camera)
        segments = []
        for path, color in [
            (row['predicted'], (0.1, 1, 0.3, 1)),
            (row['world']['path'], (1, 0.4, 0.05, 1)),
        ]:
            segments.extend((a, b, color) for a, b in zip(path[:-1], path[1:]))
        p = np.asarray(case['report']['target'])
        segments.extend((p - a, p + a, (1, 1, 0.1, 1)) for a in np.eye(3) * 0.07)
        for a, b, color in segments:
            if np.linalg.norm(b - a) < 1e-10:
                continue
            scene = self.renderer.scene
            g = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(
                g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), color
            )
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.005, a, b)
            scene.ngeom += 1
        return self.renderer.render()

    def bundle(self, case, playback, camera):
        frames = []
        for i in range(len(case['times'])):
            image = np.concatenate(
                [self.frame(case, m, i, playback, camera) for m in MODES], axis=1
            )
            out = io.BytesIO()
            Image.fromarray(image).save(out, format='JPEG', quality=80)
            frames.append('data:image/jpeg;base64,' + base64.b64encode(out.getvalue()).decode())
        return dict(times=case['times'].tolist(), frames=frames, width=1280, height=480)

    def close(self):
        self.renderer.close()


class Server:
    def __init__(self, host, port, trace, seed=20261203, index=0):
        self.case = prepare(trace, seed, index)
        self.cache = {}
        self.renderer = None
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def send(self, data, status=200, ctype='application/json'):
                body = (
                    data if isinstance(data, bytes) else json.dumps(data, allow_nan=False).encode()
                )
                self.send_response(status)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_GET(self):
                path = urlsplit(self.path)
                if path.path == '/':
                    return self.send(
                        files('ping_pong_sim.data').joinpath('web/solver_flight.html').read_bytes(),
                        ctype='text/html',
                    )
                if path.path == '/state':
                    return self.send(outer.case['report'])
                if path.path == '/clip':
                    query = parse_qs(path.query)
                    playback = query.get('playback', ['predicted'])[0]
                    camera = query.get('camera', ['oblique'])[0]
                    if playback not in ('predicted', 'world') or camera not in (
                        'oblique',
                        'side',
                        'top',
                    ):
                        return self.send(dict(error='Invalid playback/camera'), 400)
                    key = (playback, camera)
                    if key not in outer.cache:
                        outer.cache[key] = outer.renderer.bundle(outer.case, *key)
                    return self.send(outer.cache[key])
                self.send_error(404)

            def do_POST(self):
                if self.path != '/case':
                    return self.send(dict(error='Unknown route'), 404)
                try:
                    length = int(self.headers.get('Content-Length', 0))
                    if not 0 < length <= 1024:
                        raise ValueError('Invalid request size')
                    data = json.loads(self.rfile.read(length))
                    if not isinstance(data, dict):
                        raise ValueError('Expected object')
                    updated = prepare(trace, data.get('seed'), data.get('index'))
                    outer.case = updated
                    outer.cache.clear()
                    self.send(updated['report'])
                except (ValueError, TypeError) as error:
                    self.send(dict(error=str(error)), 400)

        self.http = HTTPServer((host, port), Handler)

    def serve(self):
        self.renderer = NativeRenderer()
        try:
            self.http.serve_forever()
        finally:
            self.renderer.close()
            self.http.server_close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=int(os.environ.get('PORT', '8770')))
    parser.add_argument('--trace', type=Path, default=DEFAULT_TRACE)
    parser.add_argument('--seed', type=int, default=20261203)
    parser.add_argument('--index', type=int, default=0)
    args = parser.parse_args()
    Server(args.host, args.port, args.trace, args.seed, args.index).serve()


if __name__ == '__main__':
    main()
