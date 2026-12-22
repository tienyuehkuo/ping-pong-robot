"""Local Docker-friendly paired bearing estimator bench; native MuJoCo replay."""

import argparse
import io
import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from threading import RLock
from time import perf_counter
from urllib.parse import parse_qs, urlsplit
import mujoco
import numpy as np
from PIL import Image
from .bearing_demo import XML
from ..ball_physics import Aerodynamics
from ..bearing_aero import estimate as mono_estimate
from ..multiview_bearing import Observer, estimate as multi_estimate
from ..experiments.multiview_comparison import launch

FRAMES = 31
METHODS = ('mono', 'two')


def validate(noise, window, baseline, seed, size):
    if not all(math.isfinite(x) for x in (noise, window, baseline)):
        raise ValueError('settings must be finite')
    if not 0 <= noise <= 0.01 or window not in (0.1, 0.2, 0.3, 0.5) or not 0.05 <= baseline <= 1.5:
        raise ValueError('noise 0..0.01 rad, window 0.1/0.2/0.3/0.5 s, baseline 0.05..1.5 m')
    if not 0 <= seed <= 2147480000 or not 1 <= size <= 30:
        raise ValueError('seed 0..2147480000 and cases 1..30 required')


def world_samples(state, times):
    """Actually step a free MuJoCo sphere; no predictor state substitution."""
    model = mujoco.MjModel.from_xml_string(XML)
    data = mujoco.MjData(model)
    data.qpos[:3] = state.position
    data.qvel[:3] = state.velocity
    data.qvel[3:6] = state.spin  # identity initial orientation
    aero = Aerodynamics()
    ball = model.body('ball').id
    velocity = np.zeros(6)
    positions, spins = [], []
    mujoco.mj_forward(model, data)
    for t in times:
        while data.time < t - 1e-12:
            model.opt.timestep = min(0.0001, t - data.time)
            mujoco.mj_step1(model, data)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, ball, velocity, 0)
            force, torque = aero.wrench(velocity[3:], velocity[:3])
            data.xfrc_applied[ball, :3] = force
            data.xfrc_applied[ball, 3:] = torque
            mujoco.mj_step2(model, data)
        mujoco.mj_forward(model, data)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, ball, velocity, 0)
        positions.append(data.qpos[:3].copy())
        spins.append(velocity[:3].copy())
    return model, data, np.asarray(positions), np.asarray(spins)


def make_case(noise=0.001, window=0.2, baseline=1.2, seed=20261231, index=0):
    validate(noise, window, baseline, seed, 1)
    state = launch(seed, index)
    cameras = [
        Observer([1.7, -baseline / 2, 0.65]),
        Observer([1.7, baseline / 2, 0.65], clock_offset_s=0.023),
    ]
    capture_times = []
    for i, phase in enumerate((0.0, 0.007)):
        rng = np.random.default_rng([seed, index, i + 100])
        t = np.arange(phase, window + 1e-10, 1 / 30)
        t += rng.uniform(-0.0005, 0.0005, len(t))
        t = t[(t >= 0.0) & (t <= window)]
        capture_times.append(t[rng.random(len(t)) >= 0.1])
    replay_times = np.linspace(0.0, window + 0.2, FRAMES)
    times = np.unique(np.concatenate([replay_times] + capture_times))
    model, data, positions, spins = world_samples(state, times)
    truth = positions[np.searchsorted(times, replay_times)]
    streams = []
    for i, (camera, t) in enumerate(zip(cameras, capture_times)):
        p = positions[np.searchsorted(times, t)].reshape(-1, 3)
        u = p - camera.position
        u /= np.linalg.norm(u, axis=1)[:, None]
        rng = np.random.default_rng([seed, index, i + 200])
        z = rng.normal(size=u.shape)
        z -= np.sum(z * u, axis=1)[:, None] * u
        y = u + noise * z
        y /= np.linalg.norm(y, axis=1)[:, None]
        streams.append(
            np.column_stack(
                (
                    np.arccos(np.clip(-y[:, 2], -1, 1)),
                    np.arctan2(y[:, 1], y[:, 0]),
                    t - camera.clock_offset_s,
                )
            )
        )
    result = {}
    # Rotate order so one method is not always measured first.
    for name in METHODS if index % 2 == 0 else METHODS[::-1]:
        start = perf_counter()
        fit_ms = None
        try:
            if name == 'mono':
                fit = mono_estimate(
                    streams[0],
                    jacobian='sensitivity',
                    integration='adaptive',
                    cache_trajectory=True,
                    integration_rtol=1e-5,
                    integration_atol=1e-7,
                    spin_sigma_rad_s=100.0,
                    angular_sigma_rad=max(noise, 1e-6),
                    dt=0.001,
                )
                shift = cameras[0].position
            else:
                fit = multi_estimate(
                    streams, cameras, spin_sigma_rad_s=100.0, angular_sigma_rad=max(noise, 1e-6)
                )
                shift = np.zeros(3)
            fit_ms = (perf_counter() - start) * 1000
            valid = replay_times >= fit.epoch
            pred = np.full(truth.shape, np.nan)
            pred[valid] = fit.predict(replay_times[valid]) + shift
            if not np.isfinite(pred[valid]).all():
                raise ValueError('nonfinite forecast')
            actual_spin = spins[np.searchsorted(times, fit.epoch)]
            result[name] = dict(
                status=fit.status,
                failure=None,
                fit_ms=fit_ms,
                epoch=fit.epoch,
                rank=fit.rank,
                estimated_spin=fit.spin.tolist(),
                spin_error_rad_s=float(np.linalg.norm(fit.spin - actual_spin)),
                future_error_m=float(np.linalg.norm(pred[-1] - truth[-1])),
                predicted=[p.tolist() if np.isfinite(p).all() else None for p in pred],
            )
        except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
            result[name] = dict(
                status='failed',
                failure=str(exc),
                fit_ms=fit_ms if fit_ms is not None else (perf_counter() - start) * 1000,
                future_error_m=None,
                spin_error_rad_s=None,
                predicted=None,
            )
    report = dict(
        seed=seed,
        case=index,
        noise_rad=noise,
        window_s=window,
        baseline_m=baseline,
        rates_hz=[30, 30],
        phase_s=[0.0, 0.007],
        jitter_s=0.0005,
        drop_probability=0.1,
        target_s=window + 0.2,
        observers=[
            dict(
                position=c.position.tolist(),
                rotation_to_world=c.rotation_to_world.tolist(),
                clock_offset_s=c.clock_offset_s,
            )
            for c in cameras
        ],
        measurements=[s.tolist() for s in streams],
        counts=list(map(len, streams)),
        times=replay_times.tolist(),
        truth=truth.tolist(),
        methods=result,
        initial_truth=state.to_vector().tolist(),
        scope='Independent stepped MuJoCo free flight with drag, Magnus lift and spin decay. Synthetic rays, not images/detection. Truth is display/scoring only, not estimator input. Batch fit then replay, not online control.',
    )
    return model, data, report


def make_batch(noise=0.001, window=0.2, baseline=1.2, seed=20261231, size=3):
    validate(noise, window, baseline, seed, size)
    cases = [make_case(noise, window, baseline, seed, i) for i in range(size)]
    summary = {}
    for name in METHODS:
        values = [c[-1]['methods'][name] for c in cases]
        returned = [v for v in values if v['future_error_m'] is not None]
        errors = [v['future_error_m'] for v in returned]
        summary[name] = dict(
            requested=size,
            returned=len(returned),
            failed=size - len(returned),
            within_10cm=sum(e <= 0.1 for e in errors),
            median_error_m=float(np.median(errors)) if errors else None,
            p95_error_m=float(np.quantile(errors, 0.95)) if errors else None,
            median_fit_ms=float(np.median([v['fit_ms'] for v in returned])) if returned else None,
            p95_fit_ms=float(np.quantile([v['fit_ms'] for v in returned], 0.95))
            if returned
            else None,
            max_fit_ms=float(max(v['fit_ms'] for v in values)),
        )
    return cases, dict(
        settings=dict(noise=noise, window=window, baseline=baseline, seed=seed, size=size),
        summary=summary,
        cases=[c[-1] for c in cases],
    )


def render_case(case, view='overview'):
    model, data, report = case
    renderer = mujoco.Renderer(model, width=640, height=420)
    buffers = {name: [] for name in METHODS}
    truth = np.array(report['truth'])
    points = np.vstack((truth, [c['position'] for c in report['observers']]))
    camera = mujoco.MjvCamera()
    mujoco.mjv_defaultCamera(camera)
    camera.lookat[:] = (points.min(axis=0) + points.max(axis=0)) / 2
    camera.distance = max(4.0, 1.8 * np.linalg.norm(points.max(axis=0) - points.min(axis=0)))
    camera.azimuth = 115 if view == 'overview' else 90
    camera.elevation = -24 if view == 'overview' else -8
    try:
        for frame, position in enumerate(truth):
            data.qpos[:3] = position
            mujoco.mj_forward(model, data)
            for name in METHODS:
                renderer.update_scene(data, camera=camera)
                scene = renderer.scene

                def geom(kind, size, pos, color):
                    if scene.ngeom >= scene.maxgeom:
                        raise RuntimeError('scene marker capacity exceeded')
                    g = scene.geoms[scene.ngeom]
                    mujoco.mjv_initGeom(
                        g,
                        kind,
                        np.array(size),
                        np.array(pos),
                        np.eye(3).ravel(),
                        np.array(color, dtype=np.float32),
                    )
                    g.category = mujoco.mjtCatBit.mjCAT_DECOR
                    scene.ngeom += 1
                    return g

                def path(ps, color, radius):
                    for a, b in zip(ps[:-1], ps[1:]):
                        if a is not None and b is not None:
                            g = geom(mujoco.mjtGeom.mjGEOM_CAPSULE, [radius] * 3, [0, 0, 0], color)
                            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, radius, a, b)

                path(report['truth'], [1.0, 0.35, 0.04, 1.0], 0.009)
                predicted = report['methods'][name]['predicted']
                if predicted is not None:
                    path(predicted, [0.1, 0.85, 1.0, 1.0], 0.006)
                    if predicted[frame] is not None:
                        geom(
                            mujoco.mjtGeom.mjGEOM_SPHERE,
                            [0.045] * 3,
                            predicted[frame],
                            [0.1, 0.85, 1.0, 0.65],
                        )
                for i, c in enumerate(report['observers']):
                    origin = np.array(c['position'])
                    color = [0.3, 0.55, 1.0, 1.0] if i == 0 else [0.3, 1.0, 0.55, 1.0]
                    geom(mujoco.mjtGeom.mjGEOM_BOX, [0.045] * 3, origin, color)
                    if name == 'mono' and i == 1:
                        continue
                    for theta, phi, t in report['measurements'][i]:
                        if t + c['clock_offset_s'] > report['times'][frame] + 1e-10:
                            continue
                        u = np.array(
                            [
                                np.sin(theta) * np.cos(phi),
                                np.sin(theta) * np.sin(phi),
                                -np.cos(theta),
                            ]
                        )
                        g = geom(
                            mujoco.mjtGeom.mjGEOM_CAPSULE, [0.001] * 3, [0, 0, 0], [*color[:3], 0.4]
                        )
                        mujoco.mjv_connector(
                            g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.001, origin, origin + 3.5 * u
                        )
                b = io.BytesIO()
                Image.fromarray(renderer.render()).save(b, format='PNG')
                buffers[name].append(b.getvalue())
    finally:
        renderer.close()
    return buffers


def handler(cases, batch):
    lock, cache, version = RLock(), {}, 0

    class Handler(BaseHTTPRequestHandler):
        def send_content(self, content, mime):
            self.send_response(200)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(content)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(content)

        def do_POST(self):
            nonlocal cases, batch, version
            if self.path != '/generate':
                self.send_error(404)
                return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 4096:
                    raise ValueError('request size')
                args = json.loads(self.rfile.read(length))
                with lock:
                    new_cases, new_batch = make_batch(
                        float(args['noise']),
                        float(args['window']),
                        float(args['baseline']),
                        int(args['seed']),
                        int(args['size']),
                    )
                    cases, batch = new_cases, new_batch
                    version += 1
                    cache.clear()
                    content = json.dumps(dict(batch, version=version), allow_nan=False).encode()
                self.send_content(content, 'application/json')
            except (ValueError, KeyError, TypeError) as exc:
                self.send_error(400, str(exc))

        def do_GET(self):
            if self.path == '/health':
                self.send_content(b'ok', 'text/plain')
                return
            url = urlsplit(self.path)
            q = parse_qs(url.query)
            try:
                with lock:
                    if 'version' in q and int(q['version'][0]) != version:
                        self.send_error(409, 'Batch replaced; reload')
                        return
                    index = int(q.get('case', ['0'])[0])
                    if not 0 <= index < len(cases):
                        raise ValueError('case index')
                    if url.path == '/':
                        content = (
                            files('ping_pong_sim.data').joinpath('multiview_demo.html').read_bytes()
                        )
                        mime = 'text/html; charset=utf-8'
                    elif url.path == '/batch':
                        content = json.dumps(dict(batch, version=version), allow_nan=False).encode()
                        mime = 'application/json'
                    elif url.path.startswith('/frame/'):
                        _, _, method, view, frame = url.path.split('/')
                        frame = int(frame)
                        if (
                            method not in METHODS
                            or view not in ('overview', 'side')
                            or not 0 <= frame < FRAMES
                        ):
                            raise ValueError('frame')
                        key = (index, view)
                        if key not in cache:
                            cache.clear()
                            cache[key] = render_case(cases[index], view)
                        content = cache[key][method][frame]
                        mime = 'image/png'
                    else:
                        self.send_error(404)
                        return
                self.send_content(content, mime)
            except (ValueError, KeyError, IndexError):
                self.send_error(404)

        def log_message(self, *args):
            pass

    return Handler


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--port', type=int, default=8080)
    p.add_argument('--cases', type=int, default=3)
    a = p.parse_args()
    cases, batch = make_batch(size=a.cases)
    print(
        'Ready: http://%s:%s (native frame rendering happens on first selection)'
        % (a.host, a.port),
        flush=True,
    )
    ThreadingHTTPServer((a.host, a.port), handler(cases, batch)).serve_forever()


if __name__ == '__main__':
    main()
