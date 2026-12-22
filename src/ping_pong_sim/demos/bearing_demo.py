"""Native MuJoCo free-flight versus bearing-only reconstruction, browser replay."""

import argparse
import io
import json
import os
from threading import RLock
from urllib.parse import parse_qs, urlsplit
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from time import perf_counter
import mujoco
import numpy as np
from PIL import Image
from ..bearing_aero import estimate
from ..ball_physics import Aerodynamics, MASS, INERTIA, RADIUS

XML = f"""<mujoco><option timestep="0.0001" gravity="0 0 -9.81" integrator="implicitfast"/>
<visual><global offwidth="960" offheight="640"/><headlight ambient=".5 .5 .5" diffuse=".7 .7 .7"/></visual>
<asset><texture name="grid" type="2d" builtin="checker" width="128" height="128" rgb1=".12 .16 .20" rgb2=".18 .22 .26"/><material name="grid" texture="grid" texrepeat="10 10"/></asset>
<worldbody><light pos="0 0 6"/><geom type="plane" pos="0 0 -2" size="10 10 .01" material="grid" contype="0" conaffinity="0"/>
<body name="ball" pos="4 1 3"><freejoint/><inertial pos="0 0 0" mass="{MASS}" diaginertia="{INERTIA} {INERTIA} {INERTIA}"/><geom name="ball" type="sphere" size="{RADIUS}" rgba="1 .4 .05 1"/></body>
</worldbody></mujoco>"""


def make_case(noise=0.0, count=16, seed=7, random_flight=False):
    if not np.isfinite(noise) or noise < 0 or count < 4 or count > 25:
        raise ValueError('noise must be nonnegative; observation count 4..25')
    model = mujoco.MjModel.from_xml_string(XML)
    data = mujoco.MjData(model)
    flight_rng = np.random.default_rng(seed)
    if random_flight:
        data.qpos[:3] = [
            flight_rng.uniform(2, 9),
            flight_rng.uniform(-3, 3),
            flight_rng.uniform(1, 5),
        ]
        data.qvel[:3] = [
            flight_rng.uniform(-7, 2),
            flight_rng.uniform(-3, 3),
            flight_rng.uniform(-1, 6),
        ]
    else:
        data.qvel[:3] = [-3.0, -0.4, 1.0]
    data.qvel[3:6] = flight_rng.uniform(-180, 180, 3) if random_flight else [60.0, -90.0, 30.0]
    initial_position = data.qpos[:3].copy()
    initial_velocity = data.qvel[:3].copy()
    initial_spin = data.qvel[3:6].copy()
    aero = Aerodynamics()
    ball = model.body('ball').id
    world_velocity = np.zeros(6)
    mujoco.mj_forward(model, data)
    times = np.arange(31) / 30
    states = []
    spins = []
    observer = np.array([0.0, 0.0, 2.0])
    for t in times:
        while data.time < t - 1e-12:
            model.opt.timestep = min(0.0001, t - data.time)
            # Independent MuJoCo integration, same established wrench law. No
            # predictor rollout/state substitution is used to move the world.
            mujoco.mj_step1(model, data)
            mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, ball, world_velocity, 0)
            force, torque = aero.wrench(world_velocity[3:], world_velocity[:3])
            data.xfrc_applied[ball, :3] = force
            data.xfrc_applied[ball, 3:] = torque
            mujoco.mj_step2(model, data)
        mujoco.mj_forward(model, data)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, ball, world_velocity, 0)
        states.append(data.qpos[:3].copy())
        spins.append(world_velocity[:3].copy())
    states = np.array(states)
    # Sensor adapter sees world truth, estimator API sees ONLY bearings/time.
    relative = states[:count] - observer
    unit = relative / np.linalg.norm(relative, axis=1)[:, None]
    # Separate streams avoid correlating launch parameters with sensor noise.
    rng = np.random.default_rng([seed, 1] if random_flight else seed)
    perturb = rng.normal(0, noise, unit.shape)
    measured = unit + perturb - (perturb * unit).sum(axis=1)[:, None] * unit
    measured /= np.linalg.norm(measured, axis=1)[:, None]
    observations = np.column_stack(
        (
            np.arccos(np.clip(-measured[:, 2], -1, 1)),
            np.arctan2(measured[:, 1], measured[:, 0]),
            times[:count],
        )
    )
    start = perf_counter()
    failure = None
    try:
        fit = estimate(observations, angular_sigma_rad=max(noise, 1e-6))
        elapsed = (perf_counter() - start) * 1000
        predicted = observer + fit.predict(times)
        if not np.isfinite(predicted).all():
            raise ValueError('nonfinite predicted trajectory')
    except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
        fit = None
        failure = str(exc)
        predicted = None
        elapsed = (perf_counter() - start) * 1000
    error = None if predicted is None else np.linalg.norm(predicted - states, axis=1)
    report = dict(
        scope='Existing Aerodynamics drag/Magnus/spin decay; independent MuJoCo integration; no table or collisions.',
        flight_model='forward_flight.predict_states + Aerodynamics()',
        world_model='MuJoCo implicitfast + Aerodynamics.wrench, dt <= 0.0001 s',
        noise_rad=noise,
        observations=count,
        observed_until_s=float(times[count - 1]),
        seed=seed,
        random_flight=random_flight,
        initial_position=initial_position.tolist(),
        initial_velocity=initial_velocity.tolist(),
        initial_spin=initial_spin.tolist(),
        truth_spins=np.array(spins).tolist(),
        estimated_initial_spin=None if fit is None else fit.spin.tolist(),
        spin_error_rad_s=None if fit is None else float(np.linalg.norm(fit.spin - initial_spin)),
        condition=None if fit is None or not np.isfinite(fit.condition) else float(fit.condition),
        rank=None if fit is None else fit.rank,
        state_std=None if fit is None or fit.state_std is None else fit.state_std.tolist(),
        failure=failure,
        status='failed' if fit is None else fit.status,
        fit_ms=elapsed,
        angular_rms_rad=None if fit is None else fit.angular_rms_rad,
        future_200ms_error_m=None if error is None else float(error[count - 1 + 6]),
        final_error_m=None if error is None else float(error[-1]),
        times=times.tolist(),
        errors_m=None if error is None else error.tolist(),
        measurements=observations.tolist(),
        truth=states.tolist(),
        predicted=None if predicted is None else predicted.tolist(),
        estimator_input='measurements only; fixed established aerodynamics, gravity and noise sigma',
    )
    return model, data, states, predicted, observer, report


def render_case(case):
    model, data, states, predicted, observer, report = case
    renderer = mujoco.Renderer(model, width=960, height=640)
    buffers = {}
    try:
        for view, azimuth, elevation in [('overview', 110, -23), ('side', 90, -8)]:
            cam = mujoco.MjvCamera()
            mujoco.mjv_defaultCamera(cam)
            # Frame the true flight, not potentially unbounded failed estimates.
            center = (states.min(axis=0) + states.max(axis=0)) / 2
            cam.lookat[:] = center
            cam.distance = max(7.0, 2 * np.linalg.norm(states.max(axis=0) - states.min(axis=0)))
            cam.azimuth = azimuth
            cam.elevation = elevation
            frames = []
            for frame, position in enumerate(states):
                data.qpos[:3] = position
                mujoco.mj_forward(model, data)
                renderer.update_scene(data, camera=cam)
                scene = renderer.scene

                def geom(kind, size, pos, color):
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

                def path(points, color, radius):
                    for a, b in zip(points[:-1], points[1:]):
                        g = geom(mujoco.mjtGeom.mjGEOM_CAPSULE, [radius] * 3, [0, 0, 0], color)
                        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, radius, a, b)

                # Truth is render/evaluation instrumentation, never estimator input.
                path(states, [1, 0.35, 0.04, 1], 0.009)
                n = report['observations']
                if predicted is not None:
                    path(predicted[:n], [1, 0.95, 0.1, 1], 0.005)
                    path(predicted[n - 1 :], [0.1, 0.85, 1, 1], 0.006)
                    geom(
                        mujoco.mjtGeom.mjGEOM_SPHERE,
                        [0.055] * 3,
                        predicted[frame],
                        [0.1, 0.85, 1, 0.65],
                    )
                geom(mujoco.mjtGeom.mjGEOM_BOX, [0.07] * 3, observer, [0.95, 0.95, 0.95, 1])
                # Actual supplied bearing directions, shown over observation interval.
                for theta, phi, t in report['measurements']:
                    if t > report['times'][frame] + 1e-9:
                        break
                    u = np.array(
                        [np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), -np.cos(theta)]
                    )
                    g = geom(
                        mujoco.mjtGeom.mjGEOM_CAPSULE, [0.001] * 3, [0, 0, 0], [0.5, 0.5, 0.6, 1]
                    )
                    mujoco.mjv_connector(
                        g, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.001, observer, observer + 6 * u
                    )
                encoded = io.BytesIO()
                Image.fromarray(renderer.render()).save(encoded, format='PNG')
                frames.append(encoded.getvalue())
            buffers[view] = frames
    finally:
        renderer.close()
    return buffers


def make_batch(noise=0.001, count=16, seed=7, size=20):
    if not 1 <= size <= 200 or seed < 0 or noise > 0.1:
        raise ValueError('batch size 1..200, seed >= 0, noise <= 0.1 rad')
    cases = [make_case(noise, count, seed + i, random_flight=True) for i in range(size)]
    reports = [case[-1] for case in cases]
    errors = [r['future_200ms_error_m'] for r in reports if r['future_200ms_error_m'] is not None]
    fit_times = [r['fit_ms'] for r in reports]
    spin_errors = [r['spin_error_rad_s'] for r in reports if r['spin_error_rad_s'] is not None]
    summary = dict(
        total=size,
        returned=len(errors),
        failed=size - len(errors),
        median_fit_ms=float(np.median(fit_times)),
        p95_fit_ms=float(np.percentile(fit_times, 95)),
        max_fit_ms=float(max(fit_times)),
        median_spin_error_rad_s=None if not spin_errors else float(np.median(spin_errors)),
        warnings=sum(r['status'] not in ('ok', 'failed') for r in reports),
        within_10cm=sum(e <= 0.1 for e in errors),
        median_m=None if not errors else float(np.median(errors)),
        p95_m=None if not errors else float(np.percentile(errors, 95)),
        max_m=None if not errors else float(max(errors)),
    )
    return cases, dict(summary=summary, cases=reports)


def handler(cases, batch):
    # Serialize rendering and updates; retain only the selected case's PNGs.
    lock = RLock()
    cache = {}
    version = 0

    class Handler(BaseHTTPRequestHandler):
        def send_content(self, content, mime):
            self.send_response(200)
            self.send_header('Content-Type', mime)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(content)))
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
                    raise ValueError('invalid request size')
                args = json.loads(self.rfile.read(length))
                with lock:
                    new_cases, new_batch = make_batch(
                        float(args['noise']),
                        int(args['observations']),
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
            url = urlsplit(self.path)
            path = url.path
            query = parse_qs(url.query)
            try:
                with lock:
                    if 'version' in query and int(query['version'][0]) != version:
                        self.send_error(409, 'Batch replaced; reload')
                        return
                    index = int(query.get('case', ['0'])[0])
                    if not 0 <= index < len(cases):
                        raise ValueError('invalid case')
                    if path == '/':
                        content = (
                            files('ping_pong_sim.data').joinpath('bearing_demo.html').read_bytes()
                        )
                        mime = 'text/html'
                    elif path == '/batch':
                        content = json.dumps(dict(batch, version=version), allow_nan=False).encode()
                        mime = 'application/json'
                    elif path == '/state':
                        content = json.dumps(cases[index][-1], allow_nan=False).encode()
                        mime = 'application/json'
                    elif path.startswith('/frame/'):
                        _, _, view, frame = path.split('/')
                        frame = int(frame)
                        if view not in ('overview', 'side') or not 0 <= frame < 31:
                            raise ValueError('invalid frame')
                        if index not in cache:
                            cache.clear()
                            cache[index] = render_case(cases[index])
                        content = cache[index][view][frame]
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
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=int(os.getenv('PORT', '8080')))
    parser.add_argument('--noise', type=float, default=float(os.getenv('BEARING_NOISE', '0')))
    parser.add_argument(
        '--observations', type=int, default=int(os.getenv('BEARING_OBSERVATIONS', '16'))
    )
    parser.add_argument('--seed', type=int, default=7)
    parser.add_argument('--cases', type=int, default=20)
    args = parser.parse_args()
    cases, batch = make_batch(args.noise, args.observations, args.seed, args.cases)
    print(json.dumps(batch['summary']), flush=True)
    print(f'Ready: http://{args.host}:{args.port}', flush=True)
    ThreadingHTTPServer((args.host, args.port), handler(cases, batch)).serve_forever()


if __name__ == '__main__':
    main()
