"""Interactive, synchronized contact prediction versus recorded MuJoCo dynamics.

Both panes use native MuJoCo rendering of recorded states. The simulated
trajectory is independently stepped and never overwritten with predictor states.
"""

from ping_pong_sim.simulation.contact_material import DAMPING, REFERENCE_E, STIFFNESS

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from urllib.parse import parse_qs, urlsplit
from concurrent.futures import ProcessPoolExecutor, TimeoutError as FutureTimeout
from functools import lru_cache
import multiprocessing
import argparse
import json
import math
import threading
import time

import numpy as np

from ping_pong_sim.physics.ball_physics import MASS, INERTIA, RADIUS, TIMESTEP, CONTACT_SOLIMP
from ping_pong_sim.demos.contact_demo import sample_cases
from ping_pong_sim.physics.surface_contact import ContactLaw, SurfaceContact, predict_contact

ALLOWED_TIMESTEPS = (TIMESTEP, TIMESTEP / 2)
LEAD_TIME = 0.1
DURATION = 0.26
FLIGHT_SAMPLE = 0.004


def _validate(seed, friction, dt):
    if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed <= 2147483647:
        raise ValueError('seed must be an integer in [0,2147483647]')
    if not math.isfinite(friction) or not 0 <= friction <= 1:
        raise ValueError('friction must be finite and in [0,1]')
    if dt not in ALLOWED_TIMESTEPS:
        raise ValueError('dt must be 0.000015625 or 0.0000078125 seconds')


def _quaternion_product(a, b):
    return np.r_[
        a[0] * b[0] - np.dot(a[1:], b[1:]), a[0] * b[1:] + b[0] * a[1:] + np.cross(a[1:], b[1:])
    ]


def _advance_quaternion(q, world_spin, duration):
    speed = float(np.linalg.norm(world_spin))
    if speed == 0:
        return np.array(q, copy=True)
    half = speed * duration / 2
    rotation = np.r_[math.cos(half), math.sin(half) * world_spin / speed]
    result = _quaternion_product(rotation, q)
    return result / np.linalg.norm(result)


def build_clip(seed=7, friction=0.3, dt=TIMESTEP):
    """One independent sphere-plane simulation; 100 ms approach + 160 ms rebound.

    Gravity/aerodynamics disabled to isolate contact-response differences.
    Reference restitution comes from a spring/damper approximation, NOT fitted
    from this shot's observed rebound. Both pre-impact state and world-frame spin
    are measured at contact onset before that step applies contact impulses.
    """
    _validate(seed, friction, dt)
    import mujoco

    started = time.monotonic()
    case = sample_cases(seed, 1)[0]
    incoming_v, incoming_w = case.velocity, case.spin
    lead = LEAD_TIME
    position = np.array([0.0, 0.0, RADIUS]) - incoming_v * lead
    xml = f'''<mujoco>
      <option timestep="{dt}" gravity="0 0 0" integrator="implicitfast" cone="elliptic"/>
      <worldbody>
        <geom name="surface" type="plane" size="2 2 .1"/>
        <body name="ball"><freejoint/>
          <inertial pos="0 0 0" mass="{MASS}" diaginertia="{INERTIA} {INERTIA} {INERTIA}"/>
          <geom name="sphere" type="sphere" size="{RADIUS}"/>
        </body>
      </worldbody>
      <contact><pair geom1="surface" geom2="sphere" condim="{1 if friction == 0 else 3}"
        friction="{friction} {friction} 0 0 0" solref="{-STIFFNESS} {-DAMPING}"
        solimp="{CONTACT_SOLIMP}"/></contact>
    </mujoco>'''
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    body = model.body('ball').id
    data.qpos[:3] = position
    data.qpos[3:7] = [1, 0, 0, 0]
    data.qvel[:3] = incoming_v
    data.qvel[3:6] = incoming_w  # identity initial orientation: body == world
    mujoco.mj_forward(model, data)
    initial_position = position.copy()
    initial_quaternion = data.qpos[3:7].copy()
    records = []
    impact = separation = None
    max_penetration = 0.0
    next_sample = 0.0
    contact_count = 0
    applied_contact_steps = 0
    previous_touching = False

    def snapshot():
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, body, velocity, 0)
        return dict(
            position=data.qpos[:3].copy(),
            velocity=velocity[3:].copy(),
            spin=velocity[:3].copy(),
            quaternion=data.qpos[3:7].copy(),
        )

    def save(state, touching):
        record = dict(time=float(data.time), simulation=state, touching=bool(touching))
        if records and abs(records[-1]['time'] - record['time']) < 1e-12:
            records[-1] = record
        else:
            records.append(record)

    # All contact steps are retained; 4 ms flight samples preserve straight paths.
    while data.time < DURATION - dt / 2:
        touching = data.ncon > 0
        state = None
        if touching and impact is None:
            state = snapshot()
            # mj_forward updates collision/velocity observations but does not
            # integrate qvel. No active-contact step has run at this onset.
            if applied_contact_steps != 0 or not (
                np.allclose(state['velocity'], incoming_v, rtol=0, atol=1e-8)
                and np.allclose(state['spin'], incoming_w, rtol=0, atol=1e-8)
            ):
                raise RuntimeError('Could not verify unmodified pre-impulse onset state')
            impact = dict(time=float(data.time), state=state)
        if touching and not previous_touching:
            contact_count += 1
        if impact is not None and not touching and separation is None:
            state = snapshot()
            if state['velocity'][2] > 0:
                separation = dict(time=float(data.time), state=state)
        if touching or touching != previous_touching or data.time >= next_sample - 1e-12:
            save(state if state is not None else snapshot(), touching)
            next_sample = max(
                next_sample, math.floor((data.time + 1e-10) / FLIGHT_SAMPLE + 1) * FLIGHT_SAMPLE
            )
        max_penetration = max(max_penetration, RADIUS - float(data.qpos[2]))
        previous_touching = touching
        old_time = data.time
        if touching:
            applied_contact_steps += 1
        mujoco.mj_step(model, data)
        if data.time <= old_time:
            raise RuntimeError('MuJoCo reset/time regression invalidated this clip')
        # Coherent contacts, xmat and object velocities for this actual state.
        mujoco.mj_forward(model, data)
    save(snapshot(), data.ncon > 0)
    if any(w.number for w in data.warning):
        raise RuntimeError('MuJoCo warning invalidated this clip')
    if impact is None or separation is None or contact_count != 1:
        raise RuntimeError('Expected one observed contact followed by separation')

    # Compute the comparison prediction after recording; it cannot affect the world.
    hit = impact['state']
    prediction = predict_contact(
        hit['velocity'], hit['spin'], SurfaceContact(), ContactLaw(REFERENCE_E, friction)
    )
    for record in records:
        elapsed = record['time']
        if elapsed < impact['time']:
            p = initial_position + incoming_v * elapsed
            v, w = incoming_v, incoming_w
            q = _advance_quaternion(initial_quaternion, w, elapsed)
        else:
            duration = elapsed - impact['time']
            p = hit['position'] + prediction.velocity * duration
            v, w = prediction.velocity, prediction.spin
            q = _advance_quaternion(hit['quaternion'], w, duration)
        record['prediction'] = dict(position=p, velocity=v, spin=w, quaternion=q)
        for mode in ('prediction', 'simulation'):
            record[mode] = {k: np.asarray(value).tolist() for k, value in record[mode].items()}
    observed = separation['state']
    metrics = dict(
        incoming_velocity=hit['velocity'].tolist(),
        incoming_spin=hit['spin'].tolist(),
        predicted_velocity=prediction.velocity.tolist(),
        predicted_spin=prediction.spin.tolist(),
        simulated_velocity=observed['velocity'].tolist(),
        simulated_spin=observed['spin'].tolist(),
        velocity_error_m_s=float(np.linalg.norm(prediction.velocity - observed['velocity'])),
        spin_error_rad_s=float(np.linalg.norm(prediction.spin - observed['spin'])),
        measured_restitution=float(observed['velocity'][2] / (-hit['velocity'][2])),
        max_penetration_m=float(max_penetration),
        contact_duration_s=separation['time'] - impact['time'],
        regime=prediction.regime,
        contact_count=contact_count,
        onset_center_height_m=float(hit['position'][2]),
        pre_impulse_verified=True,
        applied_contact_steps=applied_contact_steps,
    )
    result = dict(
        seed=seed,
        parameters=dict(
            friction=friction,
            restitution_reference=REFERENCE_E,
            timestep_s=dt,
            stiffness=STIFFNESS,
            damping=DAMPING,
            gravity=[0, 0, 0],
            ball_radius=RADIUS,
            cone='elliptic',
            contact_dimension=1 if friction == 0 else 3,
        ),
        impact_time=impact['time'],
        separation_time=separation['time'],
        metrics=metrics,
        frames=records,
        preparation_s=time.monotonic() - started,
        notes=[
            'Left: instantaneous impulse prediction. Right: independently stepped MuJoCo compliant contact.',
            'Numeric states are recorded independently; native MuJoCo scene replay does not rerun or modify the collision.',
            'Gravity and aerodynamics disabled to isolate contact; fixed massive plane, thin-shell ball.',
            'Same measured onset state; nominal contact point (0,0,0), onset has timestep-scale penetration.',
            'Reference restitution is derived from numerical spring/damper settings, not fitted to the observed rebound.',
            'MuJoCo is a comparison simulator, not experimental physical ground truth.',
            'Frames include every contact step; playback throughput is not real-time simulation performance.',
        ],
    )
    json.dumps(result, allow_nan=False)
    return result


@lru_cache(maxsize=2)
def _cached_simulation(seed, friction, dt):
    return build_clip(seed, friction, dt)


@lru_cache(maxsize=2)
def render_worker(seed, friction, dt, camera):
    # Spawn worker owns OpenGL context; camera changes reuse identical dynamics.
    from ping_pong_sim.demos.contact_scene import render_scene_clip

    return render_scene_clip(_cached_simulation(seed, friction, dt), camera)


class ComparisonServer(ThreadingHTTPServer):
    def server_close(self):
        try:
            super().server_close()
        finally:
            self.RequestHandlerClass.close_worker()


def make_handler(builder=build_clip):
    # One simulation/render preparation at a time; no unbounded compute queue.
    busy = threading.BoundedSemaphore(1)
    pool = None

    class Handler(BaseHTTPRequestHandler):
        @staticmethod
        def close_worker():
            nonlocal pool
            if pool is not None:
                pool.shutdown(wait=True, cancel_futures=True)
                pool = None

        def reply(self, status, body, content_type='application/json; charset=utf-8'):
            raw = body if isinstance(body, bytes) else json.dumps(body, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(raw)))
            self.send_header('Cache-Control', 'no-store')
            if status == 429:
                self.send_header('Retry-After', '1')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            try:
                self.wfile.write(raw)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            url = urlsplit(self.path)
            if url.path == '/':
                body = (
                    files('ping_pong_sim.data').joinpath('web/contact_comparison.html').read_bytes()
                )
                return self.reply(200, body, 'text/html; charset=utf-8')
            if url.path not in ('/api/clip', '/api/render'):
                return self.reply(404, {'error': 'Not found'})
            try:
                query = parse_qs(url.query, keep_blank_values=True, max_num_fields=6)
                allowed = {'seed', 'friction', 'dt'} | (
                    {'camera'} if url.path == '/api/render' else set()
                )
                if set(query) - allowed or any(len(v) != 1 for v in query.values()):
                    raise ValueError('Unknown or duplicate query parameter')
                camera = query.get('camera', ['oblique'])[0]
                if camera not in ('oblique', 'side', 'top'):
                    raise ValueError('Unknown camera')
                seed = int(query.get('seed', ['7'])[0])
                friction = float(query.get('friction', ['.3'])[0])
                dt = float(query.get('dt', [str(TIMESTEP)])[0])
                _validate(seed, friction, dt)
            except (ValueError, OverflowError) as exc:
                return self.reply(400, {'error': str(exc)})
            if not busy.acquire(blocking=False):
                return self.reply(
                    429, {'error': 'Simulation busy; retry after the current clip finishes'}
                )
            release_now = True
            try:
                if url.path == '/api/render':
                    nonlocal pool
                    if pool is None:
                        pool = ProcessPoolExecutor(
                            max_workers=1, mp_context=multiprocessing.get_context('spawn')
                        )
                    future = pool.submit(render_worker, seed, friction, dt, camera)
                    try:
                        result = future.result(timeout=120)
                    except FutureTimeout:
                        # A timed-out HTTP wait does not stop the render. Keep
                        # admission occupied until it exits; never queue more work.
                        release_now = False
                        future.add_done_callback(lambda finished: busy.release())
                        return self.reply(
                            504,
                            {
                                'error': 'Native rendering exceeded the response wait; worker still busy until it finishes'
                            },
                        )
                else:
                    result = builder(seed=seed, friction=friction, dt=dt)
                return self.reply(200, result)
            except Exception as exc:
                return self.reply(500, {'error': f'Clip preparation failed: {exc}'})
            finally:
                if release_now:
                    busy.release()

        def log_message(self, fmt, *args):
            pass

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    with ComparisonServer((args.host, args.port), make_handler()) as server:
        print(f'Contact comparison: http://{args.host}:{server.server_port}', flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
