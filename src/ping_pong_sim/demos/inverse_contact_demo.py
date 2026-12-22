"""Interactive inverse racket contact demo, rendered with native MuJoCo.

The ball and moving racket interact in independently stepped MuJoCo dynamics.
Native frames are buffered for continuous client-side slow-motion playback.
"""

from __future__ import annotations
from http.server import BaseHTTPRequestHandler, HTTPServer
import argparse, json, math, threading
import numpy as np

from ping_pong_sim.physics.ball_physics import RADIUS
from ping_pong_sim.planning.inverse_shot import ShotTarget, ScalarGoal, DirectionGoal
from ping_pong_sim.physics.surface_contact import ContactLaw, SurfaceContact
from ping_pong_sim.planning.contact_search import ContactSearchConfig, search_contact

GRAVITY = np.array([0.0, 0.0, -9.81])
CONTACT = np.array([0.0, 0.0, 1.2])
from importlib.resources import files
from urllib.parse import urlsplit, parse_qs
import io, base64

HTML = files('ping_pong_sim.data').joinpath('web/inverse_contact.html').read_text()


def _direction(rng):
    axis = rng.normal(size=3)
    return axis / np.linalg.norm(axis)


def make_case(seed=7, mode='reachable', scales=(0.6, 0.25, 45.0, 0.4), budget=256):
    """Generate reproducible incoming data and target; never pass reachable witness to inverse search."""
    if mode not in ('reachable', 'arbitrary'):
        raise ValueError('mode must be reachable or arbitrary')
    if len(scales) != 4 or any(not math.isfinite(float(x)) or float(x) <= 0 for x in scales):
        raise ValueError('all four scales must be positive and finite')
    rng = np.random.default_rng(seed)
    speed = float(rng.uniform(3, 8))
    theta = float(rng.uniform(-math.pi, math.pi))
    vin = np.array([speed * math.cos(theta), speed * math.sin(theta), -float(rng.uniform(1, 4))])
    axis = rng.normal(size=3)
    axis /= np.linalg.norm(axis)
    win = axis * float(rng.uniform(10, 180))
    law = ContactLaw(0.8, 0.3)
    target_vals = None
    if mode == 'reachable':
        normal = np.array([rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5), 1.0])
        normal /= np.linalg.norm(normal)
        # Guarantee a physically approaching witness: v_ball - v_surface has
        # a strictly negative component along the surface-to-ball normal.
        tangent = rng.normal(size=3)
        tangent -= np.dot(tangent, normal) * normal
        tangent *= float(rng.uniform(0, 3)) / max(float(np.linalg.norm(tangent)), 1e-12)
        surf = vin + normal * float(rng.uniform(1, 5)) + tangent
        from ping_pong_sim.physics.surface_contact import predict_contact

        witness_surface = SurfaceContact(normal=normal, velocity=surf)
        witness = predict_contact(vin, win, witness_surface, law)
        witness_un = float(np.dot(vin - witness_surface.point_velocity, normal))
        assert witness_un < 0
        target_vals = (
            float(np.linalg.norm(witness.velocity)),
            witness.velocity / np.linalg.norm(witness.velocity),
            float(np.linalg.norm(witness.spin)),
            witness.spin / np.linalg.norm(witness.spin),
        )
    else:
        target_vals = (
            float(rng.uniform(2, 9)),
            _direction(rng),
            float(rng.uniform(10, 220)),
            _direction(rng),
        )
    speed_t, vd_t, spin_t, sd_t = target_vals
    target = ShotTarget(
        speed=ScalarGoal(speed_t, float(scales[0]), 0.01),
        velocity_direction=DirectionGoal(vd_t, float(scales[1]), 0.01),
        spin_rate=ScalarGoal(spin_t, float(scales[2]), 0.1),
        spin_direction=DirectionGoal(sd_t, float(scales[3]), 0.01),
    )
    cfg = ContactSearchConfig(
        max_surface_speed=20.0, max_evaluations=int(budget), wall_time_s=0.5, starts=5
    )
    result = search_contact(vin, win, target, law, config=cfg, seed=int(seed))
    cand = result.candidate
    report = dict(
        seed=int(seed),
        mode=mode,
        incoming_velocity=vin.tolist(),
        incoming_spin=win.tolist(),
        requested=dict(
            speed=speed_t,
            velocity_direction=vd_t.tolist(),
            spin_rate=spin_t,
            spin_direction=sd_t.tolist(),
        ),
        status=result.status,
        termination=result.termination,
        evaluations=result.evaluations,
        elapsed_s=result.elapsed_s,
        method=result.method,
        model='analytical instantaneous contact; gravity-only flight; generic ContactLaw(.8,.3)',
        target_witness_disclosed=False,
    )
    if cand is not None:
        report.update(
            achieved_velocity=cand.replay.velocity.tolist(),
            achieved_spin=cand.replay.spin.tolist(),
            racket_normal=np.asarray(cand.surface.normal).tolist(),
            racket_point_velocity=np.asarray(cand.surface.point_velocity).tolist(),
            errors=cand.errors,
            normalized_errors=cand.normalized_errors,
            cost=cand.cost,
        )
    case = dict(
        vin=vin,
        win=win,
        target=target,
        result=result,
        report=report,
        seed=seed,
        mode=mode,
        witness_normal_velocity=witness_un if mode == 'reachable' else None,
        t=-0.1,
        paused=False,
        camera='oblique',
        scale=1.0,
    )
    from ping_pong_sim.simulation.inverse_contact_dynamics import build_interaction

    n = cand.surface.normal if cand else np.array([0.0, 0.0, 1.0])
    u = cand.surface.point_velocity if cand else np.zeros(3)
    interaction = build_interaction(vin, win, n, u, sample_hz=300)
    case['interaction'] = interaction
    report['model'] = (
        'analytical inverse; independent MuJoCo compliant contact; gravity disabled to isolate impact'
    )
    report['simulation'] = {
        key: interaction[key]
        for key in (
            'contact_count',
            'contact_time',
            'measured_outgoing_velocity',
            'measured_outgoing_spin',
        )
    }
    for key in ('measured_outgoing_velocity', 'measured_outgoing_spin'):
        if report['simulation'][key] is not None:
            report['simulation'][key] = np.asarray(report['simulation'][key]).tolist()
    if interaction['measured_outgoing_velocity'] is not None:
        from ping_pong_sim.planning.contact_search import score_contact

        cost, errors, normalized = score_contact(
            interaction['measured_outgoing_velocity'], interaction['measured_outgoing_spin'], target
        )
        report['simulation'].update(cost=cost, errors=errors, normalized_errors=normalized)
    return case


def _state(case, t):
    clip = case['interaction']

    def at(key):
        return np.array([np.interp(t, clip['times'], clip[key][:, i]) for i in range(3)])

    return at('positions'), at('velocities'), at('spins')


def _quat(w, t):
    speed = float(np.linalg.norm(w))
    if speed < 1e-12:
        return [1, 0, 0, 0]
    a = speed * t / 2
    return [math.cos(a), *(math.sin(a) * w / speed)]


def _paddle_center(normal, point_velocity, t):
    """Place the finite-thickness disk tangent to the ball at t=0, then translate it."""
    return CONTACT - (RADIUS + 0.008) * np.asarray(normal) + np.asarray(point_velocity) * t


class Renderer:
    def __init__(self, *, world_xml=''):
        import mujoco

        self.m = mujoco
        self.xml = f"""<mujoco><statistic extent='2' center='0 0 1.2'/><visual><map znear='.001' zfar='100'/><global offwidth='900' offheight='600'/><headlight ambient='.55 .55 .55' diffuse='.75 .75 .75' specular='.2 .2 .2'/></visual>
        <asset><texture type='skybox' builtin='gradient' rgb1='.12 .18 .25' rgb2='.48 .58 .65' width='512' height='3072'/><texture name='paint' type='cube' builtin='checker' rgb1='1 .9 .62' rgb2='.4 .15 .55' width='64' height='64'/><material name='paint' texture='paint'/></asset><worldbody><light pos='0 -3 6' dir='0 0 -1' diffuse='1 1 1' specular='.3 .3 .3'/><light pos='-4 2 3' dir='1 -1 -1' diffuse='.45 .55 .75' specular='.1 .1 .1'/>
        {world_xml}<body name='ball' mocap='true'><geom type='sphere' size='{RADIUS}' material='paint'/></body>
        <body name='paddle' mocap='true'><geom type='cylinder' size='.12 .008' quat='1 0 0 0' rgba='.3 .58 .9 1'/><geom type='capsule' fromto='0 -.10 0 0 -.28 0' size='.013' rgba='.65 .4 .17 1'/></body>
        </worldbody></mujoco>"""
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        self.render = mujoco.Renderer(self.model, height=600, width=900)
        self.camera = mujoco.MjvCamera()
        self.camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        self.camera.lookat[:] = [0, 0, 1]
        self.camera.distance = 4
        self.camera.azimuth = 135
        self.camera.elevation = -20

    def frame(self, case, t):
        m = self.m
        pos, v, w = _state(case, t)
        self.data.mocap_pos[0] = pos
        clip = case['interaction']
        idx = int(np.clip(np.searchsorted(clip['times'], t), 0, len(clip['times']) - 1))
        self.data.mocap_quat[0] = clip['quaternions'][idx]
        self.data.mocap_pos[1] = [
            np.interp(t, clip['times'], clip['racket_positions'][:, i]) for i in range(3)
        ]
        self.data.mocap_quat[1] = clip['racket_quaternions'][idx]
        self.fit_camera(case)
        m.mj_forward(self.model, self.data)
        self.render.update_scene(self.data, camera=self.camera)
        # trajectory connectors added into the native MuJoCo scene
        for a, b, col in self._segments(case):
            g = self.render.scene.geoms[self.render.scene.ngeom]
            m.mjv_initGeom(
                g, m.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), col
            )
            m.mjv_connector(g, m.mjtGeom.mjGEOM_CAPSULE, 0.008, np.asarray(a), np.asarray(b))
            g.rgba[:] = col
            self.render.scene.ngeom += 1
        return self.render.render()

    def _segments(self, c):
        clip = c['interaction']
        out = []
        ct = clip['contact_time'] if clip['contact_time'] is not None else 0.0
        pts = clip['positions']
        for i, (a, b) in enumerate(zip(pts, pts[1:])):
            color = (0.05, 0.9, 1, 1) if clip['times'][i] < ct else (1, 0.32, 0.025, 1)
            out.append((a, b, color))
        target = c['report']['requested']
        tv = np.asarray(target['velocity_direction']) * target['speed']
        pts = [CONTACT + tv * t for t in np.linspace(0, clip['times'][-1], 45)]
        out.extend((pts[i], pts[i + 1], (1, 0.05, 0.8, 1)) for i in range(0, len(pts) - 1, 2))
        return out

    def fit_camera(self, case):
        clip = case['interaction']
        tracks = list(clip['positions']) + list(clip['racket_positions'])
        target = case['report']['requested']
        tv = np.asarray(target['velocity_direction']) * target['speed']
        tracks.extend(CONTACT + tv * t for t in np.linspace(0, clip['times'][-1], 41))
        pts = np.asarray(tracks)
        lo, hi = pts.min(axis=0) - 0.29, pts.max(axis=0) + 0.29
        self.camera.lookat[:] = (lo + hi) / 2
        span = float(np.max(hi - lo))
        self.camera.distance = max(1.1, span * 1.4) / float(case.get('scale', 1.0))
        cam = case.get('camera')
        if cam == 'oblique':
            candidate = case['result'].candidate
            normal = (
                np.asarray(candidate.surface.normal) if candidate else np.array([0.0, 0.0, 1.0])
            )
            view = normal.copy()
            if view[2] < 0:
                view = -view
            tangent = np.array([1.0, 0.0, 0.0])
            tangent -= np.dot(tangent, view) * view
            if np.linalg.norm(tangent) < 1e-6:
                tangent = np.array([0.0, 1.0, 0.0])
            view = view + 0.5 * tangent / np.linalg.norm(tangent)
            self.camera.azimuth = math.degrees(math.atan2(view[1], view[0]))
            self.camera.elevation = -math.degrees(math.atan2(view[2], math.hypot(*view[:2])))
        else:
            self.camera.azimuth = {'side': 90, 'top': 0}.get(cam, 135)
            self.camera.elevation = -89 if cam == 'top' else -20

    def bundle(self, case):
        # 60 distinct native frames per second at the default 0.2x playback speed.
        times = np.linspace(
            case['interaction']['times'][0],
            case['interaction']['times'][-1],
            getattr(self, 'frame_count', 85),
        )
        from PIL import Image

        frames = []
        for t in times:
            data = io.BytesIO()
            Image.fromarray(self.frame(case, float(t))).save(data, format='JPEG', quality=80)
            frames.append('data:image/jpeg;base64,' + base64.b64encode(data.getvalue()).decode())
        return dict(times=times.tolist(), frames=frames)

    def close(self):
        self.render.close()


class Server:
    def __init__(
        self,
        host='127.0.0.1',
        port=8765,
        seed=7,
        *,
        case_factory=make_case,
        renderer_factory=Renderer,
        html=HTML,
        case_selector=None,
    ):
        self.renderer_factory = renderer_factory
        self.lock = threading.RLock()
        self.case = case_factory(seed)
        self.renderer = None
        self.cache = {}
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def send(self, obj, ctype='application/json', status=200):
                body = (
                    obj
                    if isinstance(obj, bytes)
                    else json.dumps(
                        obj, default=lambda x: float(x) if isinstance(x, np.floating) else x
                    ).encode()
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
                if path.path == '/clip':
                    query = parse_qs(path.query)
                    camera = query.get('camera', ['oblique'])[0]
                    if camera not in ('oblique', 'side', 'top'):
                        return self.send({'error': 'invalid camera'}, status=400)
                    solver = query.get('solver', [None])[0]
                    with outer.lock:
                        case = outer.case
                        if solver is not None:
                            if case_selector is None:
                                return self.send(
                                    {'error': 'solver comparison is not enabled'}, status=400
                                )
                            try:
                                case = case_selector(case, solver)
                            except ValueError as exc:
                                return self.send({'error': str(exc)}, status=400)
                        case['camera'] = camera
                        key = (
                            camera,
                            solver or case['report'].get('flight', {}).get('gradient_mode'),
                        )
                        if key not in outer.cache:
                            outer.cache[key] = outer.renderer.bundle(case)
                        return self.send(outer.cache[key])
                if self.path == '/':
                    return self.send(html.encode(), 'text/html')
                with outer.lock:
                    if self.path.startswith('/frame'):
                        from PIL import Image
                        import io

                        t = float(parse_qs(path.query).get('t', [outer.case['t']])[0])
                        arr = outer.renderer.frame(outer.case, t)
                        b = io.BytesIO()
                        Image.fromarray(arr).save(b, format='JPEG')
                        return self.send(b.getvalue(), 'image/jpeg')
                    if self.path == '/state':
                        return self.send(outer.public())
                self.send_error(404)

            def do_POST(self):
                try:
                    n = int(self.headers.get('Content-Length', 0))
                    d = json.loads(self.rfile.read(n) or b'{}')
                    if not isinstance(d, dict):
                        raise ValueError('request body must be a JSON object')
                except (ValueError, TypeError, OverflowError):
                    return self.send({'error': 'invalid JSON request body'}, status=400)
                try:
                    with outer.lock:
                        if self.path == '/new':
                            selected = outer.case['report'].get('flight', {}).get('gradient_mode')
                            outer.case = case_factory(
                                int(outer.case['seed']) + 1,
                                d.get('mode', 'reachable'),
                                d.get('scales', (0.6, 0.25, 45, 0.4)),
                            )
                            if case_selector is not None and selected:
                                outer.case = case_selector(outer.case, selected)
                        elif self.path == '/control':
                            a = d.get('action')
                            v = d.get('value')
                            if a == 'toggle':
                                outer.case['paused'] = not outer.case['paused']
                            elif a == 'rescale':
                                old = outer.case
                                updated = case_factory(old['seed'], old['mode'], scales=v)
                                updated.update(
                                    t=old['t'],
                                    paused=old['paused'],
                                    camera=old['camera'],
                                    scale=old['scale'],
                                )
                                if case_selector is not None:
                                    updated = case_selector(
                                        updated, old['report']['flight']['gradient_mode']
                                    )
                                outer.case = updated
                            elif a == 'solver':
                                if case_selector is None:
                                    raise ValueError('solver comparison is not enabled')
                                outer.case = case_selector(outer.case, v)
                            elif a == 'restart':
                                outer.case['t'] = float(outer.case['interaction']['times'][0])
                            elif a == 'scrub':
                                value = float(v)
                                if not math.isfinite(value) or not 0 <= value <= 100:
                                    raise ValueError('scrub must be in [0,100]')
                                times = outer.case['interaction']['times']
                                outer.case['t'] = float(
                                    times[0] + (times[-1] - times[0]) * value / 100
                                )
                            elif a == 'camera':
                                cam = v if v in ('oblique', 'side', 'top') else 'oblique'
                                outer.case['camera'] = cam
                            elif a == 'scale':
                                factor = float(v)
                                if factor not in (1.0, 1.5, 2.0):
                                    raise ValueError('invalid scale')
                                outer.case['scale'] = factor
                        if self.path == '/new' or d.get('action') == 'rescale':
                            outer.cache.clear()
                        return self.send(outer.public())
                except (ValueError, TypeError, OverflowError) as exc:
                    return self.send({'error': str(exc)}, status=400)

        # MuJoCo's GLFW context is thread-affine; render on its creation thread.
        self.http = HTTPServer((host, port), Handler)

    def public(self):
        c = self.case
        return dict(t=c['t'], paused=c['paused'], report=c['report'])

    def serve(self):
        self.renderer = self.renderer_factory()
        self.http.serve_forever()

    def close(self):
        self.http.shutdown()
        self.renderer.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--port', type=int, default=8765)
    p.add_argument('--seed', type=int, default=7)
    a = p.parse_args()
    Server(a.host, a.port, a.seed).serve()


if __name__ == '__main__':
    main()
