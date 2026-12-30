"""One local experiment application; direct backends, immutable recorded runs."""

import argparse
from copy import deepcopy
from dataclasses import asdict
from datetime import datetime, timezone
from hashlib import sha256
from http.server import HTTPServer, BaseHTTPRequestHandler
from importlib.resources import files
import json
from urllib.parse import parse_qs, urlsplit
from uuid import uuid4

from ping_pong_sim.physics.ball_physics import Aerodynamics, MASS, RADIUS
from ping_pong_sim.physics.world_profile import WORLD_PROFILE
from ping_pong_sim.control.timing_config import TimingConfig, timing_query_values
from ping_pong_sim.planning.return_planning import ReturnTarget
from ping_pong_sim.demos.rgb_demo import validate
from ping_pong_sim.demos.return_targets import query_target
from ping_pong_sim.scenarios.return_targets import TARGET_GALLERY_VERSION

EXPERIMENTS = {
    'return': ('Physical camera return', 'web/closed_loop_demo.html'),
    'rally': ('Simple two-sided rally', 'web/rally_demo.html'),
    'arms': ('Ten ping-pong arm concepts (kinematic)', 'web/arm_gallery.html'),
    'camera': ('RGB cameras and estimation', 'web/rgb_demo.html'),
    'timing': ('Timing diagnostic (no physical return)', 'web/timing_demo.html'),
    'comparison': ('Historical simultaneous solver comparison', 'web/interception.html'),
    'table': ('Table contact measurement', 'web/lab_table.html'),
}


def profile():
    return dict(
        **WORLD_PROFILE.metadata(),
        radius_m=RADIUS,
        mass_kg=MASS,
        aerodynamics=asdict(Aerodynamics()),
        contact=WORLD_PROFILE.metadata(),
        validity='Provisional simulation assumptions, not experimentally validated',
    )


def configuration(query, *, physical=False):
    def value(key, default):
        return query.get(key, [default])[0]

    seed, case, mode = int(value('seed', 20261207)), int(value('case', 0)), value('mode', 'clean')
    validate(seed, case, mode)
    timing = TimingConfig(**timing_query_values(query, physical=physical))
    target_mode, target = query_target(query, seed, case, timing)
    return dict(
        seed=seed,
        case=case,
        mode=mode,
        timing=asdict(timing),
        target=asdict(target),
        target_mode=target_mode,
        target_gallery_version=TARGET_GALLERY_VERSION if target_mode == 'varied' else None,
        rally_turns=int(value('rally_turns', 8)),
        rally_duration_s=float(value('rally_duration_s', 6.0)),
        arm_view=value('arm_view', 'oblique'),
    )


def _run_deviations(experiment, config):
    """Describe retained settings and noncanonical execution honestly."""
    deviations = []
    if experiment == 'arms':
        deviations.append(
            'Ten distinct prescribed kinematic mechanism concepts; shared illustrative motion, native rendering, no ball/contact dynamics, actuator feasibility or collision safety validation. Camera/target/timing settings retained but not used; only arm_view selects the view.'
        )
    if experiment == 'rally':
        deviations.append(
            'Persistent collision rackets: effective eligible solver updates drive C2 preposition/wait before final commitment, with invalidation cancellation and frozen final strike; prescribed braking and recovery; selected six-axis arms are offline kinematic playback followers, absent from controller RGB and physics; illustrative diagnostic thresholds only, no enforced motor limits, collision checks or collision-free planning. Contact poses and timing remain prediction-commanded. The single-return viewer retains its older strike execution.'
        )
        deviations.append(
            'Rally: clean RGB, continuous independent camera-only incoming detection, measured callback costs with modeled lane overlap; not process/IPC timing acceptance. No commanded turn handoff or contact-driven control flow. Private camera-derived flight segments; truth used only for post-run evaluation. Shared manual targets are not applied; each peer uses tabletop targets. Experimental modes are off.'
        )
    if experiment not in ('return', 'rally') and config['timing'].get('receive_after_bounce'):
        deviations.append(
            'Receive-after-bounce retained in shared config but applied only to physical return; timing diagnostic uses fixed 450 ms horizon.'
        )
    if experiment == 'comparison':
        deviations += [
            'Historical omniscient incoming state, calibrated contact predictor and original target generator; not camera-driven.',
            'Seed is seed + case. Image stress, timing delays and common return target are retained but NOT applied.',
        ]
    if experiment != 'return' and config['timing'].get('anytime'):
        deviations.append(
            'Anytime mode is retained but applies only to the concurrent physical-return experiment.'
        )
    if experiment != 'return' and config['timing'].get('rail_loops'):
        deviations.append(
            'Rail loops retained in config but apply only to the concurrent physical-return experiment.'
        )
    if experiment != 'return' and config['timing'].get('estimator_refresh'):
        deviations.append(
            'Experimental estimator refresh retained in config but applies only to the concurrent physical-return experiment.'
        )
    if experiment in ('camera', 'table'):
        deviations.append(
            'Timing and return target retained in config but not applied in this component experiment.'
        )
    if experiment == 'table':
        deviations.append(
            'Aerodynamics disabled to isolate contact; seed/image stress retained but not applied. Case modulo 4 selects the component launch.'
        )
    if experiment == 'comparison':
        deviations.append(
            'Historical scene table surface z=.76 m (canonical z=0), different net/floor geometry and pair friction; actual world profile hash differs.'
        )
    return deviations


def _experiment_profile(experiment):
    """Return the actual profile used by the selected experiment."""
    actual_profile = profile()
    if experiment == 'arms':
        actual_profile['experiment_overrides'] = dict(
            execution='prescribed kinematic decorative geometry',
            ball='hidden, not played',
            dynamics='not stepped; no aero/contact or actuator validation',
        )
    if experiment == 'table':
        actual_profile['experiment_overrides'] = dict(aerodynamics=False)
    if experiment == 'comparison':
        from ping_pong_sim.simulation.contact_material import STIFFNESS, DAMPING

        actual_profile = dict(
            id='historical-interception-world-v1',
            table_surface_z_m=0.76,
            net_top_z_m=0.9125,
            floor_z_m=0.0,
            timestep_s=WORLD_PROFILE.timestep_s,
            contact=dict(
                solref=f'{-STIFFNESS} {-DAMPING}',
                solimp=WORLD_PROFILE.solimp,
                friction='.3 .3 0 0 0',
            ),
            aerodynamics=asdict(Aerodynamics()),
            validity='Historical scene; NOT the canonical table-world frame/profile',
        )
    return actual_profile


class Lab:
    def __init__(self, generators=None, max_runs=8):
        if max_runs < 1:
            raise ValueError('max_runs must be positive')
        self.runs = {}
        self.max_runs = max_runs
        self.generators = generators or {}

    def _generate_batch(self, experiment, config, *, progress=None):
        """Dispatch generation without adding recording/provenance metadata."""
        if experiment in self.generators:
            if progress is None:
                batch, assets = self.generators[experiment](config)
            else:
                batch, assets = self.generators[experiment](config, progress=progress)
        elif experiment == 'arms':
            from ping_pong_sim.demos.arm_gallery import make_batch

            batch, assets = make_batch(config)
        elif experiment == 'rally':
            from ping_pong_sim.demos.rally_demo import make_batch

            batch, assets = make_batch(config, progress=progress)
        elif experiment in ('return', 'camera', 'timing'):
            from ping_pong_sim.demos import rgb_demo, timing_demo

            args = (config['seed'], config['case'], config['mode'])
            if experiment == 'camera':
                batch, assets = rgb_demo.make_batch(*args)
            else:
                batch, assets = timing_demo.make_batch(
                    *args,
                    TimingConfig(
                        **(
                            config['timing']
                            if experiment == 'return'
                            else dict(
                                config['timing'],
                                anytime=False,
                                rail_loops=False,
                                receive_after_bounce=False,
                                hit_time_s=0.45
                                if config['timing'].get('receive_after_bounce')
                                else config['timing']['hit_time_s'],
                            )
                        )
                    ),
                    physical=experiment == 'return',
                    target=ReturnTarget(**config['target']),
                )
        elif experiment == 'comparison':
            from ping_pong_sim.demos.interception_demo import make_pair

            case = make_pair(config['seed'] + config['case'])
            batch, assets = dict(report=case['report']), {}
            batch['_case'] = case
        else:
            from ping_pong_sim.demos.lab_table import make_batch

            batch, assets = make_batch(config)
        return batch, assets

    def _remember_run(self, run_id, batch, assets, native_case):
        """Own native resources and evict oldest records at the configured bound."""
        self.runs[run_id] = dict(batch=batch, assets=assets, case=native_case, clips={})
        while len(self.runs) > self.max_runs:
            del self.runs[next(iter(self.runs))]

    def generate(self, experiment, config, *, progress=None):
        if experiment not in EXPERIMENTS:
            raise ValueError('unknown experiment')
        config = deepcopy(config)
        if progress is None:
            batch, assets = self._generate_batch(experiment, config)
        else:
            batch, assets = self._generate_batch(experiment, config, progress=progress)
        run_id = uuid4().hex
        native_case = batch.pop('_case', None)
        deviations = _run_deviations(experiment, config)
        actual_profile = _experiment_profile(experiment)
        snapshot = dict(
            schema='ping-pong-lab-run-v1',
            run_id=run_id,
            experiment=experiment,
            created_at=datetime.now(timezone.utc).isoformat(),
            config=config,
            world_profile=actual_profile,
            deviations=deviations,
        )
        snapshot['config_sha256'] = sha256(json.dumps(config, sort_keys=True).encode()).hexdigest()
        snapshot['world_profile_sha256'] = sha256(
            json.dumps(snapshot['world_profile'], sort_keys=True).encode()
        ).hexdigest()
        batch.update(revision=run_id, provenance=snapshot)
        # No native objects escape into JSON exports.
        self._remember_run(run_id, batch, assets, native_case)
        return batch

    def clip(self, run_id, camera, solver):
        if camera not in ('oblique', 'side', 'top') or solver not in (
            'finite_difference',
            'backprop',
        ):
            raise ValueError('invalid camera or solver')
        run = self.runs[run_id]
        key = (camera, solver)
        if key not in run['clips']:
            from ping_pong_sim.demos.interception_demo import Renderer

            case = run['case']['_solver_cases'][solver]
            case['camera'] = camera
            renderer = Renderer()
            try:
                run['clips'][key] = renderer.bundle(case)
            finally:
                renderer.close()
        return run['clips'][key]


def page(experiment):
    html = files('ping_pong_sim.data').joinpath(EXPERIMENTS[experiment][1]).read_text()
    # Existing native viewers are mounted as pages, not frames or other servers.
    shell = files('ping_pong_sim.data').joinpath('web/lab_shell.html').read_text()
    # Viewers invoke the optional restoration hook before their initial request.
    return html.replace('<!-- lab-shell -->', shell, 1).encode()


def handler(lab):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, status, body, kind='application/json'):
            if not isinstance(body, bytes):
                body = json.dumps(body, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            url = urlsplit(self.path)
            q = parse_qs(url.query)
            try:
                if url.path == '/health':
                    return self.send(200, b'ok', 'text/plain')
                if url.path == '/api/config':
                    return self.send(
                        200,
                        dict(
                            config=configuration(q),
                            world_profile=profile(),
                            experiments=EXPERIMENTS,
                        ),
                    )
                if url.path == '/api/runs':
                    return self.send(200, [r['batch']['provenance'] for r in lab.runs.values()])
                if url.path.startswith('/api/runs/'):
                    return self.send(200, lab.runs[url.path.split('/')[3]]['batch'])
                if url.path == '/':
                    self.send_response(302)
                    self.send_header('Location', '/lab/return/')
                    self.end_headers()
                    return
                if url.path.rstrip('/') == '/lab/research':
                    return self.send(
                        200,
                        files('ping_pong_sim.data').joinpath('web/lab_research.html').read_bytes(),
                        'text/html; charset=utf-8',
                    )
                bits = url.path.strip('/').split('/')
                if len(bits) < 2 or bits[0] != 'lab' or bits[1] not in EXPERIMENTS:
                    return self.send(404, b'not found', 'text/plain')
                experiment = bits[1]
                action = bits[2] if len(bits) > 2 else ''
                if not action:
                    if not url.path.endswith('/'):
                        self.send_response(302)
                        self.send_header('Location', url.path + '/')
                        self.end_headers()
                        return
                    return self.send(200, page(experiment), 'text/html; charset=utf-8')
                if action == 'generate':
                    return self.send(
                        200,
                        lab.generate(
                            experiment, configuration(q, physical=experiment in ('return', 'rally'))
                        ),
                    )
                run_id = q.get('revision', q.get('run', ['']))[0]
                run = lab.runs[run_id]
                if run['batch']['provenance']['experiment'] != experiment:
                    raise ValueError('run experiment mismatch')
                if action in ('batch', 'state'):
                    body = (
                        run['batch'] if action == 'batch' else dict(report=run['batch']['report'])
                    )
                    return self.send(200, body)
                if action == 'clip':
                    return self.send(
                        200,
                        lab.clip(
                            run_id,
                            q.get('camera', ['oblique'])[0],
                            q.get('solver', ['finite_difference'])[0],
                        ),
                    )
                if action == 'frame':
                    key = (
                        int(q.get('camera', [-1])[0]),
                        int(q.get('index', [-1])[0]),
                        q.get('mask', ['0'])[0] == '1',
                    )
                    return self.send(200, run['assets'][key], 'image/png')
                return self.send(404, b'not found', 'text/plain')
            except KeyError:
                self.send(404, b'unknown run or frame', 'text/plain')
            except (ValueError, TypeError, OverflowError) as exc:
                self.send(400, dict(error=str(exc)))
            except Exception as exc:
                self.send(500, dict(error=type(exc).__name__ + ': ' + str(exc)))

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    # Single graphics thread, native contexts created/used/destroyed on this thread.
    server = HTTPServer((args.host, args.port), handler(Lab()))
    print(
        'DEPRECATED (2026-12-22): Ping-Pong Lab is retained for historical reference '
        'and regression/research use; the default Compose launch is a separate minimal random rally demo.',
        flush=True,
    )
    print(f'Ping-Pong Lab http://{args.host}:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
