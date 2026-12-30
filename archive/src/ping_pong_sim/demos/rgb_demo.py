"""Local offline RGB pipeline viewer; not a live camera/real-time controller."""

import argparse
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
import io
import json
from threading import RLock
from time import perf_counter, process_time
from urllib.parse import parse_qs, urlsplit
import numpy as np
from PIL import Image
from ping_pong_sim.perception.camera_bearing import frame_to_bearing, solver_stream
from ping_pong_sim.estimation.multiview_bearing import estimate
from ping_pong_sim.perception.image_effects import MODES, degrade
from ping_pong_sim.evaluation.statistics import summary
from ping_pong_sim.scenarios.serves import flight_info
from ping_pong_sim.simulation.table_scene import render_case, overview_frames


def png(image):
    buffer = io.BytesIO()
    Image.fromarray(image).save(buffer, format='PNG')
    return buffer.getvalue()


def validate(seed, case, mode):
    if (
        isinstance(seed, bool)
        or not isinstance(seed, int)
        or not 0 <= seed <= 2147480000
        or isinstance(case, bool)
        or not isinstance(case, int)
        or not 0 <= case < 1000
        or mode not in MODES
    ):
        raise ValueError('seed 0..2147480000, case 0..999 and supported mode required')


def project(points, calibration):
    local = (
        np.asarray(points) - calibration.observer.position
    ) @ calibration.observer.rotation_to_world
    result = []
    for p in local:
        if p[2] <= 0.01:
            result.append(None)
        else:
            uv = p[:2] / p[2] * [calibration.fx, calibration.fy] + [calibration.cx, calibration.cy]
            result.append(
                uv.tolist() if np.isfinite(uv).all() and np.max(np.abs(uv)) < 10000 else None
            )
    return result


def make_batch(seed=20261207, case=0, mode='clean'):
    validate(seed, case, mode)
    start = perf_counter()
    times, cameras, images, targets, future_truth = render_case(seed, case)
    assets, records = {}, [[], []]
    schedule = sorted((float(t), i, j) for i, ts in enumerate(times) for j, t in enumerate(ts))
    latest, events, detection_times, detection_cpu, fit_times = [None, None], [], [], [], []
    rngs = [np.random.default_rng([seed, case, i + 500]) for i in range(2)]
    for t, camera, index in schedule:
        calibration = cameras[camera]
        image = degrade(images[camera][index], mode, rngs[camera])
        wall, cpu = perf_counter(), process_time()
        observation = frame_to_bearing(
            image, 1 + t - calibration.observer.clock_offset_s, calibration
        )
        cpu_ms, wall_ms = (process_time() - cpu) * 1000, (perf_counter() - wall) * 1000
        detection_times.append(wall_ms)
        detection_cpu.append(cpu_ms)
        records[camera].append(observation)
        latest[camera] = index
        assets[(camera, index, False)] = png(image)
        r, g, b = image.astype(np.float32).transpose(2, 0, 1)
        mask = (r > 100) & (g > 30) & (r > 1.4 * g) & (g > 1.4 * b)
        assets[(camera, index, True)] = png((mask * 255).astype(np.uint8))
        streams = [solver_stream(records[i]) for i in range(2)]
        event = dict(
            time_s=t,
            camera=camera,
            frame=index,
            latest=list(latest),
            detection=asdict(observation.detection),
            bearing_row=observation.row,
            detection_wall_ms=wall_ms,
            detection_cpu_ms=cpu_ms,
            retained=[len(s) for s in streams],
            fit_wall_ms=None,
            fit_cpu_ms=None,
            solver_status='waiting_for_detections',
            error=None,
            forecast=None,
            forecast_error_m=None,
            paths=[[], []],
            centers=[None, None],
            solved_path_world=[],
        )
        for i in range(2):
            if records[i]:
                event['centers'][i] = records[i][-1].detection.center
        if min(map(len, streams)) >= 2:
            wall, cpu = perf_counter(), process_time()
            try:
                fit = estimate(
                    streams,
                    [c.observer for c in cameras],
                    angular_sigma_rad=0.0015,
                    spin_sigma_rad_s=100.0,
                )
                event.update(
                    fit_cpu_ms=(process_time() - cpu) * 1000,
                    fit_wall_ms=(perf_counter() - wall) * 1000,
                    solver_status=fit.status,
                )
                # Prediction/display/scoring are outside measured solver time.
                forecast = fit.predict([1.45])[0]
                if not np.isfinite(forecast).all():
                    raise ValueError('nonfinite forecast')
                event['forecast'] = forecast.tolist()
                if mode not in ('blank', 'distractor_only'):
                    event['forecast_error_m'] = float(np.linalg.norm(forecast - future_truth))
                path = fit.predict(np.linspace(fit.epoch, 1.45, 61))
                event['solved_path_world'] = path.tolist()
                event['paths'] = [project(path, c) for c in cameras]
            except (ValueError, RuntimeError, np.linalg.LinAlgError) as exc:
                event.update(
                    fit_cpu_ms=(process_time() - cpu) * 1000,
                    fit_wall_ms=(perf_counter() - wall) * 1000,
                    solver_status='fit_failed',
                    error=str(exc),
                )
            fit_times.append(event['fit_wall_ms'])
        events.append(event)
    views, truth_path = overview_frames(seed, case, events)
    for i, image in enumerate(views):
        assets[(2, i, False)] = png(image)
    calibrations = [
        dict(
            width=c.width,
            height=c.height,
            fx=c.fx,
            fy=c.fy,
            cx=c.cx,
            cy=c.cy,
            distortion=c.distortion,
            position=c.observer.position.tolist(),
            rotation_to_world=c.observer.rotation_to_world.tolist(),
            clock_offset_s=c.observer.clock_offset_s,
        )
        for c in cameras
    ]
    result = dict(
        settings=dict(seed=seed, case=case, mode=mode),
        flight=flight_info(seed, case),
        events=events,
        calibration=calibrations,
        modes=list(MODES),
        scene=dict(
            table_length_m=2.74,
            table_width_m=1.525,
            table_surface_z_m=0.0,
            floor_z_m=-0.76,
            net_height_m=0.1525,
            camera_side='+X',
            direction='incoming' if case % 2 == 0 else 'outgoing',
            overview_truth_path=truth_path,
            note='Incoming and outgoing are separate free flights, not a racket strike. Yellow full actual path is diagnostic, never solver input. Cyan is the current RGB-derived fit; unstable early fits may be off-screen.',
        ),
        capture=dict(
            fps_per_camera=30,
            phase_s=0.007,
            jitter_s=0.0005,
            drop_probability=0.1,
            window_s=0.3,
            forecast_s=0.45,
        ),
        summary=dict(
            frames=len(events),
            detection_wall_ms=summary(detection_times),
            detection_cpu_ms=summary(detection_cpu),
            fit_wall_ms=summary(fit_times),
            generation_wall_s=perf_counter() - start,
        ),
        note='Offline native RGB capture and per-arrival prefix fits, then buffered replay. No pacing/deadline/queue simulation. Timings exclude capture, rendering, PNG encoding, prediction, overlays and network. CPU is process-wide; wall includes scheduling. Known calibration, positive clock origin +1 s. No real-camera or hard-real-time claim.',
    )
    return result, assets


class Demo:
    def __init__(self):
        self.lock = RLock()
        self.batch = None
        self.assets = {}
        self.revision = 0

    def generate(self, seed, case, mode):
        with self.lock:
            batch, assets = make_batch(seed, case, mode)
            self.revision += 1
            batch['revision'] = self.revision
            self.batch, self.assets = batch, assets
            return batch


def handler(demo, page_asset='rgb_demo.html', generate_query=None):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, status, body, content_type):
            try:
                self.send_response(status)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Content-Type-Options', 'nosniff')
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                # Navigation/reload may abandon a long response. There is no
                # client left to receive a second (500) response.
                self.close_connection = True

        def do_GET(self):
            url = urlsplit(self.path)
            query = parse_qs(url.query)
            try:
                if url.path == '/':
                    self.send(
                        200,
                        files('ping_pong_sim.data').joinpath('web', page_asset).read_bytes(),
                        'text/html; charset=utf-8',
                    )
                elif url.path == '/health':
                    self.send(200, b'ok', 'text/plain')
                elif url.path == '/generate':
                    if generate_query is None:
                        batch = demo.generate(
                            int(query.get('seed', ['20261207'])[0]),
                            int(query.get('case', ['0'])[0]),
                            query.get('mode', ['clean'])[0],
                        )
                    else:
                        batch = generate_query(demo, query)
                    self.send(200, json.dumps(batch, allow_nan=False).encode(), 'application/json')
                elif url.path == '/batch':
                    with demo.lock:
                        if demo.batch is None:
                            self.send(404, b'generate a case first', 'text/plain')
                            return
                        self.send(
                            200,
                            json.dumps(demo.batch, allow_nan=False).encode(),
                            'application/json',
                        )
                elif url.path == '/frame':
                    with demo.lock:
                        revision = int(query.get('revision', ['-1'])[0])
                        if revision != demo.revision:
                            self.send(409, b'case changed; regenerate viewer', 'text/plain')
                            return
                        key = (
                            int(query.get('camera', ['-1'])[0]),
                            int(query.get('index', ['-1'])[0]),
                            query.get('mask', ['0'])[0] == '1',
                        )
                        body = demo.assets.get(key)
                        self.send(
                            404 if body is None else 200,
                            b'frame not found' if body is None else body,
                            'text/plain' if body is None else 'image/png',
                        )
                else:
                    self.send(404, b'not found', 'text/plain')
            except (ValueError, OverflowError) as exc:
                self.send(400, str(exc).encode(), 'text/plain')
            except Exception as exc:
                self.send(500, (type(exc).__name__ + ': ' + str(exc)).encode(), 'text/plain')

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    server = ThreadingHTTPServer((args.host, args.port), handler(Demo()))
    print(f'RGB demo http://{args.host}:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
