"""Active project demo; the deprecated lab remains a separate launcher."""

import argparse
from http.server import BaseHTTPRequestHandler, HTTPServer
from importlib.resources import files
import json
from secrets import randbelow
from urllib.parse import parse_qs, urlsplit

from ping_pong_sim.demos.camera_views import camera_views
from ping_pong_sim.demos.lab_app import Lab, configuration
from ping_pong_sim.demos.rally_overlays import rally_overlays


def random_rally_configuration():
    from ping_pong_sim.simulation.table_scene import RECEIVE_FAMILIES

    config = configuration(
        dict(seed=[str(randbelow(2147480001))], case=[str(randbelow(2 * len(RECEIVE_FAMILIES)))]),
        physical=True,
    )
    config['playback_overlay_variants'] = True
    config['camera_pictures'] = True
    return config


def recording_metadata(batch):
    return dict(
        revision=batch['revision'],
        settings=batch['settings'],
        duration_s=batch['duration_s'],
        frame_times=[sample['time_s'] for sample in batch['samples']],
        controller_timelines=[
            dict(
                side=side,
                label=f'Controller {"+X" if side == 1 else "−X"}',
                intervals=batch.get('continuous_peers', {}).get(str(side), {}).get('trace', []),
            )
            for side in (1, -1)
        ],
        overlays=rally_overlays(batch),
        camera_views=camera_views(batch),
    )


def handler(lab=None):
    lab = lab if lab is not None else Lab(max_runs=1)

    class RallyDemoHandler(BaseHTTPRequestHandler):
        def send(self, status, body, content_type='application/json'):
            if not isinstance(body, bytes):
                body = json.dumps(body, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            url = urlsplit(self.path)
            if url.path == '/':
                html = files('ping_pong_sim.data').joinpath('web/minimal_rally.html').read_bytes()
                return self.send(200, html, 'text/html; charset=utf-8')
            if url.path == '/health':
                return self.send(200, b'ok', 'text/plain; charset=utf-8')
            if url.path == '/frame':
                query = parse_qs(url.query)
                try:
                    revision = query['revision'][0]
                    index = int(query['index'][0])
                    show_path = query.get('show_path', ['true'])[0]
                    show_target = query.get('show_target', ['true'])[0]
                    if show_path not in ('true', 'false') or show_target not in ('true', 'false'):
                        raise ValueError('invalid overlay visibility')
                    key = (2, index, False)
                    if (show_path, show_target) != ('true', 'true'):
                        key = (2, index, show_path == 'true', show_target == 'true')
                    image = lab.runs[revision]['assets'][key]
                except (KeyError, ValueError):
                    return self.send(404, b'', 'text/plain; charset=utf-8')
                return self.send(200, image, 'image/png')
            if url.path == '/camera':
                query = parse_qs(url.query)
                try:
                    run = lab.runs[query['revision'][0]]
                    image = run['assets'][('camera', query['id'][0])]
                except KeyError:
                    return self.send(404, b'', 'text/plain; charset=utf-8')
                return self.send(200, image, 'image/jpeg')
            return self.send(404, b'', 'text/plain; charset=utf-8')

        def do_POST(self):
            if self.path != '/generate':
                return self.send(404, b'', 'text/plain; charset=utf-8')
            if 'application/x-ndjson' in self.headers.get('Accept', ''):
                return self.stream_generation()
            try:
                batch = lab.generate('rally', random_rally_configuration())
                return self.send(200, recording_metadata(batch))
            except Exception as exc:
                return self.send(500, dict(error=f'{type(exc).__name__}: {exc}'))

        def stream_generation(self):
            self.send_response(200)
            self.send_header('Content-Type', 'application/x-ndjson; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'close')
            self.end_headers()
            self.close_connection = True
            connected = True

            def emit(message):
                nonlocal connected
                if not connected:
                    return
                try:
                    self.wfile.write(json.dumps(message, allow_nan=False).encode() + b'\n')
                    self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    connected = False

            emit(dict(event='progress', stage='starting'))
            try:
                batch = lab.generate(
                    'rally',
                    random_rally_configuration(),
                    progress=lambda state: emit(dict(event='progress', **state)),
                )
                emit(dict(event='complete', recording=recording_metadata(batch)))
            except Exception as exc:
                emit(dict(event='error', error=f'{type(exc).__name__}: {exc}'))

    return RallyDemoHandler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    server = HTTPServer((args.host, args.port), handler())
    print(f'Ping-Pong Robot demo http://{args.host}:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
