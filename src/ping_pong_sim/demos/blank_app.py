"""Empty default demo; the deprecated lab remains a separate launcher."""

import argparse
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import urlsplit


class BlankDemoHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        path = urlsplit(self.path).path
        if path == '/':
            status, body, content_type = (
                200,
                b'<!doctype html><html><head><title></title></head><body></body></html>',
                'text/html; charset=utf-8',
            )
        elif path == '/health':
            status, body, content_type = 200, b'ok', 'text/plain; charset=utf-8'
        else:
            status, body, content_type = 404, b'', 'text/plain; charset=utf-8'
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    server = HTTPServer((args.host, args.port), BlankDemoHandler)
    print(f'Blank demo http://{args.host}:{server.server_port}', flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()


if __name__ == '__main__':
    main()
