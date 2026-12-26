"""Serve the console's page and stream the cameras' news to it. Knows nothing about ROS."""

from contextlib import suppress
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
import json
import select
import socket
import struct

PAGE = files('console').joinpath('web/console.html')
# Each message is a JSON record, then the bytes of a picture if it is one. Their sizes come first.
SIZES = struct.Struct('!II')
CHECK_PAGE_S = 1.0


def message(record, picture=b''):
    text = json.dumps(record).encode()
    return SIZES.pack(len(text), len(picture)) + text + picture


def web_server(host, port, feeds):
    """A server for the given LiveFeeds, by camera name. The caller runs and closes it."""

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            folder, _, camera = self.path.removeprefix('/').partition('/')
            if self.path == '/':
                self.send_page()
            elif folder == 'cameras' and camera in feeds:
                self.stream(feeds[camera])
            else:
                self.send_error(404)

        def send_page(self):
            body = PAGE.read_bytes()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def stream(self, feed):
            """Send news until the page closes."""
            self.send_response(200)
            self.send_header('Content-Type', 'application/octet-stream')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            with suppress(OSError), feed.watch() as watcher:
                while not self.page_closed():
                    answers, picture = watcher.news(CHECK_PAGE_S)
                    for answer in answers:
                        self.wfile.write(message(answer))
                    if picture is not None:
                        self.wfile.write(message(*picture))

        def page_closed(self):
            readable = select.select([self.connection], [], [], 0)[0]
            return bool(readable) and not self.connection.recv(1, socket.MSG_PEEK)

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    return server
