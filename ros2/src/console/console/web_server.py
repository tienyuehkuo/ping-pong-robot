"""Serve the console's page and stream the news to it. Knows nothing about ROS."""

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
LONGEST_ORDER = 10_000  # bytes


def message(record, picture=b''):
    text = json.dumps(record).encode()
    return SIZES.pack(len(text), len(picture)) + text + picture


def web_server(host, port, feeds, orders):
    """A server for the given LiveFeeds, by address. The caller runs and closes it.

    Orders are what a page can ask for: functions by address. Each takes the JSON that the page
    sent, and raises ValueError if it makes no sense.
    """

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == '/':
                self.send_page()
            elif self.path in feeds:
                self.stream(feeds[self.path])
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path not in orders:
                self.send_error(404)
                return
            # Browsers let no other website send this type here, so only our own page can.
            if self.headers.get_content_type() != 'application/json':
                self.send_error(415)
                return
            try:
                length = int(self.headers.get('Content-Length', 0))
                if not 0 <= length <= LONGEST_ORDER:
                    raise ValueError('too long')
                orders[self.path](json.loads(self.rfile.read(length)))
            except ValueError:
                self.send_error(400)
                return
            self.send_response(204)
            self.end_headers()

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
