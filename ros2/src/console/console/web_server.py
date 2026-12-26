"""Serve the console's page and stream the live pictures to it. Knows nothing about ROS."""

from contextlib import suppress
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
import select
import socket
import struct

PAGE = files('console').joinpath('web/console.html')
# Before each picture: when it was taken (seconds, nanoseconds) and its size in bytes.
PICTURE_HEADER = struct.Struct('!III')
CHECK_PAGE_S = 1.0


def web_server(host, port, pictures):
    """A server for the given LivePictures, by camera name. The caller runs and closes it."""

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            folder, _, camera = self.path.removeprefix('/').partition('/')
            if self.path == '/':
                self.send_page()
            elif folder == 'pictures' and camera in pictures:
                self.stream(pictures[camera])
            else:
                self.send_error(404)

        def send_page(self):
            body = PAGE.read_bytes()
            self.send_response(200)
            self.send_header('Content-Type', 'text/html')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def stream(self, live_picture):
            """Send pictures until the page closes."""
            self.send_response(200)
            self.send_header('Content-Type', 'application/octet-stream')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            with suppress(OSError), live_picture.watch() as next_picture:
                while not self.page_closed():
                    if (picture := next_picture(CHECK_PAGE_S)) is not None:
                        (seconds, nanoseconds), jpeg = picture
                        header = PICTURE_HEADER.pack(seconds, nanoseconds, len(jpeg))
                        self.wfile.write(header + jpeg)

        def page_closed(self):
            readable = select.select([self.connection], [], [], 0)[0]
            return bool(readable) and not self.connection.recv(1, socket.MSG_PEEK)

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    return server
