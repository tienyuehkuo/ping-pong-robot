"""Watch a live Gazebo rally in a browser, through what each controller believes.

Each controller sends notes about its own measurements, estimates and plans. The page can
also show copies of pictures the table has already drawn for the robots; the table sends
them only while they are shown. Nothing is sent back to the game.
"""

import argparse
from contextlib import suppress
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from io import BytesIO
import json
import select
import socket
import threading
import time

from PIL import Image

from ping_pong_sim.demos.controller_minds import ControllerMind
from ping_pong_sim.simulation.message_link import MessageLink
from ping_pong_sim.simulation.picture_feed import PORT as FEED_PORT

BELIEF_PORT = 5557
RETRY_S = 0.5
CHECK_PAGE_S = 1.0
JPEG_QUALITY = 80
VIEWS = {'/robot/1': 1, '/robot/-1': -1}
PAGE = files('ping_pong_sim.data').joinpath('web/gazebo_view.html')
# The page draws smoothly between messages, so more of them would add nothing.
MESSAGE_EVERY_S = 1 / 30


def jpeg(record, data):
    picture = Image.frombytes('RGB', (record['width'], record['height']), data)
    packed = BytesIO()
    picture.save(packed, 'JPEG', quality=JPEG_QUALITY)
    return packed.getvalue()


class LiveViews:
    """The newest picture of each robot, received only while a page shows them."""

    def __init__(self, host, port):
        self.address = host, port
        self.changed = threading.Condition()
        self.newest = {}
        self.pages = 0
        self.receiving = False
        self.table = None

    def _receive(self):
        """Follow one game after another until every page is closed."""
        while True:
            with self.changed:
                if not self.pages:
                    self.receiving = False
                    return
            with suppress(OSError), socket.create_connection(self.address, RETRY_S) as table:
                self._follow(table)
            with self.changed:
                self.changed.wait_for(lambda: not self.pages, RETRY_S)

    def _follow(self, table):
        table.settimeout(None)
        with self.changed:
            if not self.pages:
                return
            self.table = table
        link = MessageLink(table)
        while (message := link.receive()) is not None:
            record, data = message
            picture = jpeg(record, data)
            with self.changed:
                self.newest[record['side']] = picture
                self.changed.notify_all()

    def pictures(self, side):
        """Each new picture of one robot, skipping any that come too fast.

        Without a new one, this repeats the last picture, or None, about once a second.
        """
        with self.changed:
            self.pages += 1
            if not self.receiving:
                self.receiving = True
                threading.Thread(target=self._receive, daemon=True).start()
        shown = None
        try:
            while True:
                with self.changed:
                    self.changed.wait_for(lambda: self.newest.get(side) is not shown, CHECK_PAGE_S)
                    shown = self.newest.get(side)
                yield shown
        finally:
            with self.changed:
                self.pages -= 1
                self.changed.notify_all()
                if not self.pages and self.table is not None:
                    # Between games the receiver waits for the table; this wakes it up.
                    with suppress(OSError):
                        self.table.shutdown(socket.SHUT_RDWR)


class LiveMinds:
    """The newest beliefs of each controller that has connected."""

    def __init__(self, server):
        self.server = server
        self.changed = threading.Condition()
        self.minds, self.versions = {}, {}
        threading.Thread(target=self._welcome, daemon=True).start()

    def _welcome(self):
        while True:
            try:
                connection, _ = self.server.accept()
            except OSError:
                return
            threading.Thread(target=self._listen, args=(connection,), daemon=True).start()

    def _listen(self, connection):
        mind = None
        with suppress(OSError), connection:
            link = MessageLink(connection)
            while (message := link.receive()) is not None:
                note, _ = message
                with self.changed:
                    if note['kind'] == 'start':
                        mind = self.minds[note['side']] = ControllerMind(
                            note['side'], note['cameras']
                        )
                    else:
                        mind.hear(note)
                    self.versions[mind.side] = self.versions.get(mind.side, 0) + 1
                    self.changed.notify_all()

    def messages(self):
        """What to draw for each controller that changed, or None about once a second."""
        shown = {}
        while True:
            with self.changed:
                self.changed.wait_for(lambda: self.versions != shown, CHECK_PAGE_S)
                changed = [side for side, v in self.versions.items() if shown.get(side) != v]
                shown = dict(self.versions)
                pictures = [self.minds[side].picture() for side in changed]
            yield from pictures or [None]
            time.sleep(MESSAGE_EVERY_S)


def handler(views, minds):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path in VIEWS:
                self._stream(VIEWS[self.path])
            elif self.path in ('/', '/health'):
                page = self.path == '/'
                body = PAGE.read_bytes() if page else b'ok'
                self._reply(body, 'text/html' if page else 'text/plain')
            elif self.path == '/minds':
                self._tell_minds()
            else:
                self.send_error(404)

        def _reply(self, body, kind):
            self.send_response(200)
            self.send_header('Content-Type', kind)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _page_closed(self):
            readable = select.select([self.connection], [], [], 0)[0]
            return bool(readable) and not self.connection.recv(1, socket.MSG_PEEK)

        def _tell_minds(self):
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            with suppress(OSError):
                for picture in minds.messages():
                    if self._page_closed():
                        break
                    if picture is not None:
                        self.wfile.write(b'data: %s\n\n' % json.dumps(picture).encode())

        def _stream(self, side):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=picture')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            pictures = views.pictures(side)
            with suppress(OSError):
                self.wfile.write(b'--picture\r\n')
                for picture in pictures:
                    if self._page_closed():
                        break
                    if picture is not None:
                        # The closing line makes the browser show this picture at once.
                        self.wfile.write(
                            b'Content-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(picture)
                            + picture
                            + b'\r\n--picture\r\n'
                        )
            pictures.close()

        def log_message(self, *_):
            pass

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8777)
    parser.add_argument('--table', default='gazebo-table', help='host name of the Gazebo table')
    args = parser.parse_args()
    minds = LiveMinds(socket.create_server((args.host, BELIEF_PORT)))
    views = LiveViews(args.table, FEED_PORT)
    server = ThreadingHTTPServer((args.host, args.port), handler(views, minds))
    server.daemon_threads = True
    print(f'Watch the Gazebo rally on port {args.port}', flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
