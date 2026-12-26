"""Watch a live Gazebo rally in a browser, through one camera of each robot.

The page shows copies of pictures that the table has already drawn for the robots. The
table sends them only while a page is open, and nothing is sent back to the game.
"""

import argparse
from contextlib import suppress
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import select
import socket
import threading

from PIL import Image

from ping_pong_sim.simulation.message_link import MessageLink
from ping_pong_sim.simulation.picture_feed import PORT as FEED_PORT

RETRY_S = 0.5
CHECK_PAGE_S = 1.0
JPEG_QUALITY = 80
VIEWS = {'/robot/1': 1, '/robot/-1': -1}
PAGE = b"""<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Live Gazebo rally</title>
<style>
body { margin: 0; min-height: 100vh; background: #111; color: #999; font: 16px system-ui;
  display: flex; flex-wrap: wrap; gap: 8px; align-content: center; justify-content: center }
div { position: relative; flex: 1 1 480px; max-width: 960px; aspect-ratio: 4 / 3; background: #1a1a1a }
p { position: absolute; inset: 0; margin: 0; display: grid; place-content: center }
img { position: absolute; width: 100%; height: 100% }
@media (max-aspect-ratio: 1/1) { div { flex-basis: 100%; max-width: calc(66vh - 6px) } }
</style>
<div><p>Waiting for a rally</p><img src="/robot/1" alt=""></div>
<div><p>Waiting for a rally</p><img src="/robot/-1" alt=""></div>
</html>
"""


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


def handler(views):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path in VIEWS:
                self._stream(VIEWS[self.path])
            elif self.path in ('/', '/health'):
                self._reply(*((PAGE, 'text/html') if self.path == '/' else (b'ok', 'text/plain')))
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
    server = ThreadingHTTPServer((args.host, args.port), handler(LiveViews(args.table, FEED_PORT)))
    server.daemon_threads = True
    print(f'Watch the Gazebo rally on port {args.port}', flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
