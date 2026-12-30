"""Send copies of a table's camera pictures to people who are watching.

Watching only looks: nothing a watcher sends is read. A slow watcher skips pictures and
never makes the table wait. Controllers do not use this; they receive every picture.
"""

import threading

from ping_pong_sim.simulation.message_link import MessageLink

PORT = 5556


class _Watcher:
    def __init__(self, connection):
        self.link = MessageLink(connection)
        self.newest = {}
        self.changed = threading.Condition()

    def show(self, view, picture):
        with self.changed:
            self.newest[view] = picture
            self.changed.notify()

    def send_newest(self):
        """Send pictures until the watcher leaves."""
        while True:
            with self.changed:
                self.changed.wait_for(lambda: self.newest)
                pictures, self.newest = self.newest, {}
            for record, data in pictures.values():
                self.link.send(record, data)


class PictureFeed:
    """Accept watchers on a listening socket and show them each offered picture."""

    def __init__(self, server):
        self.server = server
        self.watchers = []
        threading.Thread(target=self._welcome, daemon=True).start()

    def _welcome(self):
        while True:
            try:
                connection, _ = self.server.accept()
            except OSError:
                return
            watcher = _Watcher(connection)
            self.watchers = [*self.watchers, watcher]
            threading.Thread(target=self._serve, args=(watcher,), daemon=True).start()

    def _serve(self, watcher):
        try:
            watcher.send_newest()
        except OSError:
            self.watchers = [w for w in self.watchers if w is not watcher]
            watcher.link.connection.close()

    def offer(self, side, width, height, data):
        """Show a picture of the robot on this side. Returns at once."""
        for watcher in self.watchers:
            watcher.show(side, (dict(side=side, width=width, height=height), data))
