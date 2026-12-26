"""Hand each camera's newest picture from ROS to however many web pages are watching."""

from contextlib import contextmanager
import threading


class LivePicture:
    """The newest picture of one camera. A slow page skips pictures; nobody waits for it."""

    def __init__(self):
        self._changed = threading.Condition()
        self._newest = None
        self._watchers = 0

    @property
    def watched(self):
        return self._watchers > 0

    def show(self, picture):
        with self._changed:
            self._newest = picture
            self._changed.notify_all()

    @contextmanager
    def watch(self):
        """Gives a function that waits for a picture this watcher has not had yet.

        It returns None if there is no new one within the given number of seconds.
        """
        with self._changed:
            if not self._watchers:
                # Whatever is left from the last time somebody watched is not live.
                self._newest = None
            self._watchers += 1
        seen = None

        def next_picture(wait_s):
            nonlocal seen
            with self._changed:
                fresh = self._changed.wait_for(
                    lambda: self._newest is not None and self._newest is not seen, wait_s
                )
                if not fresh:
                    return None
                seen = self._newest
                return seen

        try:
            yield next_picture
        finally:
            with self._changed:
                self._watchers -= 1
