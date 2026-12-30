"""Hand news from ROS to however many web pages are watching."""

from collections import deque
from contextlib import contextmanager
import threading

# The page can show this many sight lines, so older answers would be of no use to it.
LONGEST_HISTORY = 100


class Watcher:
    """What one page has not been sent yet."""

    def __init__(self, changed):
        self._changed = changed
        self.answers = deque(maxlen=LONGEST_HISTORY)
        self.picture = None

    def news(self, wait_s):
        """Every new answer, and the newest picture or None. Waits until there is something."""
        with self._changed:
            self._changed.wait_for(lambda: self.answers or self.picture is not None, wait_s)
            answers, picture = list(self.answers), self.picture
            self.answers.clear()
            self.picture = None
            return answers, picture


class LiveFeed:
    """The pictures and answers of one source, such as a camera. Nobody ever waits for a slow page.

    Such a page skips pictures. It still gets every answer, as each one adds to the history.
    """

    def __init__(self):
        self._changed = threading.Condition()
        self._watchers = []
        self._lasting = None

    @property
    def watchers(self):
        return len(self._watchers)

    def show(self, picture):
        with self._changed:
            for watcher in self._watchers:
                watcher.picture = picture
            self._changed.notify_all()

    def tell(self, answer):
        with self._changed:
            for watcher in self._watchers:
                watcher.answers.append(answer)
            self._changed.notify_all()

    def tell_lasting(self, answer):
        """Like tell, but pages that open later get it too, until a newer one replaces it."""
        with self._changed:
            self._lasting = answer
            self.tell(answer)

    @contextmanager
    def watch(self):
        watcher = Watcher(self._changed)
        with self._changed:
            self._watchers.append(watcher)
            if self._lasting is not None:
                watcher.answers.append(self._lasting)
        try:
            yield watcher
        finally:
            with self._changed:
                self._watchers.remove(watcher)
