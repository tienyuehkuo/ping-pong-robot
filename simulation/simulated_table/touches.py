"""Note what touched the ball and the table in Gazebo. Runs inside the simulator.

The notes are for judging, and for knowing when a rally is over. No controller may see them.
"""

from collections import deque
import math

from simulated_table.world import TOUCH_TOPICS

SAME_TOUCH_S = 0.02  # Reports of the same two things within this time belong to one touch.
LONGEST_FLIGHT_S = 3.0  # Longer without a new touch, and the ball is stuck somewhere.


def thing(collision):
    """What a Gazebo collision belongs to: `racket`, `net`, or else the name of its model."""
    model, *parts = collision.split('::')
    if model == 'net_top':
        return 'net'
    return 'racket' if any('racket' in part for part in parts) else model


class Touches:
    """Turn one report per simulation step into one note per touch."""

    def __init__(self):
        self.reports = deque()  # Gazebo reports from a thread of its own.
        self.notes = []
        self.last = {}
        self.start_rally(math.inf)

    def connect(self):
        from gz.transport import Node

        self.node = Node()
        self.listen_to('table')

    def listen_to(self, name):
        from gz.msgs.contacts_pb2 import Contacts

        self.ignore(name)  # Listening twice would bring every report twice.
        if not self.node.subscribe(Contacts, TOUCH_TOPICS[name], self._receive):
            raise RuntimeError(f'cannot listen to {TOUCH_TOPICS[name]}')

    def ignore(self, name):
        self.node.unsubscribe(TOUCH_TOPICS[name])

    def _receive(self, message):
        now = message.header.stamp.sec + message.header.stamp.nsec * 1e-9
        for contact in message.contact:
            pair = sorted((thing(contact.collision1.name), thing(contact.collision2.name)))
            place = contact.position[0]
            self.reports.append((now, tuple(pair), (place.x, place.y, place.z)))

    def start_rally(self, served_at):
        self.served_at = self.newest = served_at
        self.last_x = 0.0  # Where along the table the ball was touched last, except by the net.
        self.over = False

    def rally_is_over(self, now):
        """Whether the ball came down on the half where it was last, or nothing new touches it.

        So it is over when the ball bounces twice on one half, or on the half of whoever hit it.
        """
        self._read()
        return self.over or now - self.newest > LONGEST_FLIGHT_S

    def take(self, since_s):
        """Hand over the touches that lasted until `since_s` or came later, and start afresh."""
        self._read()
        taken = [note for note in self.notes if note['end'] >= since_s]
        self.notes, self.last = [], {}
        return taken

    def _read(self):
        while self.reports:
            self._note(*self.reports.popleft())

    def _note(self, now, pair, place):
        note = self.last.get(pair)
        if note is None or now - note['end'] > SAME_TOUCH_S:
            note = dict(things=pair, start=now, end=now, place=place)
            self.last[pair] = note
            self.notes.append(note)
            if 'ball' in pair and now >= self.served_at:
                self._follow_rally(now, pair, place[0])
        note['end'] = max(note['end'], now)

    def _follow_rally(self, now, pair, x):
        self.newest = now
        if 'net' in pair:
            return
        if 'table' in pair and x * self.last_x > 0:
            self.over = True
        self.last_x = x
