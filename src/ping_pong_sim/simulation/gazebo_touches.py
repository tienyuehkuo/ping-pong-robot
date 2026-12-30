"""Note what touched the ball and the table in Gazebo. Runs inside the simulator.

The notes are only for judging afterwards. No controller may see them.
"""

from collections import deque

from ping_pong_sim.simulation.gazebo_world import TOUCH_TOPICS

SAME_TOUCH_S = 0.02  # Reports of the same two things within this time belong to one touch.


def thing(collision):
    """What a Gazebo collision belongs to: `racket`, or else the name of its model."""
    model, *parts = collision.split('::')
    return 'racket' if any('racket' in part for part in parts) else model


class Touches:
    """Turn one report per simulation step into one note per touch."""

    def __init__(self):
        self.reports = deque()  # Gazebo reports from a thread of its own.
        self.notes = []
        self.last = {}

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

    def take(self, since_s):
        """Hand over the touches that lasted until `since_s` or came later, and start afresh."""
        while self.reports:
            self._note(*self.reports.popleft())
        taken = [note for note in self.notes if note['end'] >= since_s]
        self.notes, self.last = [], {}
        return taken

    def _note(self, now, pair, place):
        note = self.last.get(pair)
        if note is None or now - note['end'] > SAME_TOUCH_S:
            note = dict(things=pair, start=now, end=now, place=place)
            self.last[pair] = note
            self.notes.append(note)
        note['end'] = max(note['end'], now)
