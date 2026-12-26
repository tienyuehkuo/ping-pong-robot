"""Tell a viewer what a live controller believes. Display only; nothing comes back.

Everything here is read from the controller itself, which never knows the true ball while
it plays. A missing or slow viewer never holds up the controller.
"""

from contextlib import suppress
from queue import SimpleQueue
import socket
import threading

from ping_pong_sim.simulation.message_link import MessageLink

HOST, PORT = 'gazebo-view', 5557
CONNECT_LIMIT_S = 2.0
SEND_LIMIT_S = 1.0


def estimate_summary(result):
    """The part of an estimate that is needed to draw it."""
    receive, table_hit = result.get('receive'), result.get('table_hit')
    correction = (receive or {}).get('correction') or {}
    return dict(
        curve_times_s=list(result.get('curve_times_s') or [])[-1:],
        incoming_state=result.get('incoming_state'),
        receive=None
        if receive is None
        else dict(
            {key: receive[key] for key in ('state', 'bounce_time_s', 'valid_until_s')},
            correction=dict(observations=correction.get('observations')),
        ),
        table_hit=None
        if table_hit is None
        else {key: table_hit.get(key) for key in ('pre_capture_times_s', 'segment', 'window_s')},
    )


class BeliefFeed:
    """Queue short notes in the controller's thread; another thread sends them."""

    def __init__(self, side, cameras, host=HOST, port=PORT):
        self.notes = SimpleQueue()
        self.open = True
        self.sent_pictures = set()
        self.flight, self.estimates, self.gave_up = None, 0, False
        views = [
            dict(
                position=camera.observer.position.tolist(),
                rotation_to_world=camera.observer.rotation_to_world.tolist(),
            )
            for camera in cameras
        ]
        self._note('start', 0.0, side=side, cameras=views)
        self.sender = threading.Thread(target=self._send, args=((host, port),), daemon=True)
        self.sender.start()

    def _note(self, kind, now, **values):
        if self.open:
            self.notes.put(dict(kind=kind, now_s=now, **values))

    def _send(self, address):
        with suppress(OSError), socket.create_connection(address, CONNECT_LIMIT_S) as connection:
            connection.settimeout(SEND_LIMIT_S)
            link = MessageLink(connection)
            while (note := self.notes.get()) is not None:
                link.send(note)
        self.open = False

    def update(self, peer, now):
        """Note what has changed since the last call."""
        if not self.open:
            return
        # The history is in capture order, so a late picture can appear anywhere in it.
        has_new = len(peer.observations) > len(self.sent_pictures)
        for observation in peer.observations if has_new else ():
            if observation['id'] not in self.sent_pictures:
                self.sent_pictures.add(observation['id'])
                row = observation['observation']['row']
                self._note(
                    'measured',
                    now,
                    id=observation['id'],
                    camera=observation['camera'],
                    capture_s=observation['capture_s'],
                    available_s=observation['available_s'],
                    row=None if row is None else [float(value) for value in row],
                )
        if not peer.legs:
            return
        leg = peer.legs[-1]
        if leg['turn'] != self.flight:
            self.flight, self.estimates, self.gave_up = leg['turn'], 0, False
            self._note('flight', now, origin_s=leg['origin_s'], target=leg['target'])
        for estimate in leg['estimates'][self.estimates :]:
            started_s = next(
                job['start_s']
                for job in reversed(peer.trace)
                if job['stage'] == 'estimation'
                and job['version'] == estimate['observation_version']
            )
            self._note(
                'estimate', now, started_s=started_s, result=estimate_summary(estimate['result'])
            )
        self.estimates = len(leg['estimates'])
        if peer.active is None and leg['commitment'] is None and not self.gave_up:
            self.gave_up = True
            self._note('given_up', now)

    def racket(self, command, now):
        """Note a command exactly as it was sent to the racket."""
        self._note('racket', now, command=command)

    def finish(self, now):
        self._note('end', now)
        self.notes.put(None)
        self.sender.join(SEND_LIMIT_S)
