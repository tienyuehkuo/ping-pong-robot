"""A live controller's notes to a viewer. Needs no Gazebo."""

import socket
from time import perf_counter
from types import SimpleNamespace

from ping_pong_sim.experiments.gazebo.belief_feed import BeliefFeed
from ping_pong_sim.experiments.gazebo.table_client import robot_cameras
from ping_pong_sim.simulation.message_link import MessageLink


def observation(number):
    return dict(
        id=f'0:{number}',
        camera=0,
        capture_s=number / 60,
        available_s=1.0,
        observation=dict(row=(1.2, 0.3, 1.0)),
    )


def controller():
    """The parts of a controller that the feed reads."""
    return SimpleNamespace(
        observations=[
            dict(
                id='0:1',
                camera=0,
                capture_s=0.1,
                available_s=0.12,
                observation=dict(row=(1.2, 0.3, 1.1)),
            )
        ],
        legs=[],
        active=None,
        trace=[],
    )


def received(connection):
    link = MessageLink(connection)
    notes = []
    while (message := link.receive()) is not None:
        notes.append(message[0])
    return notes


def test_each_belief_is_sent_once():
    with socket.create_server(('127.0.0.1', 0)) as server:
        feed = BeliefFeed(1, robot_cameras(1), *server.getsockname())
        connection, _ = server.accept()
        peer = controller()
        feed.update(peer, 0.12)
        estimate = dict(
            observation_version=1,
            result=dict(
                curve_times_s=[0.0, 0.5],
                incoming_state=dict(position=[0, 0, 0.3]),
                receive=None,
                table_hit=None,
                _fit=object(),
            ),
        )
        leg = dict(turn=0, origin_s=0.05, target=dict(x=1), estimates=[], commitment=None)
        peer.legs, peer.active = [leg], leg
        feed.update(peer, 0.14)
        leg['estimates'].append(estimate)
        peer.trace.append(dict(stage='estimation', version=1, start_s=0.13))
        feed.update(peer, 0.16)
        feed.update(peer, 0.18)
        peer.active = None
        feed.update(peer, 0.2)
        feed.update(peer, 0.22)
        feed.finish(0.3)
        with connection:
            notes = received(connection)
    kinds = [note['kind'] for note in notes]
    assert kinds == ['start', 'measured', 'flight', 'estimate', 'given_up', 'end']
    assert notes[1]['row'] == [1.2, 0.3, 1.1]
    assert notes[3]['started_s'] == 0.13
    assert set(notes[3]['result']) == {'curve_times_s', 'incoming_state', 'receive', 'table_hit'}


def test_a_picture_processed_after_many_newer_ones_is_still_sent():
    with socket.create_server(('127.0.0.1', 0)) as server:
        feed = BeliefFeed(1, robot_cameras(1), *server.getsockname())
        connection, _ = server.accept()
        peer = controller()
        peer.observations = []
        for number in range(1, 41):
            peer.observations.append(observation(number))
            feed.update(peer, 1.0)
        # The controller keeps its history in capture order, so a late picture goes first.
        peer.observations.insert(0, observation(0))
        feed.update(peer, 1.0)
        feed.finish(1.1)
        with connection:
            sent = [note['id'] for note in received(connection) if note['kind'] == 'measured']
    assert sent == [f'0:{number}' for number in [*range(1, 41), 0]]


def test_a_controller_plays_on_without_a_viewer():
    with socket.create_server(('127.0.0.1', 0)) as server:
        address = server.getsockname()
    feed = BeliefFeed(1, robot_cameras(1), *address)
    feed.sender.join(5)
    assert not feed.open
    feed.update(controller(), 0.1)
    feed.finish(0.2)


def test_a_viewer_that_stops_reading_never_holds_up_the_controller():
    with socket.create_server(('127.0.0.1', 0)) as server:
        feed = BeliefFeed(1, robot_cameras(1), *server.getsockname())
        connection, _ = server.accept()
        with connection:
            began = perf_counter()
            for step in range(200):
                feed.racket(dict(kind='swing', filler='x' * 100_000), step / 100)
            assert perf_counter() - began < 0.5
            feed.sender.join(10)
            assert not feed.open
