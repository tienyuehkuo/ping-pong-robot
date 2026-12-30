"""Two robots on one Gazebo table: everything around the simulator itself. Needs no Gazebo."""

from queue import SimpleQueue
import gc
import os
import socket
import threading

import numpy as np
import pytest

from ping_pong_sim.control.process_lanes import ProcessCallback, ProcessLanes
from ping_pong_sim.experiments.gazebo import rally
from ping_pong_sim.experiments.gazebo.live_robot import no_garbage_pauses
from ping_pong_sim.experiments.gazebo.rally import cpu_shares, landing_errors, score_rally
from ping_pong_sim.experiments.gazebo.table_client import GazeboTable, robot_cameras
from ping_pong_sim.simulation import gazebo_table
from ping_pong_sim.simulation.message_link import MessageLink
from ping_pong_sim.simulation.rally_world import RallyWorld


def contact(name, when, x, side=None):
    return dict(object=name, time_s=when, position=[x, 0.0, 0.02], side=side)


SERVE = contact('table', 0.3, 0.9)
FIRST_HIT = contact('racket', 0.5, 1.4, 1)
FIRST_LANDING = contact('table', 0.9, -0.9)
SECOND_HIT = contact('racket', 1.1, -1.4, -1)
SECOND_LANDING = contact('table', 1.5, 0.8)


@pytest.mark.parametrize(
    'contacts, returns, end, lost_by',
    [
        ([SERVE], 0, 'still playing', None),
        ([SERVE, contact('table', 0.6, 1.2)], 0, 'not hit, then second bounce', 1),
        ([SERVE, contact('floor', 0.9, 2.0)], 0, 'not hit, then floor', 1),
        ([SERVE, FIRST_HIT, contact('floor', 1.0, -2.0)], 0, 'hit, then floor', 1),
        ([SERVE, FIRST_HIT, contact('table', 0.6, 0.8)], 0, 'hit, then own table', 1),
        ([SERVE, FIRST_HIT, contact('racket', 0.8, -1.5, -1)], 0, 'hit, then racket', 1),
        ([SERVE, FIRST_HIT, FIRST_LANDING], 1, 'still playing', None),
        ([SERVE, FIRST_HIT, contact('net', 0.7, 0.0), FIRST_LANDING], 1, 'still playing', None),
        (
            [SERVE, FIRST_HIT, FIRST_LANDING, SECOND_HIT, contact('floor', 1.9, 2.0)],
            1,
            'hit, then floor',
            -1,
        ),
        (
            [SERVE, FIRST_HIT, FIRST_LANDING, SECOND_HIT, SECOND_LANDING]
            + [contact('floor', 2.0, 2.0)],
            2,
            'not hit, then floor',
            1,
        ),
        ([contact('table', 0.3, -0.9)], 0, 'bad serve', None),
    ],
)
def test_a_rally_ends_at_the_first_ball_that_is_not_returned(contacts, returns, end, lost_by):
    score = score_rally(contacts, receiver=1)
    assert (len(score['returns']), score['end'], score['lost_by']) == (returns, end, lost_by)


def test_each_landing_is_compared_with_the_target_of_its_own_swing():
    contacts = [SERVE, FIRST_HIT, FIRST_LANDING, SECOND_HIT, SECOND_LANDING]
    near, far = dict(x=-0.8, y=0.0), dict(x=0.5, y=0.4)
    runs = [
        dict(
            side=1,
            swings=[dict(hit_time_s=0.51, target=near), dict(hit_time_s=1.8, target=far)],
        ),
        dict(side=-1, swings=[dict(hit_time_s=1.1, target=far)]),
    ]
    errors = landing_errors(score_rally(contacts, receiver=1)['returns'], runs)
    assert errors == pytest.approx([0.1, 0.5])


def test_robots_never_share_a_processor():
    shares = cpu_shares(list(range(10)))
    assert not set(shares[1]) & set(shares[-1])
    assert len(shares[1]) == len(shares[-1]) == 3
    assert cpu_shares(list(range(4))) == {1: None, -1: None}


def absolute():
    return dict(estimation=abs, planning=abs)


@pytest.mark.skipif(not hasattr(os, 'sched_getaffinity'), reason='needs processor affinity')
def test_workers_share_all_processors_when_there_are_too_few_to_separate():
    everything = os.sched_getaffinity(0)
    if len(everything) < 3:
        pytest.skip('needs three processors')
    specs = {name: ProcessCallback(absolute, (), name) for name in absolute()}
    placed = {}
    for pin in (True, False):
        lanes = ProcessLanes(specs, pin=pin)
        try:
            placed[pin] = [os.sched_getaffinity(w['pid']) for w in lanes.workers.values()]
        finally:
            lanes.shutdown()
    assert [len(cpus) for cpus in placed[True]] == [1, 1]
    assert placed[False] == [everything, everything]


@pytest.mark.parametrize('cpus', [None, [0]])
def test_a_robot_without_its_own_processors_does_not_pin_its_workers(monkeypatch, cpus):
    chosen = {}
    monkeypatch.setattr(rally.os, 'sched_setaffinity', lambda *_: None, raising=False)
    monkeypatch.setattr(rally, 'GazeboTable', lambda request, host: request)
    monkeypatch.setattr(rally, 'play_live', lambda *_, **options: chosen.update(options))
    rally.play_side(1, cpus, seed=1, case=0, duration_s=1.0, host='', game='ours', arms=True)
    assert chosen['pin_workers'] is (cpus is not None)


def test_second_robot_has_its_own_cameras():
    for ours, rally in zip(robot_cameras(-1), RallyWorld(11, 0).cameras(-1)):
        assert ours.observer.position == pytest.approx(rally.observer.position)
        assert ours.observer.rotation_to_world == pytest.approx(rally.observer.rotation_to_world)


def test_racket_contacts_name_the_robot_that_hit():
    times = np.arange(6) * 0.01
    speeds = [-3.0, -3.0, 3.0, 3.0, -3.0, -3.0]
    path = [
        [t, x, 0, 0.3, v, 0, 0, 0, 0, 0] for t, x, v in zip(times, [-1.4] * 3 + [1.4] * 3, speeds)
    ]
    rackets = {1: [(1.4, 0, 0.3)] * 6, -1: [(-1.4, 0, 0.3)] * 6}
    found = gazebo_table.contacts(path, rackets)
    assert [(c['object'], c['side']) for c in found] == [('racket', -1), ('racket', 1)]


@pytest.fixture
def server():
    with socket.create_server(('127.0.0.1', 0)) as listening:
        yield listening


def connect(server, side, robots=2, seed=1, game='ours'):
    connection = socket.create_connection(server.getsockname())
    link = MessageLink(connection)
    link.send(dict(seed=seed, case=0, side=side, robots=robots, game=game))
    return link


def test_the_table_waits_for_both_robots_and_keeps_their_commands_apart(server):
    controllers = {side: connect(server, side) for side in (-1, 1)}
    players = gazebo_table.join_players(gazebo_table.Player(server.accept()[0]), server)
    assert sorted(player.side for player in players) == [-1, 1]
    commands, news = SimpleQueue(), SimpleQueue()
    for player in players:
        threading.Thread(target=player.listen, args=(commands, news), daemon=True).start()
    for side, link in controllers.items():
        link.send(dict(kind='swing', plan=side))
        link.send(dict(kind='serve'))
    gazebo_table.wait_for_all(players, news, 'serve')
    received = [commands.get(timeout=1) for _ in players]
    assert all(record['plan'] == side for side, record in received) and len(received) == 2
    controllers[1].connection.shutdown(socket.SHUT_RDWR)
    with pytest.raises(ConnectionError, match='disconnected'):
        gazebo_table.wait_for_all(players, news, 'finished')


@pytest.mark.parametrize('other', [dict(seed=2), dict(game='theirs'), dict(robots=1)])
def test_robots_of_different_games_are_never_paired(server, other):
    links = [connect(server, 1), connect(server, -1, **other), connect(server, -1)]
    players = gazebo_table.join_players(gazebo_table.Player(server.accept()[0]), server)
    assert [p.request for p in players] == [
        dict(seed=1, case=0, side=side, robots=2, game='ours') for side in (1, -1)
    ]
    assert links[1].receive()[0]['kind'] == 'busy'
    assert links[1].receive() is None


@pytest.mark.parametrize('chooser', [1, -1])
def test_one_robot_may_leave_the_serve_to_the_other(server, chooser):
    links = []
    for side in (1, -1):
        link = MessageLink(socket.create_connection(server.getsockname()))
        serve = dict(seed=7, case=3) if side == chooser else {}
        # Each has its own racket somewhere else.
        link.send(dict(side=side, robots=2, racket=dict(position=[side, 0, 0]), **serve))
        links.append(link)
    players = gazebo_table.join_players(gazebo_table.Player(server.accept()[0]), server)
    assert [player.side for player in players] == [1, -1]
    choice = gazebo_table.serve_choice(players)
    assert (choice['seed'], choice['case']) == (7, 3)
    with pytest.raises(ValueError, match='no robot chose'):
        gazebo_table.serve_choice([p for p in players if p.side != chooser])


def test_a_robot_that_was_turned_away_tries_again(server):
    asked = []

    def table():
        for answer in ('busy', 'cameras_ready'):
            link = MessageLink(server.accept()[0])
            asked.append(link.receive()[0])
            link.send(dict(kind=answer))

    thread = threading.Thread(target=table, daemon=True)
    thread.start()
    GazeboTable(dict(seed=5), *server.getsockname()).close()
    thread.join(5)
    assert asked == [dict(seed=5)] * 2


def test_the_table_does_not_wait_for_the_partner_of_a_robot_that_left(server):
    link = connect(server, 1)
    first = gazebo_table.Player(server.accept()[0])
    link.connection.shutdown(socket.SHUT_RDWR)
    with pytest.raises(ConnectionError, match='left'):
        gazebo_table.join_players(first, server)


def test_two_robots_cannot_take_the_same_side(server):
    links = [connect(server, 1), connect(server, 1)]
    with pytest.raises(ValueError, match='same side'):
        gazebo_table.join_players(gazebo_table.Player(server.accept()[0]), server)
    assert len(links) == 2


def test_a_missing_second_robot_is_reported(server, monkeypatch):
    monkeypatch.setattr(gazebo_table, 'STARTUP_LIMIT_S', 0.05)
    link = connect(server, 1)
    with pytest.raises(RuntimeError, match='did not connect'):
        gazebo_table.join_players(gazebo_table.Player(server.accept()[0]), server)
    link.connection.close()


def test_garbage_collection_resumes_after_a_game_that_failed():
    with pytest.raises(RuntimeError), no_garbage_pauses():
        assert not gc.isenabled()
        raise RuntimeError('lost')
    assert gc.isenabled()
