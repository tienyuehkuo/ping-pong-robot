"""What the live page shows of each controller's beliefs. Needs no Gazebo."""

import json
import socket
from types import SimpleNamespace

import numpy as np
import pytest

from ping_pong_sim.demos.controller_minds import ControllerMind, nearest_distances
from ping_pong_sim.demos.gazebo_view import LiveMinds
from ping_pong_sim.experiments.gazebo.belief_feed import BeliefFeed
from ping_pong_sim.experiments.gazebo.table_client import robot_cameras

BALL = np.array([0.4, 0.1, 0.3])


def cameras(side=1):
    return [
        dict(
            position=c.observer.position.tolist(),
            rotation_to_world=c.observer.rotation_to_world.tolist(),
        )
        for c in robot_cameras(side)
    ]


def measured(camera, capture_s, ball=BALL, side=1):
    """The angles a camera would measure to a ball."""
    observer = robot_cameras(side)[camera].observer
    x, y, z = observer.rotation_to_world.T @ (ball - observer.position)
    away = np.linalg.norm([x, y, z])
    return dict(
        kind='measured',
        now_s=capture_s + 0.02,
        id=f'{camera}:{capture_s}',
        camera=camera,
        capture_s=capture_s,
        available_s=capture_s + 0.02,
        row=[float(np.arccos(-z / away)), float(np.arctan2(y, x)), capture_s + 1],
    )


def swing(kind, now_s, hit_s):
    plan = dict(
        hit_time_s=hit_s,
        contact_position=[1.5, 0.1, 0.3],
        normal=[-0.8, 0.0, 0.6],
        surface_velocity=[-1.0, 0.0, 0.5],
    )
    return dict(kind='racket', now_s=now_s, command=dict(kind=kind, plan=plan))


def flight(now_s, origin_s=0.0):
    target = dict(x=-0.8, y=0.2, z=0.02, duration_s=0.4)
    return dict(kind='flight', now_s=now_s, origin_s=origin_s, target=target)


@pytest.mark.parametrize('side', [1, -1])
def test_lines_end_where_the_two_cameras_agree(side):
    mind = ControllerMind(side, cameras(side))
    for camera in (0, 1):
        mind.hear(measured(camera, 0.1, side=side))
    lines = mind.picture()['lines']
    assert len(lines) == 2
    for line, camera in zip(lines, robot_cameras(side)):
        assert line['line'][0] == pytest.approx(camera.observer.position, abs=1e-3)
        assert line['line'][1] == pytest.approx(BALL, abs=1e-3)
        assert line['used'] is False


def test_lines_that_never_meet_ahead_have_no_distance():
    x, y = np.eye(3)[:2]
    assert nearest_distances(np.zeros(3), x, np.array([1.0, -2.0, 0]), y) == pytest.approx((1, 2))
    assert nearest_distances(np.zeros(3), x, np.array([-1.0, -2.0, 0]), y) is None
    assert nearest_distances(np.zeros(3), x, y, x) is None


def test_lines_are_cleared_only_once_the_planned_hit_has_passed():
    mind = ControllerMind(1, cameras())
    mind.hear(measured(0, 0.1))
    mind.hear(swing('swing', 0.2, 0.4))
    mind.hear(measured(0, 0.3))
    assert len(mind.picture()['lines']) == 2
    mind.hear(measured(0, 0.45))
    assert [line['capture_s'] for line in mind.picture()['lines']] == [0.45]


def test_a_new_flight_starts_without_the_last_ones_estimate():
    mind = ControllerMind(1, cameras())
    mind.hear(flight(0.1))
    mind.hear(measured(0, 0.15))
    state = dict(position=[0.2, 0, 0.3], velocity=[3.0, 0, 1.0], spin=[0, 0, 0], epoch_s=0.1)
    result = dict(
        curve_times_s=[0.5],
        receive=dict(state=state, bounce_time_s=0.1, valid_until_s=0.6, correction={}),
        table_hit=dict(pre_capture_times_s=[1.15], segment='pre', window_s=[1.4, 1.5]),
    )
    mind.hear(dict(kind='estimate', now_s=0.3, started_s=0.25, result=result))
    assert mind.picture()['estimate']
    assert mind.picture()['lines'][0]['used']
    mind.hear(flight(0.4, origin_s=0.35))
    assert mind.picture()['estimate'] == []
    assert not mind.picture()['lines'][0]['used']


def test_an_estimate_shows_its_flight_and_the_measurements_it_used():
    mind = ControllerMind(1, cameras())
    mind.hear(flight(0.1))
    for when in (0.1, 0.2, 0.3):
        mind.hear(measured(0, when))
    state = dict(position=[0.2, 0, 0.3], velocity=[3.0, 0, 1.0], spin=[0, 0, 0], epoch_s=0.1)
    result = dict(
        curve_times_s=[0.5],
        incoming_state=None,
        receive=dict(state=state, bounce_time_s=0.1, valid_until_s=0.6, correction={}),
        table_hit=dict(pre_capture_times_s=[1.1, 1.2], segment='pre', window_s=[1.4, 1.5]),
    )
    mind.hear(dict(kind='estimate', now_s=0.32, started_s=0.25, result=result))
    picture = mind.picture()
    assert picture['estimate'][0][:4] == pytest.approx([0.1, 0.2, 0, 0.3])
    assert picture['estimate'][-1][0] == pytest.approx(0.5)
    assert [line['used'] for line in picture['lines']] == [True, True, False]
    # An estimate the controller does not trust replaces the old one with nothing.
    mind.hear(
        dict(kind='estimate', now_s=0.4, started_s=0.3, result=dict(curve_times_s=[], receive=None))
    )
    assert mind.picture()['estimate'] == []


def test_target_and_racket_follow_the_commands():
    mind = ControllerMind(1, cameras())
    assert mind.picture()['target'] is None
    ready = mind.picture()['racket'][-1][1:4]
    mind.hear(flight(0.1))
    mind.hear(swing('prepare', 0.2, 0.6))
    assert mind.picture()['target'] == dict(position=[-0.8, 0.2, 0.02], until_s=None)
    assert mind.picture()['racket'][0][1:4] == pytest.approx(ready, abs=1e-3)
    mind.hear(dict(kind='racket', now_s=0.3, command=dict(kind='cancel_preparation')))
    assert mind.picture()['strike'] is None
    assert mind.picture()['racket'][-1][1:4] == pytest.approx(ready, abs=1e-3)
    mind.hear(swing('swing', 0.4, 0.6))
    picture = mind.picture()
    assert picture['strike']['until_s'] == 0.6
    assert picture['target']['until_s'] == pytest.approx(1.0)
    mind.hear(swing('swing', 0.9, 0.8))  # Too late, so the racket does not follow it.
    assert mind.picture()['hits'] == [0.6]
    mind.hear(dict(kind='given_up', now_s=1.2))
    assert mind.picture()['target'] is None
    json.dumps(mind.picture())


def controller():
    """The parts of a controller that the feed reads, after one measurement."""
    note = measured(0, 0.1)
    observation = dict(
        {key: note[key] for key in ('id', 'camera', 'capture_s', 'available_s')},
        observation=dict(row=tuple(note['row'])),
    )
    return SimpleNamespace(observations=[observation], legs=[], active=None, trace=[])


def test_a_controllers_notes_reach_the_viewer():
    with socket.create_server(('127.0.0.1', 0)) as server:
        minds = LiveMinds(server)
        feed = BeliefFeed(1, robot_cameras(1), *server.getsockname())
        peer = controller()
        feed.update(peer, 0.12)
        feed.update(peer, 0.14)
        feed.finish(0.2)
        for picture in minds.messages():
            if picture is not None and picture['end_s'] is not None:
                break
    assert picture['side'] == 1 and picture['end_s'] == 0.2
    assert len(picture['lines']) == 1
