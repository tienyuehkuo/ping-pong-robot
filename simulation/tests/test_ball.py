"""The add-on that serves balls in Gazebo, without Gazebo."""

from datetime import timedelta
import itertools
import json
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from simulated_table import ball as ball_add_on
from simulated_table.scoring import score_serve
from simulated_table.serves import KINDS, serve
from simulated_table.touches import Touches

STEP_S = 0.0005
GRAVITY_M_S2 = 9.8


class SilentTouches(Touches):
    """Nothing reports, because there is no Gazebo. It remembers which reports were wanted."""

    def __init__(self):
        super().__init__()
        self.wanted = set()

    def listen_to(self, name):
        self.wanted.add(name)

    def ignore(self, name):
        self.wanted.remove(name)


class FallingBall:
    """Stands in for the ball in Gazebo: it obeys, and then gravity pulls for one step."""

    def __init__(self):
        self.place, self.velocity = np.array([0.0, 0.0, 5.0]), np.zeros(3)
        self.falls = True

    def set_world_pose_cmd(self, _, pose):
        self.place = np.array(pose[:3])

    def set_linear_velocity(self, _, velocity):
        self.velocity = np.array(velocity)

    def set_angular_velocity(self, *_):
        pass

    def step(self):
        if not self.falls:
            return
        self.velocity[2] -= GRAVITY_M_S2 * STEP_S
        self.place += self.velocity * STEP_S


@pytest.fixture
def play(monkeypatch, tmp_path):
    """Let the add-on play until a time, and say where the ball was before every step."""
    truth_file = tmp_path / 'truth.jsonl'
    monkeypatch.setenv(ball_add_on.TRUTH_FILE, str(truth_file))
    monkeypatch.setattr(ball_add_on.RealTimePace, 'wait_until', lambda *_: None)
    numbers = SimpleNamespace(Pose3d=lambda *values: values, Vector3d=lambda *values: values)
    monkeypatch.setitem(sys.modules, 'gz', SimpleNamespace(math=numbers))
    monkeypatch.setitem(sys.modules, 'gz.math', numbers)
    ball, add_on = FallingBall(), ball_add_on.ServedBall()
    add_on.ball = add_on.model = ball
    add_on.touches = SilentTouches()
    monkeypatch.setattr(
        ball_add_on, 'push_ball', lambda *_: (*ball.place, *ball.velocity, 0.0, 0.0, 0.0)
    )
    steps = itertools.count()

    def until(end_s):
        places = []
        for step in steps:
            now = step * STEP_S
            add_on.pre_update(SimpleNamespace(paused=False, sim_time=timedelta(seconds=now)), None)
            places.append(ball.place.copy())
            ball.step()
            if now >= end_s:
                return np.array(places)

    until.truth_file = truth_file
    until.touches = add_on.touches
    until.ball = ball
    return until


def test_every_serve_flies_toward_side_minus_one():
    for number in range(4 * len(KINDS)):
        position, velocity, _ = serve(number)
        assert position[0] > 0 > velocity[0]


def test_the_ball_waits_in_place_and_leaves_from_there(play, monkeypatch):
    monkeypatch.setattr(ball_add_on, 'FIRST_SERVE_S', 2.0)
    period, hold = ball_add_on.SERVE_EVERY_S, ball_add_on.HOLD_S
    for number, served_at in enumerate((2.0, 2.0 + period)):
        start, velocity, _ = serve(number)
        # The first steps may still belong to the ball before.
        waiting = play(served_at - 0.01)[-round(0.9 * hold / STEP_S) :]
        assert waiting == pytest.approx(np.tile(start, (len(waiting), 1)), abs=1e-9)
        flown_s = 0.1
        flying = play(served_at + flown_s)
        drop = [0, 0, GRAVITY_M_S2 * flown_s**2 / 2]
        assert flying[-1] == pytest.approx(start + velocity * flown_s - drop, abs=0.005)


def test_the_truth_is_told_after_the_ball_and_starts_where_it_really_did(play, monkeypatch):
    monkeypatch.setattr(ball_add_on, 'FIRST_SERVE_S', 2.0)
    play(2.0 + ball_add_on.SERVE_EVERY_S - ball_add_on.HOLD_S - 0.01)
    assert not play.truth_file.exists()  # Nothing is told while the ball is in play.
    play(2.0 + ball_add_on.SERVE_EVERY_S)
    (line,) = play.truth_file.read_text().splitlines()
    truth = json.loads(line)
    first, second = np.array(truth['path'][:2])
    assert truth['serve'] == 0
    assert first[0] == pytest.approx(2.0, abs=2 * STEP_S)
    # Where it was a moment later leads back to the place that was written down.
    passed = second[0] - first[0]
    led_back = second[1:4] - (first[4:7] + second[4:7]) / 2 * passed
    assert led_back == pytest.approx(first[1:4], abs=5e-5)


def test_the_ball_is_not_listened_to_while_it_lies_on_the_floor(play, monkeypatch):
    monkeypatch.setattr(ball_add_on, 'FIRST_SERVE_S', 2.0)
    play(2.01)
    assert 'ball' in play.touches.wanted
    play(4.0)  # Long after it fell below the table.
    assert 'ball' not in play.touches.wanted
    play(2.01 + ball_add_on.SERVE_EVERY_S)
    assert 'ball' in play.touches.wanted


def report(now, first, second, place=(0, 0, 0)):
    """What Gazebo sends in one step, as far as it is used."""
    seconds = int(now)
    stamp = SimpleNamespace(sec=seconds, nsec=round((now - seconds) * 1e9))
    contact = SimpleNamespace(
        collision1=SimpleNamespace(name=first),
        collision2=SimpleNamespace(name=second),
        position=[SimpleNamespace(**dict(zip('xyz', place)))],
    )
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp), contact=[contact])


def test_reports_of_one_touch_become_one_note():
    touches = Touches()
    racket = 'ur::wrist_3_link::wrist_3_link_fixed_joint_lump__racket_collision_1'
    table, ball = 'table::link::c', 'ball::link::c'
    # The table and the ball may both report the same bounce.
    for now, *things in (
        (0.5, 'ur::forearm_link::forearm_link_collision', table),
        (1.0, ball, table),
        (1.0, table, ball),
        (1.4, racket, table),
        (1.4005, racket, table),
        (1.6, ball, racket),
        (2.1, ball, table),
    ):
        touches._receive(report(now, *things, place=(now, 0, 0)))
    notes = touches.take(since_s=0.9)
    assert [(note['things'], note['start']) for note in notes] == [
        (('ball', 'table'), pytest.approx(1.0)),
        (('racket', 'table'), pytest.approx(1.4)),
        (('ball', 'racket'), pytest.approx(1.6)),
        (('ball', 'table'), pytest.approx(2.1)),
    ]
    assert notes[1]['end'] == pytest.approx(1.4005)
    assert notes[3]['place'] == pytest.approx((2.1, 0, 0))
    assert touches.take(since_s=0) == []


def test_a_touch_that_goes_on_into_the_serve_is_kept():
    touches = Touches()
    for now in np.arange(14.2, 14.3, STEP_S):  # Over before the serve.
        touches._receive(report(now, 'ur::forearm_link::c', 'table::link::c'))
    for now in np.arange(14.9, 15.03, STEP_S):
        touches._receive(report(now, 'ur::wrist_3_link::racket', 'table::link::c'))
    (note,) = notes = touches.take(since_s=15.0)
    assert note['things'] == ('racket', 'table')
    assert note['start'] == pytest.approx(14.9)
    assert score_serve(dict(serve=0, touches=notes)).table_touched


def rally(*touches):
    """Notes of a ball served at 0 s, from the times, things and places along the table."""
    noted = Touches()
    noted.start_rally(served_at=0)
    for now, thing, x in touches:
        noted._receive(report(now, 'ball::link::c', f'{thing}::link::c', place=(x, 0, 0)))
    return noted


SERVED_AND_HIT = (0.5, 'table', -0.4), (0.8, 'racket', -1.0)
HIT_BACK = (1.3, 'table', 0.7), (1.6, 'racket', 1.0)


@pytest.mark.parametrize(
    'touches, over',
    [
        ([], False),
        (SERVED_AND_HIT, False),
        ([*SERVED_AND_HIT, *HIT_BACK], False),
        ([*SERVED_AND_HIT, *HIT_BACK, (2.1, 'table', -0.6)], False),
        ([*SERVED_AND_HIT, (1.0, 'net', -0.01), (1.2, 'table', 0.2)], False),
        # Over the top of the net, which may be touched on either side of its middle.
        ([*SERVED_AND_HIT, (1.0, 'net_top', 0.002), (1.2, 'table', 0.2)], False),
        ([*SERVED_AND_HIT, (1.0, 'net_top', 0.002), (1.2, 'table', -0.2)], True),
        ([(0.5, 'table', -0.4), (0.9, 'table', -1.2)], True),  # Nobody hit it.
        ([*SERVED_AND_HIT, (1.0, 'table', -0.3)], True),  # Hit onto the robot's own half.
        ([*SERVED_AND_HIT, (1.0, 'net', -0.01), (1.2, 'table', -0.2)], True),
        ([*SERVED_AND_HIT, *HIT_BACK, (1.9, 'table', 0.5)], True),
    ],
)
def test_when_a_rally_is_over(touches, over):
    assert rally(*touches).rally_is_over(now=2.2) == over


def test_a_ball_that_is_stuck_ends_the_rally():
    assert rally(*SERVED_AND_HIT).rally_is_over(now=3.9)
    assert rally().rally_is_over(now=3.1)


def test_the_next_serve_waits_until_the_rally_is_over(play, monkeypatch):
    monkeypatch.setattr(ball_add_on, 'FIRST_SERVE_S', 2.0)
    play.ball.falls = False  # Somebody keeps it in the air.
    monkeypatch.setattr(play.touches, 'rally_is_over', lambda now: now > 9.0)
    play(9.9)
    assert not play.truth_file.exists()
    play(10.1)  # A second after the end, the next ball is there.
    assert len(play.truth_file.read_text().splitlines()) == 1


def test_the_ball_before_does_not_end_the_rally():
    noted = rally()
    noted.start_rally(served_at=1.0)
    for now, x in ((0.9, -0.4), (1.4, -0.5)):
        noted._receive(report(now, 'ball::link::c', 'table::link::c', place=(x, 0, 0)))
    assert not noted.rally_is_over(now=1.5)
