"""The add-on that serves balls in Gazebo, without Gazebo."""

from datetime import timedelta
import itertools
import json
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from ping_pong_sim.simulation import gazebo_ball, gazebo_world

STEP_S = 0.0005
GRAVITY_M_S2 = 9.8


class FallingBall:
    """Stands in for the ball in Gazebo: it obeys the commands, and then gravity pulls for one step."""

    def __init__(self):
        self.place, self.velocity = np.array([0.0, 0.0, 5.0]), np.zeros(3)

    def set_world_pose_cmd(self, _, pose):
        self.place = np.array(pose[:3])

    def set_linear_velocity(self, _, velocity):
        self.velocity = np.array(velocity)

    def set_angular_velocity(self, *_):
        pass

    def step(self):
        self.velocity[2] -= GRAVITY_M_S2 * STEP_S
        self.place += self.velocity * STEP_S


@pytest.fixture
def play(monkeypatch, tmp_path):
    """Let the add-on play until a time, and say where the ball was before every step."""
    truth_file = tmp_path / 'truth.jsonl'
    monkeypatch.setenv(gazebo_ball.TRUTH_FILE, str(truth_file))
    monkeypatch.setattr(gazebo_ball.RealTimePace, 'wait_until', lambda *_: None)
    numbers = SimpleNamespace(Pose3d=lambda *values: values, Vector3d=lambda *values: values)
    monkeypatch.setitem(sys.modules, 'gz', SimpleNamespace(math=numbers))
    monkeypatch.setitem(sys.modules, 'gz.math', numbers)
    ball, add_on = FallingBall(), gazebo_ball.ServedBall()
    add_on.ball = add_on.model = ball
    monkeypatch.setattr(
        gazebo_ball, 'push_ball', lambda *_: (*ball.place, *ball.velocity, 0.0, 0.0, 0.0)
    )
    steps = itertools.count()

    def until(end_s):
        places = []
        for step in steps:
            now = step * STEP_S
            add_on.pre_update(
                SimpleNamespace(paused=False, sim_time=timedelta(seconds=now)), None
            )
            places.append(ball.place.copy())
            ball.step()
            if now >= end_s:
                return np.array(places)

    until.truth_file = truth_file
    return until


def test_every_serve_flies_toward_side_minus_one():
    for number in range(4 * gazebo_ball.SERVE_TYPES):
        position, velocity, _ = gazebo_ball.serve(number)
        assert position[0] > 0 > velocity[0]


def test_the_ball_waits_in_place_and_leaves_from_there(play, monkeypatch):
    monkeypatch.setattr(gazebo_ball, 'FIRST_SERVE_S', 2.0)
    period, hold = gazebo_ball.SERVE_EVERY_S, gazebo_ball.HOLD_S
    for number, served_at in enumerate((2.0, 2.0 + period)):
        start, velocity, _ = gazebo_ball.serve(number)
        # The first steps may still belong to the ball before.
        waiting = play(served_at - 0.01)[-round(0.9 * hold / STEP_S) :]
        assert waiting == pytest.approx(np.tile(start, (len(waiting), 1)), abs=1e-9)
        flown_s = 0.1
        flying = play(served_at + flown_s)
        drop = [0, 0, GRAVITY_M_S2 * flown_s**2 / 2]
        assert flying[-1] == pytest.approx(start + velocity * flown_s - drop, abs=0.005)


def test_the_truth_is_told_after_the_ball_and_starts_where_it_really_did(play, monkeypatch):
    monkeypatch.setattr(gazebo_ball, 'FIRST_SERVE_S', 2.0)
    play(2.0 + gazebo_ball.SERVE_EVERY_S - gazebo_ball.HOLD_S - 0.01)
    assert not play.truth_file.exists()  # Nothing is told while the ball is in play.
    play(2.0 + gazebo_ball.SERVE_EVERY_S)
    (line,) = play.truth_file.read_text().splitlines()
    truth = json.loads(line)
    first, second = np.array(truth['path'][:2])
    assert truth['serve'] == 0
    assert first[0] == pytest.approx(2.0, abs=2 * STEP_S)
    # Where it was a moment later leads back to the place that was written down.
    passed = second[0] - first[0]
    led_back = second[1:4] - (first[4:7] + second[4:7]) / 2 * passed
    assert led_back == pytest.approx(first[1:4], abs=5e-5)


def test_a_world_can_leave_the_rackets_to_somebody_else():
    text = gazebo_world.world_sdf(rackets=(), additions='<model name="stand"/>')
    names = {model.get('name') for model in ET.fromstring(text).find('world').iter('model')}
    assert {'table', 'net', 'ball', 'stand'} <= names
    assert not names & {name for name, _ in gazebo_world.RACKETS.values()}
