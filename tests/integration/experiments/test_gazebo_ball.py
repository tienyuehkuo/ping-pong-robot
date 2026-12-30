"""The add-on that serves balls in Gazebo, without Gazebo."""

import json
from types import SimpleNamespace
from datetime import timedelta
import xml.etree.ElementTree as ET

import pytest

from ping_pong_sim.simulation import gazebo_ball, gazebo_world

STATE = (0.5, 0.0, 0.3, -3.0, 0.0, 1.0, 0.0, 20.0, 0.0)


@pytest.fixture
def play(monkeypatch, tmp_path):
    """Run the add-on from one time to another, and list what it did to the ball."""
    truth_file = tmp_path / 'truth.jsonl'
    monkeypatch.setenv(gazebo_ball.TRUTH_FILE, str(truth_file))
    monkeypatch.setattr(gazebo_ball, 'push_ball', lambda *_: did.append('pushed') or STATE)
    monkeypatch.setattr(gazebo_ball.RealTimePace, 'wait_until', lambda *_: None)
    did, add_on = [], gazebo_ball.ServedBall()
    add_on.ball = object()
    monkeypatch.setattr(add_on, '_put_back', lambda _: did.append('put back'))
    monkeypatch.setattr(
        add_on, '_set_motion', lambda _, velocity, spin: did.append(tuple(map(float, velocity)))
    )

    def run(start_s, end_s, step_s=0.1):
        did.clear()
        for step in range(round((end_s - start_s) / step_s)):
            now = timedelta(seconds=start_s + step * step_s)
            add_on.pre_update(SimpleNamespace(paused=False, sim_time=now), None)
        return list(did)

    run.truth_file = truth_file
    return run


def test_every_serve_flies_toward_side_minus_one():
    for number in range(4 * gazebo_ball.SERVE_TYPES):
        position, velocity, _ = gazebo_ball.serve(number)
        assert position[0] > 0 > velocity[0]


def test_the_ball_waits_flies_and_is_served_again(play):
    first, period = gazebo_ball.FIRST_SERVE_S, gazebo_ball.SERVE_EVERY_S
    waiting = play(0, first - 0.05)
    assert waiting[0] == 'put back'
    assert set(waiting[1:]) == {(0.0, 0.0, 0.0)}
    flying = play(first + 0.01, first + period - gazebo_ball.HOLD_S - 0.05)
    assert flying[0] == tuple(gazebo_ball.serve(0)[1])
    assert set(flying[1:]) == {'pushed'}
    assert not play.truth_file.exists()  # Nothing is told while the ball is in play.
    again = play(first + period - gazebo_ball.HOLD_S + 0.01, first + period + 0.15)
    assert again.count('put back') == 1
    assert again[-1] == tuple(gazebo_ball.serve(1)[1])
    (line,) = play.truth_file.read_text().splitlines()
    truth = json.loads(line)
    assert truth['serve'] == 0
    assert truth['path'][0][0] == pytest.approx(first, abs=0.1)
    assert len(truth['path'][0]) == 1 + len(STATE)


def test_a_world_can_leave_the_rackets_to_somebody_else():
    text = gazebo_world.world_sdf(rackets=(), additions='<model name="stand"/>')
    names = {model.get('name') for model in ET.fromstring(text).find('world').iter('model')}
    assert {'table', 'net', 'ball', 'stand'} <= names
    assert not names & {name for name, _ in gazebo_world.RACKETS.values()}
