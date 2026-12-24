"""HTTP-adapter lifecycle tests, not native bounce acceptance."""

import pytest

from ping_pong_sim.demos.gazebo_rally import GazeboRallyApplication


class Transport:
    def __init__(self, *callbacks):
        self.commands = []

    def publish(self, command):
        self.commands.append(command)

    def close(self):
        pass


@pytest.fixture
def app():
    application = GazeboRallyApplication(Transport)
    application._clock(100.0, False)
    yield application
    application.rally.scheduler.close()


def test_ball_check_is_one_world_launch_with_no_peer_activation_and_reset_clears_report(app):
    result = app.physics_check()
    assert result['stage'] == 'physics_check_started'
    assert not app.rally.running
    assert app.transport.commands == [
        dict(
            action='launch',
            trial=result['trial'],
            position=[-0.6, 0, 1.08],
            velocity=[0, 0, 0],
            spin=[0, 0, 0],
            diagnostic=True,
        )
    ]
    assert app.status()['physics_check']['phase'] == 'waiting'
    assert not app.status()['physics_check']['passed']
    app.reset()
    assert app.status()['physics_check'] is None
    assert app.transport.commands[-1] == dict(action='reset')


def test_ball_check_rejects_paused_rally_running_and_invalid_clearances(app):
    for value in (True, float('nan'), 0.09, 0.61, '0.3'):
        with pytest.raises(ValueError):
            app.physics_check(value)
    app._clock(100.0, True)
    with pytest.raises(RuntimeError, match='unpaused'):
        app.physics_check()
    app._clock(100.0, False)
    app.rally.start()
    with pytest.raises(RuntimeError, match='stop rally'):
        app.physics_check()
    assert not app.transport.commands
