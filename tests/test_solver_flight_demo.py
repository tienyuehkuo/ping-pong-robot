import numpy as np
import pytest
from ping_pong_sim.forward_flight import BallState
from ping_pong_sim.inverse_shot import ShotTarget, PositionGoal
from ping_pong_sim.solver_flight_demo import simulate, prepare


def test_world_execution_does_not_use_predictor(monkeypatch):
    import ping_pong_sim.solver_flight_demo as demo
    def forbidden(*args, **kwargs):
        raise AssertionError('world execution consulted predictor')
    monkeypatch.setattr(demo, 'predict_states', forbidden)
    launch = BallState([-.7,0,.9],[0,0,-2],[0,0,0])
    target = ShotTarget(position=PositionGoal([-.7,0,.8],.05))
    clip = simulate(launch,.12,np.linspace(0,.12,9),target)
    assert 'table' in clip['contacts']
    assert np.isfinite(clip['qpos']).all()
    assert not np.array_equal(clip['path'][0],clip['path'][-1])


@pytest.mark.parametrize('seed,index',[(True,0),(20261203,-1),(20261208,0),(20261203,200)])
def test_invalid_case_rejected_before_loading(seed,index):
    with pytest.raises(ValueError): prepare('missing',seed,index)
