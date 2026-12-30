import os
import numpy as np
import pytest
from ping_pong_sim.physics.forward_flight import BallState
from ping_pong_sim.planning.inverse_shot import ShotTarget, PositionGoal
from ping_pong_sim.demos.solver_flight_demo import simulate, prepare


def test_world_execution_does_not_use_predictor(monkeypatch):
    import ping_pong_sim.demos.solver_flight_demo as demo

    def forbidden(*args, **kwargs):
        raise AssertionError('world execution consulted predictor')

    monkeypatch.setattr(demo, 'predict_states', forbidden)
    launch = BallState([-0.7, 0, 0.9], [0, 0, -2], [0, 0, 0])
    target = ShotTarget(position=PositionGoal([-0.7, 0, 0.8], 0.05))
    clip = simulate(launch, 0.12, np.linspace(0, 0.12, 9), target)
    assert 'table' in clip['contacts']
    assert np.isfinite(clip['qpos']).all()
    assert not np.array_equal(clip['path'][0], clip['path'][-1])


@pytest.mark.parametrize('seed,index', [(True, 0), (20261203, -1), (20261208, 0), (20261203, 200)])
def test_invalid_case_rejected_before_loading(seed, index):
    with pytest.raises(ValueError):
        prepare('missing', seed, index)


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='opt-in native rendering')
def test_native_renderer_distinct_frames():
    from ping_pong_sim.demos.solver_flight_demo import NativeRenderer, MODES

    launch = BallState([-0.7, 0, 1.2], [3, 0, 1], [0, 0, 0])
    target = ShotTarget(position=PositionGoal([-0.4, 0, 1.2], 0.05))
    times = np.linspace(0, 0.04, 5)
    world = simulate(launch, 0.04, times, target)
    case = dict(
        pair={mode: dict(predicted=world['path'], world=world) for mode in MODES},
        bounds=(np.array([-1.4, -0.8, 0.7]), np.array([1.4, 0.8, 1.5])),
        report=dict(target=[-0.4, 0, 1.2]),
    )
    renderer = NativeRenderer()
    try:
        for mode in MODES:
            first = renderer.frame(case, mode, 0, 'world', 'oblique').copy()
            last = renderer.frame(case, mode, 4, 'world', 'oblique').copy()
            assert first.shape == (480, 640, 3)
            assert np.count_nonzero(first != last) > 20
    finally:
        renderer.close()
