import numpy as np
import pytest

from ping_pong_sim.physics.adaptive_flight import predict_states, position_prediction
from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.forward_flight import BallState, predict_states as rk4_states


@pytest.mark.parametrize(
    'spin', [np.zeros(3), np.array([0.0, 180.0, 0.0]), np.array([0.0, 1800.0, 0.0])]
)
def test_adaptive_positions_match_fine_rk4(spin):
    initial = BallState([0.2, -0.1, 1.3], [4.0, 1.2, 2.0], spin)
    times = [0.013, 0.047, 0.103, 0.187]
    actual = position_prediction(initial, times)
    reference = np.asarray([s.position for s in rk4_states(initial, times, dt=0.0005)])
    assert np.max(np.abs(actual - reference)) < 1e-5


def test_absolute_irregular_times_and_epoch():
    initial = BallState([0, 0, 1], [1, 0, 0], [0, 0, 0], time=2.0)
    assert [s.time for s in predict_states(initial, [2.0, 2.02])] == [2.0, 2.02]
    with pytest.raises(ValueError):
        predict_states(initial, [1.9])
    with pytest.raises(ValueError):
        predict_states(initial, [2.1, 2.0])
    with pytest.raises(ValueError):
        predict_states(initial, [float('nan')])


def test_rejects_non_builtin_aerodynamics():
    class Custom(Aerodynamics):
        pass

    initial = BallState([0, 0, 1], [1, 0, 0], [0, 0, 0])
    with pytest.raises(ValueError):
        predict_states(initial, [0.1], aerodynamics=Custom())


@pytest.mark.parametrize(
    'spin', [np.zeros(3), np.array([20.0, -80.0, 50.0]), np.array([0.0, 1800.0, 0.0])]
)
def test_continuous_sensitivities_match_finite_differences(spin):
    from ping_pong_sim.physics.adaptive_flight import position_sensitivities

    state = BallState([3.0, 0.2, 1.3], [-5.0, 0.3, 2.0], spin, time=2.0)
    times = np.array([2.0, 2.013, 2.047, 2.103, 2.287, 2.5])
    p, j = position_sensitivities(state, times)
    np.testing.assert_allclose(p, position_prediction(state, times), atol=2e-7, rtol=1e-7)
    x = state.to_vector()
    for k in range(9):
        h = 1e-4 if k >= 6 else 1e-5
        d = np.eye(9)[k] * h
        plus = position_prediction(
            BallState.from_vector(x + d, time=2.0), times, rtol=1e-10, atol=1e-12
        )
        minus = position_prediction(
            BallState.from_vector(x - d, time=2.0), times, rtol=1e-10, atol=1e-12
        )
        np.testing.assert_allclose(j[:, :, k], (plus - minus) / (2 * h), rtol=2e-4, atol=2e-6)


def test_empty_duplicate_times_and_invalid_tolerances():
    from ping_pong_sim.physics.adaptive_flight import position_sensitivities

    state = BallState([3.0, 0.0, 1.0], [-5.0, 0.0, 2.0], [0.0, 0.0, 0.0])
    for f in [position_prediction, position_sensitivities]:
        with pytest.raises(ValueError):
            f(state, [0.1], rtol=0.0)
        with pytest.raises(ValueError):
            f(state, [0.1], atol=float('nan'))
        with pytest.raises(ValueError):
            f(state, [0.1], aerodynamics=None)
    p, j = position_sensitivities(state, [])
    assert p.shape == (0, 3) and j.shape == (0, 3, 9)
    p, j = position_sensitivities(state, [0.0, 0.0, 0.1, 0.1])
    np.testing.assert_array_equal(p[2], p[3])
    np.testing.assert_array_equal(j[2], j[3])
