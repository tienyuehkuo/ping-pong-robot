import numpy as np
import pytest
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from test_bearing_aero import observations


def test_staged_and_supplied_seed_recover_exact_flight():
    state = BallState([2.0, -0.4, 1.2], [-4.0, 0.3, 2.0], [10.0, 50.0, 20.0])
    ts = np.linspace(0, 0.5, 16)
    obs = observations(state, ts)
    for opts in [dict(initialization='staged'), dict(initial_state=state)]:
        result = estimate(obs, jacobian='sensitivity', angular_sigma_rad=1e-6, **opts)
        np.testing.assert_allclose(
            result.predict([0.7]), [predict_states(state, [0.7], dt=0.01)[0].position], atol=0.001
        )


def test_seed_validation_and_default_parity():
    state = BallState([2.0, -0.4, 1.2], [-4.0, 0.3, 2.0], [10.0, 50.0, 20.0])
    obs = observations(state, np.linspace(0, 0.4, 12))
    for opts in [
        dict(initialization='wrong'),
        dict(initial_state=state, initialization='staged'),
        dict(initial_state=BallState(state.position, state.velocity, state.spin, time=1.0)),
    ]:
        with pytest.raises(ValueError):
            estimate(obs, **opts)
    with pytest.raises(TypeError):
        estimate(obs, initial_state=np.zeros(9))
    a = estimate(obs, jacobian='sensitivity')
    b = estimate(obs, jacobian='sensitivity', initialization='gravity')
    np.testing.assert_array_equal(a.position, b.position)
    np.testing.assert_array_equal(a.spin, b.spin)
