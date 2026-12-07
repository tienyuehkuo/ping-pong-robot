import numpy as np
import pytest
from ping_pong_sim.bearing_aero import estimate
from ping_pong_sim.ball_physics import Aerodynamics
from ping_pong_sim.forward_flight import BallState, predict_states
from test_bearing_aero import observations


def test_staged_and_supplied_seed_recover_exact_flight():
    state=BallState([2.,-.4,1.2],[-4.,.3,2.],[10.,50.,20.])
    ts=np.linspace(0,.5,16);obs=observations(state,ts)
    for opts in [dict(initialization='staged'),dict(initial_state=state)]:
        result=estimate(obs,jacobian='sensitivity',angular_sigma_rad=1e-6,**opts)
        np.testing.assert_allclose(result.predict([.7]),[predict_states(state,[.7],dt=.01)[0].position],atol=.001)


def test_seed_validation_and_default_parity():
    state=BallState([2.,-.4,1.2],[-4.,.3,2.],[10.,50.,20.])
    obs=observations(state,np.linspace(0,.4,12))
    for opts in [dict(initialization='wrong'),dict(initial_state=state,initialization='staged'),
                 dict(initial_state=BallState(state.position,state.velocity,state.spin,time=1.))]:
        with pytest.raises(ValueError):estimate(obs,**opts)
    with pytest.raises(TypeError):estimate(obs,initial_state=np.zeros(9))
    a=estimate(obs,jacobian='sensitivity');b=estimate(obs,jacobian='sensitivity',initialization='gravity')
    np.testing.assert_array_equal(a.position,b.position)
    np.testing.assert_array_equal(a.spin,b.spin)
