import numpy as np
import pytest
from ping_pong_sim.bearing_aero import estimate
from ping_pong_sim.experiments.bearing_study import make_case


def test_invalid_backend_rejected():
    with pytest.raises(ValueError,match="integration"):
        estimate(np.zeros((5,3)),integration="invalid")


@pytest.mark.parametrize("cache",[False,True])
def test_adaptive_full_fit_matches_rk4_on_clean_arc(cache):
    _,obs,target,*_=make_case(20261212,0,.5,16,0.)
    common=dict(jacobian="sensitivity",angular_sigma_rad=1e-6,spin_sigma_rad_s=100,max_nfev=100)
    baseline=estimate(obs,**common)
    result=estimate(obs,**common,integration="adaptive",cache_trajectory=cache)
    np.testing.assert_allclose(result.predict([.7]),baseline.predict([.7]),atol=.01,rtol=0)
    assert np.linalg.norm(result.predict([.7])[0]-target)<.1


def test_rk4_remains_default():
    _,obs,*_=make_case(20261212,0,.1,13,.001)
    common=dict(jacobian="sensitivity",spin_sigma_rad_s=100,max_nfev=3)
    first=estimate(obs,**common)
    second=estimate(obs,**common,integration="rk4")
    np.testing.assert_array_equal(first.position,second.position)
    np.testing.assert_array_equal(first.spin,second.spin)
