import numpy as np
import pytest
from ping_pong_sim.estimation import bearing_aero as module
from ping_pong_sim.experiments.bearing.bearing_study import make_case


def test_spin_prior_jacobian_and_quadratic_robust_weight(monkeypatch):
    original = module.least_squares
    seen = []

    def inspect(fun, x0, **kwargs):
        x = x0.copy()
        x[6:] = [20.0, -30.0, 40.0]
        r = fun(x)
        j = kwargs['jac'](x)
        np.testing.assert_allclose(r[-3:], x[6:] / 100.0)
        np.testing.assert_allclose(j[-3:], np.column_stack((np.zeros((3, 6)), np.eye(3) / 100.0)))
        if callable(kwargs['loss']):
            rho = kwargs['loss'](np.full(len(r), 1e6))
            np.testing.assert_array_equal(rho[1, -3:], np.ones(3))
            assert np.all(rho[1, :-3] < 0.01)
        seen.append(1)
        return original(fun, x0, **kwargs)

    monkeypatch.setattr(module, 'least_squares', inspect)
    _, obs, _, _, _ = make_case(20261207, 4, 0.5, 16, 0.001)
    a = module.estimate(obs, jacobian='sensitivity', spin_sigma_rad_s=100.0)
    assert len(seen) == 2 and np.isfinite(a.spin).all()


@pytest.mark.parametrize('sigma', [0.0, -1.0, float('nan'), float('inf')])
def test_invalid_prior(sigma):
    _, obs, _, _, _ = make_case(20261207, 4, 0.5, 16, 0.001)
    with pytest.raises(ValueError):
        module.estimate(obs, spin_sigma_rad_s=sigma)
