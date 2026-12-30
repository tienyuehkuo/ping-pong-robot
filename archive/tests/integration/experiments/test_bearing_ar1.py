import numpy as np
import pytest
from ping_pong_sim.estimation import bearing_aero as module
from ping_pong_sim.experiments.bearing.bearing_study import make_case


def test_ar1_rho_zero_matches_default_exactly():
    _, obs, *_ = make_case(20261227, 0, 0.3, 37, 0.001)
    common = dict(jacobian='sensitivity', spin_sigma_rad_s=100, max_nfev=15)
    a = module.estimate(obs, **common)
    b = module.estimate(obs, bearing_ar1_rho=0.0, **common)
    np.testing.assert_array_equal(a.position, b.position)
    np.testing.assert_array_equal(a.velocity, b.velocity)
    np.testing.assert_array_equal(a.spin, b.spin)
    assert a.status == b.status


def test_ar1_jacobian_matches_finite_differences_and_preserves_priors(monkeypatch):
    real = module.least_squares
    checked = []

    def inspect(fun, x0, **kwargs):
        jac = kwargs['jac']
        probe = x0.copy()
        probe[6:] = [15.0, -20.0, 35.0]
        h = 1e-6
        fd = np.column_stack(
            [
                (fun(probe + np.eye(9)[j] * h) - fun(probe - np.eye(9)[j] * h)) / (2 * h)
                for j in range(9)
            ]
        )
        exact = jac(probe)
        np.testing.assert_allclose(exact, fd, rtol=3e-5, atol=3e-4)
        # Spin prior rows (last 3) must remain unweighted by AR1.
        np.testing.assert_allclose(
            exact[-3:], np.column_stack((np.zeros((3, 6)), np.eye(3) / 100.0))
        )
        checked.append(1)
        return real(fun, x0, **kwargs)

    monkeypatch.setattr(module, 'least_squares', inspect)
    _, obs, *_ = make_case(20261227, 0, 0.3, 15, 0.001)
    fit = module.estimate(
        obs, jacobian='sensitivity', spin_sigma_rad_s=100, bearing_ar1_rho=0.8, max_nfev=3
    )
    assert len(checked) == 2 and np.isfinite(fit.position).all()


@pytest.mark.parametrize('rho', [-0.1, 0.99, 1.0, float('nan'), float('inf')])
def test_invalid_ar1_rho_rejected(rho):
    _, obs, *_ = make_case(20261227, 0, 0.1, 7, 0.001)
    with pytest.raises(ValueError, match='bearing_ar1_rho'):
        module.estimate(obs, bearing_ar1_rho=rho)
