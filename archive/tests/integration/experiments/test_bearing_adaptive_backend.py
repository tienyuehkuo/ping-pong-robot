import numpy as np
import pytest
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.experiments.bearing.bearing_study import make_case


def test_invalid_backend_rejected():
    with pytest.raises(ValueError, match='integration'):
        estimate(np.zeros((5, 3)), integration='invalid')


@pytest.mark.parametrize('cache', [False, True])
def test_adaptive_full_fit_matches_rk4_on_clean_arc(cache):
    _, obs, target, *_ = make_case(20261212, 0, 0.5, 16, 0.0)
    common = dict(
        jacobian='sensitivity', angular_sigma_rad=1e-6, spin_sigma_rad_s=100, max_nfev=100
    )
    baseline = estimate(obs, **common)
    result = estimate(obs, **common, integration='adaptive', cache_trajectory=cache)
    np.testing.assert_allclose(result.predict([0.7]), baseline.predict([0.7]), atol=0.01, rtol=0)
    assert np.linalg.norm(result.predict([0.7])[0] - target) < 0.1


def test_rk4_remains_default():
    _, obs, *_ = make_case(20261212, 0, 0.1, 13, 0.001)
    common = dict(jacobian='sensitivity', spin_sigma_rad_s=100, max_nfev=3)
    first = estimate(obs, **common)
    second = estimate(obs, **common, integration='rk4')
    np.testing.assert_array_equal(first.position, second.position)
    np.testing.assert_array_equal(first.spin, second.spin)


def test_linear_gravity_seed_exact_and_right_handed():
    from ping_pong_sim.estimation.bearing_aero import _linear_gravity_seed, GRAVITY

    t = np.linspace(0.0, 0.3, 15)
    p = np.array([3.0, 0.2, 1.3])
    v = np.array([-5.0, 0.3, 2.0])
    points = p + t[:, None] * v + 0.5 * t[:, None] ** 2 * GRAVITY
    u = points / np.linalg.norm(points, axis=1)[:, None]
    pp, vv = _linear_gravity_seed(u, t)
    np.testing.assert_allclose(pp, p, atol=1e-10)
    np.testing.assert_allclose(vv, v, atol=1e-10)


def test_linear_initialization_skips_nonlinear_gravity(monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError('nonlinear gravity fit invoked')

    monkeypatch.setattr('ping_pong_sim.estimation.bearing_flight.estimate', forbidden)
    _, obs, *_ = make_case(20261213, 0, 0.5, 61, 0.001)
    fit = estimate(
        obs,
        initialization='gravity_linear',
        integration='adaptive',
        integration_rtol=1e-5,
        integration_atol=1e-7,
        cache_trajectory=True,
        jacobian='sensitivity',
        spin_sigma_rad_s=100,
        max_nfev=3,
    )
    assert np.isfinite(fit.position).all()


@pytest.mark.parametrize(
    'kwargs', [dict(integration_rtol=0.0), dict(integration_atol=float('nan'))]
)
def test_reject_invalid_integration_tolerances(kwargs):
    with pytest.raises(ValueError, match='tolerances'):
        estimate(np.zeros((5, 3)), **kwargs)
