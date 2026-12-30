import numpy as np
import pytest
from ping_pong_sim.estimation.bearing_aero import estimate
from ping_pong_sim.experiments.bearing.bearing_study import make_case


@pytest.mark.parametrize(
    'window,count,noise', [(0.1, 7, 0.0), (0.1, 7, 0.001), (0.5, 16, 0.0), (0.5, 16, 0.001)]
)
def test_cache_preserves_states_and_status(window, count, noise):
    _, obs, _, _, _ = make_case(20261207, 2, window, count, noise)
    a = estimate(obs, jacobian='sensitivity', angular_sigma_rad=max(noise, 1e-6))
    b = estimate(
        obs, jacobian='sensitivity', angular_sigma_rad=max(noise, 1e-6), cache_trajectory=True
    )
    np.testing.assert_allclose(a.position, b.position, rtol=1e-10, atol=1e-10)
    np.testing.assert_allclose(a.spin, b.spin, rtol=1e-10, atol=1e-8)
    assert a.status == b.status
    assert b.evaluations['flight_rollouts'] == 0


def test_cache_rejects_wrong_backend():
    _, obs, _, _, _ = make_case(20261207, 2, 0.1, 7, 0.0)
    with pytest.raises(ValueError):
        estimate(obs, cache_trajectory=True)
    with pytest.raises(TypeError):
        estimate(obs, cache_trajectory=1)
