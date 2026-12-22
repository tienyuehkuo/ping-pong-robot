import numpy as np
import pytest
from ping_pong_sim.experiments.bearing.bearing_robustness import (
    innovations,
    make_observations,
    SCENARIOS,
)


def test_ar1_is_stationary_and_correlated():
    z = innovations(60000, 0.8, 123)
    assert np.allclose(z.var(axis=0), 1, atol=0.06)
    assert np.corrcoef(z[:-1, 0], z[1:, 0])[0, 1] == pytest.approx(0.8, abs=0.02)
    assert np.allclose(innovations(50, 0, 2), np.random.default_rng(2).normal(size=(50, 3)))


def test_scenarios_share_launch_but_change_measurements():
    data = [make_observations(0, 0.3, 37, s) for s in SCENARIOS]
    for state, obs, truth, h in data:
        assert np.array_equal(state.to_vector(), data[0][0].to_vector())
        assert obs.shape == (37, 3) and np.isfinite(obs).all()
        assert np.array_equal(obs[:, 2], np.linspace(0, 0.3, 37))
    assert len({d[3] for d in data}) == 6
    assert np.array_equal(data[-1][2], data[0][2])
    assert not np.allclose(data[1][2], data[0][2])


def test_repeatability_and_invalid_scenario():
    a = make_observations(1, 0.3, 37, 'matched')
    b = make_observations(1, 0.3, 37, 'matched')
    assert a[3] == b[3] and np.array_equal(a[1], b[1])
    with pytest.raises(ValueError):
        make_observations(0, 0.3, 37, 'invalid')
    with pytest.raises(ValueError):
        innovations(10, 1, 0)
