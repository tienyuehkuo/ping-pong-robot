import numpy as np
import pytest
from ping_pong_sim.experiments.bearing.bearing_uncertainty import forecast_scale, conformal_quantile


def test_correlated_forecast_covariance_matches_direct_inverse():
    rng = np.random.default_rng(33)
    j = rng.normal(size=(30, 9))
    f = rng.normal(size=(3, 9))
    expected = np.sqrt(np.trace(f @ np.linalg.inv(j.T @ j) @ f.T))
    assert forecast_scale(j, f) == pytest.approx(expected, rel=1e-12)
    assert forecast_scale(2 * j, f) == pytest.approx(expected / 2, rel=1e-12)


def test_rank_deficient_information_abstains():
    assert np.isinf(forecast_scale(np.zeros((12, 9)), np.ones((3, 9))))


def test_conformal_finite_sample_order_statistic():
    assert conformal_quantile(np.arange(1.0, 20.0)) == 19.0
    assert np.isinf(conformal_quantile(np.arange(1.0, 11.0)))
    assert conformal_quantile(np.zeros(100)) == 0.0


@pytest.mark.parametrize('scores', [[], [-1], [np.nan]])
def test_invalid_scores_rejected(scores):
    with pytest.raises(ValueError):
        conformal_quantile(scores)
