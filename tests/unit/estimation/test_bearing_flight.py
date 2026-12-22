import numpy as np
import pytest
from ping_pong_sim.estimation.bearing_flight import directions, estimate


def observations(p, v, times):
    xyz = (
        np.asarray(p)
        + times[:, None] * np.asarray(v)
        + np.array([0, 0, 4.905]) * times[:, None] ** 2
    )
    u = xyz / np.linalg.norm(xyz, axis=1)[:, None]
    return np.column_stack(
        (np.arccos(np.clip(u[:, 2], -1, 1)), np.arctan2(u[:, 1], u[:, 0]), times)
    )


@pytest.mark.parametrize('seed', range(30))
def test_exact_recovery_and_future(seed):
    rng = np.random.default_rng(seed)
    p = rng.uniform([2, -2, -2], [8, 2, 2])
    v = rng.uniform(-4, 4, 3)
    times = np.arange(16) / 30
    result = estimate(observations(p, v, times), angular_sigma_rad=1e-8)
    assert result.status == 'ok'
    np.testing.assert_allclose(result.position, p, atol=1e-7)
    np.testing.assert_allclose(result.velocity, v, atol=1e-7)
    np.testing.assert_allclose(
        result.predict(0.8), p + 0.8 * v + np.array([0, 0, 4.905]) * 0.8**2, atol=1e-7
    )


def test_yaw_wrap_and_epoch():
    obs = observations([-4, 0.1, -1], [1, -1, 0], np.arange(16) / 30)
    base = estimate(obs)
    obs[:, 1] += 2 * np.pi
    obs[:, 2] += 100
    result = estimate(obs)
    np.testing.assert_allclose(result.predict(100.7), base.predict(0.7), atol=1e-8)


def test_vertical_unobservable():
    obs = np.column_stack((np.zeros(10), np.zeros(10), np.arange(10) / 30))
    with pytest.raises(ValueError, match='unobservable'):
        estimate(obs)


def test_noisy_and_missing():
    rng = np.random.default_rng(43)
    t = np.arange(16) / 30
    obs = observations([4, 1, -1], [-2, 1, -2], t)
    obs[:, :2] += rng.normal(0, 1e-4, (16, 2))
    obs = obs[::2]
    result = estimate(obs, angular_sigma_rad=1e-4)
    assert (
        np.linalg.norm(result.predict(0.7) - np.array([2.6, 1.7, -1 - 1.4 + 4.905 * 0.7**2])) < 0.15
    )
    assert np.all(np.isfinite(result.state_std))


@pytest.mark.parametrize(
    'obs',
    [[], [[1, 0, 0]] * 3, [[float('nan'), 0, i] for i in range(3)], [[4, 0, i] for i in range(3)]],
)
def test_invalid(obs):
    with pytest.raises(ValueError):
        estimate(obs)


def test_direction_convention():
    np.testing.assert_allclose(directions(np.pi / 2, 0), [1, 0, 0], atol=1e-15)


def test_weak_depth_warning():
    obs = observations([5, 1, -1], [-1, 0.2, 0], np.arange(6) / 30)
    result = estimate(obs, angular_sigma_rad=0.1)
    assert result.status == 'weak_depth'
