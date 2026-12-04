import numpy as np
import pytest

from ping_pong_sim.ball_physics import Aerodynamics
from ping_pong_sim.forward_flight import BallState, GRAVITY, predict_states
from ping_pong_sim.bearing_aero import directions, estimate


def observations(state, times, aerodynamics=Aerodynamics()):
    points = np.array([s.position for s in predict_states(state, times, dt=.01, aerodynamics=aerodynamics)])
    rays = points / np.linalg.norm(points, axis=1)[:, None]
    theta = np.arccos(np.clip(-rays[:, 2], -1, 1))
    phi = np.arctan2(rays[:, 1], rays[:, 0])
    return np.column_stack((theta, phi, times))


def test_direction_convention_is_right_handed_z_up():
    np.testing.assert_allclose(directions([0, np.pi/2], [0, 0]), [[0, 0, -1], [1, 0, 0]], atol=1e-14)
    np.testing.assert_allclose(directions([np.pi/2], [np.pi/2]), [[0, 1, 0]], atol=1e-14)


@pytest.mark.parametrize("obs", [np.zeros((4, 3)), np.zeros((5, 2)), np.full((5, 3), np.nan)])
def test_rejects_invalid_observations(obs):
    with pytest.raises(ValueError):
        estimate(obs)


def test_rejects_invalid_angles_timestamps_and_sigma():
    base = np.column_stack((np.ones(5), np.zeros(5), np.arange(5.)))
    bad = base.copy(); bad[0, 0] = 4
    with pytest.raises(ValueError): estimate(bad)
    bad = base.copy(); bad[2, 2] = bad[1, 2]
    with pytest.raises(ValueError): estimate(bad)
    with pytest.raises(ValueError): estimate(base, angular_sigma_rad=0)


@pytest.mark.parametrize("spin", [np.zeros(3), np.array([0., 0., 80.])])
def test_estimates_synthetic_aerodynamic_arc(spin):
    truth = BallState([1.2, -.5, 2.0], [4.0, 1.5, .7], spin)
    times = np.linspace(0, .7, 15)
    obs = observations(truth, times)
    fitted = estimate(obs, dt=.01, max_nfev=70)
    pred = fitted.predict(times)
    rays_true = np.array([s.position for s in predict_states(truth, times, dt=.01)])
    rays_true /= np.linalg.norm(rays_true, axis=1)[:, None]
    ray_fit = pred / np.linalg.norm(pred, axis=1)[:, None]
    assert np.sqrt(np.mean(np.arccos(np.clip(np.sum(rays_true*ray_fit, axis=1), -1, 1))**2)) < 2e-3
    assert fitted.angular_rms_rad < 2e-3
    assert fitted.position.shape == fitted.velocity.shape == fitted.spin.shape == (3,)
    assert fitted.status in {"ok", "ill_conditioned", "spin_at_bound", "weak_spin"}
    np.testing.assert_allclose(fitted.spin, spin, atol=.01)
    np.testing.assert_allclose(fitted.position, truth.position, atol=1e-4)


def test_zero_magnus_reports_spin_unobservable_and_predict_matches_shared_kernel():
    aero = Aerodynamics(lift_slope=0)
    truth = BallState([1., .2, 2.], [3., .5, 1.], [20., -30., 50.])
    times = np.linspace(0, .5, 10)
    obs = observations(truth, times, aero)
    result = estimate(obs, aerodynamics=aero, dt=.01, max_nfev=30)
    assert result.status in {"spin_unobservable", "ill_conditioned"}
    expected = np.array([s.position for s in predict_states(
        BallState(result.position, result.velocity, result.spin, result.epoch), times,
        aerodynamics=aero, dt=result.dt, gravity=GRAVITY)])
    np.testing.assert_allclose(result.predict(times), expected)
