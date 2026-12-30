import numpy as np
import pytest

from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.forward_flight import BallState, GRAVITY, predict_states
from ping_pong_sim.estimation.bearing_aero import directions, estimate


def observations(state, times, aerodynamics=Aerodynamics()):
    points = np.array(
        [s.position for s in predict_states(state, times, dt=0.01, aerodynamics=aerodynamics)]
    )
    rays = points / np.linalg.norm(points, axis=1)[:, None]
    theta = np.arccos(np.clip(-rays[:, 2], -1, 1))
    phi = np.arctan2(rays[:, 1], rays[:, 0])
    return np.column_stack((theta, phi, times))


def test_direction_convention_is_right_handed_z_up():
    np.testing.assert_allclose(
        directions([0, np.pi / 2], [0, 0]), [[0, 0, -1], [1, 0, 0]], atol=1e-14
    )
    np.testing.assert_allclose(directions([np.pi / 2], [np.pi / 2]), [[0, 1, 0]], atol=1e-14)


@pytest.mark.parametrize('obs', [np.zeros((4, 3)), np.zeros((5, 2)), np.full((5, 3), np.nan)])
def test_rejects_invalid_observations(obs):
    with pytest.raises(ValueError):
        estimate(obs)


def test_rejects_invalid_angles_timestamps_and_sigma():
    base = np.column_stack((np.ones(5), np.zeros(5), np.arange(5.0)))
    bad = base.copy()
    bad[0, 0] = 4
    with pytest.raises(ValueError):
        estimate(bad)
    bad = base.copy()
    bad[2, 2] = bad[1, 2]
    with pytest.raises(ValueError):
        estimate(bad)
    with pytest.raises(ValueError):
        estimate(base, angular_sigma_rad=0)


@pytest.mark.parametrize('spin', [np.zeros(3), np.array([0.0, 0.0, 80.0])])
def test_estimates_synthetic_aerodynamic_arc(spin):
    truth = BallState([1.2, -0.5, 2.0], [4.0, 1.5, 0.7], spin)
    times = np.linspace(0, 0.7, 15)
    obs = observations(truth, times)
    fitted = estimate(obs, dt=0.01, max_nfev=70)
    pred = fitted.predict(times)
    rays_true = np.array([s.position for s in predict_states(truth, times, dt=0.01)])
    rays_true /= np.linalg.norm(rays_true, axis=1)[:, None]
    ray_fit = pred / np.linalg.norm(pred, axis=1)[:, None]
    assert (
        np.sqrt(np.mean(np.arccos(np.clip(np.sum(rays_true * ray_fit, axis=1), -1, 1)) ** 2)) < 2e-3
    )
    assert fitted.angular_rms_rad < 2e-3
    assert fitted.position.shape == fitted.velocity.shape == fitted.spin.shape == (3,)
    assert fitted.status in {'ok', 'ill_conditioned', 'spin_at_bound', 'weak_spin'}
    np.testing.assert_allclose(fitted.spin, spin, atol=0.01)
    np.testing.assert_allclose(fitted.position, truth.position, atol=1e-4)


def test_zero_magnus_reports_spin_unobservable_and_predict_matches_shared_kernel():
    aero = Aerodynamics(lift_slope=0)
    truth = BallState([1.0, 0.2, 2.0], [3.0, 0.5, 1.0], [20.0, -30.0, 50.0])
    times = np.linspace(0, 0.5, 10)
    obs = observations(truth, times, aero)
    result = estimate(obs, aerodynamics=aero, dt=0.01, max_nfev=30)
    assert result.status in {'spin_unobservable', 'ill_conditioned'}
    expected = np.array(
        [
            s.position
            for s in predict_states(
                BallState(result.position, result.velocity, result.spin, result.epoch),
                times,
                aerodynamics=aero,
                dt=result.dt,
                gravity=GRAVITY,
            )
        ]
    )
    np.testing.assert_allclose(result.predict(times), expected)


@pytest.mark.parametrize(
    'kwargs',
    [
        dict(initial_position=[1.0, 0.0, 1.0]),
        dict(initial_position_cov=np.eye(3)),
        dict(initial_position=[1.0, 2.0], initial_position_cov=np.eye(3)),
        dict(initial_position=[1.0, np.nan, 1.0], initial_position_cov=np.eye(3)),
        dict(initial_position=[1.0, 0.0, 1.0], initial_position_cov=np.ones(3)),
        dict(initial_position=[1.0, 0.0, 1.0], initial_position_cov=np.diag([1.0, 0.0, 1.0])),
        dict(initial_position=[1.0, 0.0, 1.0], initial_position_cov=-np.eye(3)),
        dict(initial_position=[1.0, 0.0, 1.0], initial_position_cov=np.full((3, 3), np.nan)),
        dict(
            initial_position=[1.0, 0.0, 1.0],
            initial_position_cov=[[1.0, 0.1, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        ),
    ],
)
def test_rejects_invalid_position_prior(kwargs):
    obs = observations(
        BallState([2.0, 0.2, 1.0], [-3.0, 0.0, 1.0], [0.0, 0.0, 0.0]), np.linspace(0, 0.1, 7)
    )
    with pytest.raises(ValueError):
        estimate(obs, **kwargs)


def test_position_prior_is_soft_and_uses_its_covariance():
    state = BallState([2.0, 0.2, 1.0], [-3.0, 0.4, 1.0], [0.0, 0.0, 0.0])
    times = np.linspace(5.0, 5.2, 9)
    state = BallState(state.position, state.velocity, state.spin, times[0])
    obs = observations(state, times)
    anchor = state.position + [0.08, -0.04, 0.03]
    # Correlated covariance exercises full Gaussian whitening, not just diagonal sigma.
    shape = np.array([[1.0, 0.4, 0.0], [0.4, 2.0, 0.2], [0.0, 0.2, 1.0]])
    aero = Aerodynamics(lift_slope=0)
    strong = estimate(
        obs,
        aerodynamics=aero,
        initial_position=anchor,
        initial_position_cov=shape * 1e-8,
        max_nfev=70,
    )
    weak = estimate(
        obs,
        aerodynamics=aero,
        initial_position=anchor,
        initial_position_cov=shape * 1e4,
        max_nfev=70,
    )
    assert np.linalg.norm(strong.position - anchor) < 0.002
    assert np.linalg.norm(weak.position - state.position) < 0.002
    assert np.linalg.norm(weak.position - anchor) > 0.05
    assert strong.epoch == times[0]
    assert strong.status == weak.status == 'spin_unobservable'


def test_position_prior_does_not_replace_exact_flight_or_change_inputs():
    state = BallState([1.2, -0.5, 2.0], [4.0, 1.5, 0.7], [0.0, 0.0, 80.0])
    times = np.linspace(0, 0.7, 15)
    obs = observations(state, times)
    prior = state.position.copy()
    cov = np.diag([0.02, 0.03, 0.05]) ** 2
    before_obs, before_prior, before_cov = obs.copy(), prior.copy(), cov.copy()
    fit = estimate(obs, initial_position=prior, initial_position_cov=cov, max_nfev=70)
    np.testing.assert_allclose(fit.position, state.position, atol=1e-4)
    np.testing.assert_allclose(fit.spin, state.spin, atol=0.02)
    future = [0.9]
    expected = predict_states(state, future, dt=0.01)[0].position
    np.testing.assert_allclose(fit.predict(future)[0], expected, atol=1e-4)
    assert fit.state_std is not None
    assert np.all(fit.state_std[:3] <= np.sqrt(np.diag(cov)) * 1.001)
    np.testing.assert_array_equal(obs, before_obs)
    np.testing.assert_array_equal(prior, before_prior)
    np.testing.assert_array_equal(cov, before_cov)


@pytest.mark.parametrize(
    'kwargs',
    [
        {'min_range_m': 1.0},
        {'range_sigma_m': 0.1},
        {'min_range_m': 0.0, 'range_sigma_m': 0.1},
        {'min_range_m': 1.0, 'range_sigma_m': 0.0},
        {'min_range_m': np.nan, 'range_sigma_m': 0.1},
    ],
)
def test_rejects_invalid_range_penalty(kwargs):
    obs = observations(
        BallState([2.0, 0.2, 1.0], [-3.0, 0.0, 1.0], [0.0, 0.0, 0.0]), np.linspace(0, 0.1, 7)
    )
    with pytest.raises(ValueError):
        estimate(obs, **kwargs)


def test_opt_in_range_penalty_sensitivity_matches_finite_difference():
    state = BallState([1.2, -0.5, 2.0], [4.0, 1.5, 0.7], [0.0, 0.0, 30.0])
    times = np.linspace(0, 0.45, 10)
    obs = observations(state, times)
    common = dict(min_range_m=1.0, range_sigma_m=0.1, max_nfev=35)
    fd = estimate(obs, jacobian='finite_difference', **common)
    sens = estimate(obs, jacobian='sensitivity', **common)
    np.testing.assert_allclose(sens.position, fd.position, atol=2e-3)
    assert (
        np.min(np.sum(sens.predict(times) * directions(obs[:, 0], obs[:, 1]), axis=1)) >= 1 - 1e-6
    )


def test_range_penalty_with_prior_keeps_quadratic_terms_and_default_path():
    state = BallState([1.2, -0.5, 2.0], [4.0, 1.5, 0.7], [0.0, 0.0, 0.0])
    times = np.linspace(0, 0.4, 9)
    obs = observations(state, times)
    plain = estimate(obs, aerodynamics=Aerodynamics(lift_slope=0), max_nfev=35)
    default = estimate(
        obs,
        aerodynamics=Aerodynamics(lift_slope=0),
        min_range_m=None,
        range_sigma_m=None,
        max_nfev=35,
    )
    np.testing.assert_array_equal(plain.position, default.position)
    prior = state.position + [0.01, 0.0, 0.0]
    fit = estimate(
        obs,
        aerodynamics=Aerodynamics(lift_slope=0),
        initial_position=prior,
        initial_position_cov=np.eye(3) * 0.01,
        min_range_m=0.5,
        range_sigma_m=0.1,
        max_nfev=35,
    )
    assert np.isfinite(fit.position).all()
    assert (
        np.min(np.sum(fit.predict(times) * directions(obs[:, 0], obs[:, 1]), axis=1)) >= 0.5 - 1e-6
    )
