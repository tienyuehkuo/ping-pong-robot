import numpy as np
import pytest

from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.physics.flight_sensitivities import predict_position_sensitivities
from ping_pong_sim.estimation.bearing_aero import _bearing_jacobian, estimate
from ping_pong_sim.physics.flight_sensitivities import _rhs_jvp
from ping_pong_sim.physics.forward_flight import _state_derivative, GRAVITY
from ping_pong_sim.physics.ball_physics import MASS, INERTIA


@pytest.mark.parametrize('w', [[0.0, 0.0, 249.75], [0.0, 0.0, 250.25], [10.0, 0.0, 0.0]])
def test_rhs_near_cap_and_axial_spin(w):
    x = np.r_[[1.0, 0.2, 2.0], [5.0, 0.0, 0.0], w]
    aero = Aerodynamics()

    def rhs(y):
        return _state_derivative(y, aero, np.asarray(GRAVITY), MASS, INERTIA)

    expected = np.column_stack(
        [(rhs(x + np.eye(9)[i] * 1e-4) - rhs(x - np.eye(9)[i] * 1e-4)) / 2e-4 for i in range(9)]
    )
    np.testing.assert_allclose(_rhs_jvp(x, np.eye(9), aero), expected, atol=2e-7, rtol=2e-5)


def test_cap_boundary_uses_unsaturated_one_sided_derivative():
    x = np.r_[[1.0, 0.2, 2.0], [5.0, 0.0, 0.0], [0.0, 0.0, 250.0]]
    aero = Aerodynamics()
    h = 1e-4
    tangent = np.eye(9)[:, 8:9]

    def rhs(y):
        return _state_derivative(y, aero, np.asarray(GRAVITY), MASS, INERTIA)

    expected = (rhs(x) - rhs(x - h * tangent[:, 0])) / h
    np.testing.assert_allclose(_rhs_jvp(x, tangent, aero)[:, 0], expected, atol=2e-8)


@pytest.mark.parametrize('aero', [Aerodynamics(lift_slope=0), Aerodynamics(max_lift_coefficient=0)])
def test_disabled_lift_has_no_spin_to_position_sensitivity(aero):
    state = BallState([1.0, 0.0, 1.0], [5.0, 0.0, 1.0], [0.0, 0.0, 0.0])
    _, J = predict_position_sensitivities(state, [0.0, 0.1], aerodynamics=aero)
    np.testing.assert_array_equal(J[:, :, 6:], 0.0)


def test_correlated_prior_full_residual_jacobian():
    x = np.r_[[2.0, -0.3, 1.0], [-5.0, 0.7, 2.0], [20.0, -30.0, 80.0]]
    times = np.array([0.0, 0.04, 0.1])
    chol = np.linalg.cholesky(np.array([[4.0, 1.0, 0.5], [1.0, 5.0, 0.0], [0.5, 0.0, 6.0]]) * 1e-4)
    prior = x[:3] + [0.01, -0.02, 0.03]

    def residual(y):
        p = np.array(
            [s.position for s in predict_states(BallState(y[:3], y[3:6], y[6:]), times, dt=0.01)]
        )
        return np.r_[
            (p / np.linalg.norm(p, axis=1)[:, None] / 0.001).ravel(),
            np.linalg.solve(chol, y[:3] - prior),
        ]

    p, dp = predict_position_sensitivities(BallState(x[:3], x[3:6], x[6:]), times)
    pj = np.zeros((3, 9))
    pj[:, :3] = np.linalg.solve(chol, np.eye(3))
    J = np.vstack((_bearing_jacobian(p, dp, 0.001), pj))
    expected = np.column_stack(
        [
            (residual(x + np.eye(9)[i] * 1e-4) - residual(x - np.eye(9)[i] * 1e-4)) / 2e-4
            for i in range(9)
        ]
    )
    np.testing.assert_allclose(J, expected, rtol=2e-5, atol=2e-6)


@pytest.mark.parametrize('spin', [[0.0, 0.0, 0.0], [20.0, -30.0, 80.0], [2000.0, -1000.0, 300.0]])
def test_discrete_position_and_bearing_jacobians(spin):
    x = np.r_[[2.0, -0.3, 1.0], [-5.0, 0.7, 2.0], spin]
    times = 3.0 + np.array([0.0, 0.017, 0.041, 0.1, 0.23])

    def positions(y):
        return np.array(
            [
                s.position
                for s in predict_states(BallState(y[:3], y[3:6], y[6:], 3.0), times, dt=0.01)
            ]
        )

    p, J = predict_position_sensitivities(BallState(x[:3], x[3:6], x[6:], 3.0), times)
    np.testing.assert_array_equal(p, positions(x))
    steps = np.r_[np.full(6, 1e-5), np.full(3, 1e-3)]
    finite, angular = [], []
    for i, h in enumerate(steps):
        offset = np.eye(9)[i] * h
        plus, minus = positions(x + offset), positions(x - offset)
        finite.append((plus - minus) / (2 * h))
        angular.append(
            (
                plus / np.linalg.norm(plus, axis=1)[:, None]
                - minus / np.linalg.norm(minus, axis=1)[:, None]
            )
            / (2 * h * 0.001)
        )
    np.testing.assert_allclose(J, np.stack(finite, axis=-1), rtol=3e-5, atol=3e-8)
    np.testing.assert_allclose(
        _bearing_jacobian(p, J, 0.001),
        np.stack(angular, axis=-1).reshape(-1, 9),
        rtol=3e-5,
        atol=3e-5,
    )
    if not np.any(spin):
        assert np.linalg.norm(J[-1, :, 6:]) > 1e-6


@pytest.mark.parametrize('prior', [False, True])
def test_explicit_estimator_exact_arc(prior):
    state = BallState([1.2, -0.5, 2.0], [4.0, 1.5, 0.7], [0.0, 0.0, 80.0])
    times = np.linspace(0, 0.7, 15)
    p = np.array([s.position for s in predict_states(state, times, dt=0.01)])
    u = p / np.linalg.norm(p, axis=1)[:, None]
    obs = np.column_stack((np.arccos(-u[:, 2]), np.arctan2(u[:, 1], u[:, 0]), times))
    kwargs = (
        dict(
            initial_position=state.position,
            initial_position_cov=np.array([[4.0, 1.0, 0.0], [1.0, 5.0, 0.0], [0.0, 0.0, 6.0]])
            * 1e-4,
        )
        if prior
        else {}
    )
    fit = estimate(obs, jacobian='sensitivity', max_nfev=70, **kwargs)
    np.testing.assert_allclose(
        fit.predict([0.9])[0], predict_states(state, [0.9], dt=0.01)[0].position, atol=1e-4
    )
    np.testing.assert_allclose(fit.spin, state.spin, atol=0.03)
    assert fit.evaluations['sensitivity_rollouts'] > 0


def test_sensitivity_validation_and_empty_samples():
    state = BallState([1.0, 0.0, 1.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    p, J = predict_position_sensitivities(state, [])
    assert p.shape == (0, 3) and J.shape == (0, 3, 9)
    for times, dt in [([-0.1], 0.01), ([0.1, 0.0], 0.01), ([np.nan], 0.01), ([0.0], 0.0)]:
        with pytest.raises(ValueError):
            predict_position_sensitivities(state, times, dt=dt)
    with pytest.raises(ValueError):
        estimate(np.zeros((5, 3)), jacobian='invalid')
