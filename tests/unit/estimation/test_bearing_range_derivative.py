"""Inspect the actual optimizer objective/Jacobian, not only final fit parity."""

import numpy as np
from ping_pong_sim.estimation import bearing_aero as module
from ping_pong_sim.physics.forward_flight import BallState
from test_bearing_aero import observations


def test_active_range_full_jacobian_and_robust_loss(monkeypatch):
    original = module.least_squares
    inspected = []

    def inspect(fun, x0, **kwargs):
        jac = kwargs['jac']
        probe = np.array([0.15, 0.03, 0.05, 0.2, -0.1, 0.3, 12.0, -8.0, 5.0])
        h = 1e-6
        fd = np.column_stack(
            [
                (fun(probe + np.eye(9)[j] * h) - fun(probe - np.eye(9)[j] * h)) / (2 * h)
                for j in range(9)
            ]
        )
        exact = jac(probe)
        np.testing.assert_allclose(exact, fd, rtol=2e-5, atol=2e-4)
        assert np.linalg.norm(exact[-9:]) > 0
        if callable(kwargs['loss']):
            z = np.full(len(fun(probe)), 1e6)
            rho = kwargs['loss'](z)
            # Last 3 prior +9 range rows remain quadratic, not robustified.
            np.testing.assert_array_equal(rho[0, -12:], z[-12:])
            np.testing.assert_array_equal(rho[1, -12:], np.ones(12))
            np.testing.assert_array_equal(rho[2, -12:], np.zeros(12))
            assert np.all(rho[1, :27] < 0.01)
        inspected.append(kwargs['loss'])
        return original(fun, x0, **kwargs)

    monkeypatch.setattr(module, 'least_squares', inspect)
    state = BallState([1.2, -0.5, 2.0], [4.0, 1.5, 0.7], [0.0, 0.0, 30.0])
    obs = observations(state, np.linspace(0, 0.4, 9))
    module.estimate(
        obs,
        jacobian='sensitivity',
        initial_position=state.position,
        initial_position_cov=np.eye(3) * 0.01,
        min_range_m=0.5,
        range_sigma_m=0.001,
        max_nfev=35,
    )
    assert len(inspected) == 2 and callable(inspected[1])
