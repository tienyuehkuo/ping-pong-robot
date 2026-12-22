import numpy as np
import pytest
from ping_pong_sim.estimation.bearing_reduced import estimate, reduced_map, _spin_basis
from ping_pong_sim.estimation.bearing_aero import directions
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.physics.ball_physics import Aerodynamics


def _obs(spin=np.zeros(3)):
    ts = np.linspace(0, 0.18, 19)
    states = predict_states(
        BallState(
            np.array([1.0, -0.4, 2.0]), np.array([2.0, 1.0, -1.0]), np.asarray(spin, float), 0.0
        ),
        ts,
        dt=0.01,
    )
    p = np.array([s.position for s in states])
    r = np.linalg.norm(p, axis=1)
    return np.column_stack((np.arccos(-p[:, 2] / r), np.arctan2(p[:, 1], p[:, 0]), ts))


def test_reduced_map_chain_rule_dimensions_and_derivative():
    basis = _spin_basis([2.0, 1.0, -1.0])
    x = np.array([1.0, -0.4, 2.0, 2.0, 1.0, -1.0, 120.0, -70.0])
    ts = np.array([0.0, 0.05, 0.1])
    p, j = reduced_map(x, basis, 0.0, ts, mode='transverse')
    assert p.shape == (3, 3) and j.shape == (3, 3, 8)
    eps = 1e-4
    for k in range(8):
        dx = np.eye(8)[k] * eps
        fd = (
            reduced_map(x + dx, basis, 0.0, ts, mode='transverse')[0]
            - reduced_map(x - dx, basis, 0.0, ts, mode='transverse')[0]
        ) / (2 * eps)
        np.testing.assert_allclose(j[:, :, k], fd, rtol=2e-3, atol=2e-5)
    p0, j0 = reduced_map(x[:6], basis, 0.0, ts, mode='zero')
    assert p0.shape == (3, 3) and j0.shape == (3, 3, 6)


def test_gravity_seed_reflects_z_and_spin_plane_fixed():
    b = _spin_basis([2.0, -3.0, 4.0])
    assert b.shape == (3, 2)
    np.testing.assert_allclose(
        np.array([2.0, -3.0, 4.0]) / np.linalg.norm([2.0, -3.0, 4.0]) @ b, [0.0, 0.0], atol=1e-14
    )
    np.testing.assert_allclose(directions([0.0, np.pi], [0.0, 0.0])[:, 2], [-1.0, 1.0])
    obs = _obs()
    result = estimate(obs, mode='zero', max_nfev=20)
    np.testing.assert_array_equal(result.spin, np.zeros(3))


def test_zero_spin_recovery_status_and_prediction():
    obs = _obs()
    result = estimate(obs, mode='zero', max_nfev=60)
    assert result.status in ('model_restricted', 'not_converged')
    assert result.rank <= 6 and result.state_std is None
    assert result.evaluations['parameter_count'] == 6
    truth = predict_states(
        BallState([1.0, -0.4, 2.0], [2.0, 1.0, -1.0], np.zeros(3)), [0.38], dt=0.01
    )[0].position
    np.testing.assert_allclose(result.predict([0.38])[0], truth, atol=0.001)


def test_transverse_dimensions_and_validation():
    r = estimate(_obs(), mode='transverse', max_nfev=8)
    assert r.status in ('model_restricted', 'not_converged') and r.state_std is None
    assert r.evaluations['parameter_count'] == 8 and r.rank <= 8
    for kwargs in ({'mode': 'axial'}, {'angular_sigma_rad': 0}, {'dt': 0}, {'max_nfev': 0}):
        with pytest.raises(ValueError):
            estimate(_obs(), **kwargs)
    with pytest.raises(ValueError):
        estimate(np.zeros((4, 3)))
