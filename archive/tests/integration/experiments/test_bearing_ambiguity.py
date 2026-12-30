import numpy as np
from ping_pong_sim.experiments.bearing.bearing_ambiguity import (
    unit_jacobian,
    boundary_step,
    search,
    compare,
    LOWER,
    UPPER,
)
from ping_pong_sim.experiments.bearing.bearing_study import make_case
from ping_pong_sim.physics.forward_flight import BallState


def test_unit_derivative():
    p = np.array([[2.0, 1.0, 3.0]])
    _, j = unit_jacobian(p, np.eye(3)[None])
    for k in range(3):
        delta = np.eye(3)[k] * 1e-6
        plus = (p + delta) / np.linalg.norm(p + delta, axis=1)[:, None]
        minus = (p - delta) / np.linalg.norm(p - delta, axis=1)[:, None]
        np.testing.assert_allclose(j[:, :, k], (plus - minus) / 2e-6, atol=1e-9)


def test_boundary_step():
    x = (LOWER + UPPER) / 2
    d = np.arange(1.0, 10.0)
    step = boundary_step(x, d)
    assert np.all(x + step * d <= UPPER + 1e-12)
    assert np.any(x + (step + 1e-6) * d > UPPER)


def test_search_verifies_nonlinear_pair_within_support():
    state, *_ = make_case(20261210, 0, 0.1, 7, 0.0)
    times = np.linspace(0.0, 0.1, 7)
    result = search(state, times)
    x = np.array(result['alternative_state'])
    assert np.all((x >= LOWER - 1e-12) & (x <= UPPER + 1e-12))
    assert result['whitened_separation'] <= 2.0
    assert result['future_separation_m'] > 0.0
    verified = compare(state, BallState(x[:3], x[3:6], x[6:]), times)
    for key, value in verified.items():
        np.testing.assert_allclose(result[key], value, rtol=1e-12, atol=1e-12)
