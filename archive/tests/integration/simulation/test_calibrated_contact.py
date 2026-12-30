import numpy as np
import pytest
from ping_pong_sim.physics.calibrated_contact import (
    CalibratedContactLaw,
    predict_calibrated_contact,
    fit_contact_law,
)
from ping_pong_sim.physics.surface_contact import (
    SurfaceContact,
    ContactLaw,
    predict_contact,
    BallProperties,
)


@pytest.mark.parametrize('beta', [0, 0.25, 1])
def test_impulse_bounds_and_energy(beta):
    b = BallProperties()
    s = SurfaceContact()
    v = np.array([4.0, 2.0, -8.0])
    w = np.array([20.0, -100.0, 30.0])
    p = predict_calibrated_contact(v, w, s, CalibratedContactLaw(0.8, 0.3, beta))
    assert np.linalg.norm(p.tangential_impulse) <= 0.3 * p.normal_impulse + 1e-12
    np.testing.assert_allclose(p.spin - w, np.cross(-b.radius * s.normal, p.impulse) / b.inertia)
    assert p.relative_energy_change <= 1e-12


def test_baseline_equivalence_and_invariance():
    rng = np.random.default_rng(417)
    for _ in range(30):
        v = rng.normal(size=3)
        v[2] = -abs(v[2])
        w = rng.normal(size=3) * 100
        a = predict_contact(v, w, SurfaceContact(), ContactLaw(0.8, 0.3))
        b = predict_calibrated_contact(v, w, SurfaceContact(), CalibratedContactLaw(0.8, 0.3, 1))
        np.testing.assert_allclose(a.velocity, b.velocity, atol=1e-12)
        np.testing.assert_allclose(a.spin, b.spin, atol=1e-12)
        shift = rng.normal(size=3)
        c = predict_calibrated_contact(
            v + shift, w, SurfaceContact(velocity=shift), CalibratedContactLaw(0.8, 0.3, 1)
        )
        np.testing.assert_allclose(c.velocity, b.velocity + shift, atol=1e-12)


@pytest.mark.parametrize('beta', [-1, 1.1, float('nan')])
def test_invalid(beta):
    with pytest.raises(ValueError):
        CalibratedContactLaw(0.8, 0.3, beta)


def test_no_impact():
    p = predict_calibrated_contact(
        [1, 2, 3], [0, 0, 0], SurfaceContact(), CalibratedContactLaw(0.8, 0.3, 0.2)
    )
    assert p.regime == 'no_impact'
    np.testing.assert_array_equal(p.velocity, [1, 2, 3])


def test_synthetic_recovery():
    truth = CalibratedContactLaw(0.85, 0.08, 0.3)
    rows = []
    for vn in (2, 5, 10):
        for vt in (1, 5, 15):
            v = [vt, 0, -vn]
            p = predict_calibrated_contact(v, [0, 0, 0], SurfaceContact(), truth)
            rows.append(
                dict(
                    velocity=v,
                    spin=[0, 0, 0],
                    normal=[0, 0, 1],
                    surface_velocity=[0, 0, 0],
                    actual_velocity=p.velocity,
                )
            )
    fitted, info = fit_contact_law(rows)
    assert info['success']
    np.testing.assert_allclose(
        [fitted.restitution, fitted.friction, fitted.slip_removal], [0.85, 0.08, 0.3], atol=1e-5
    )


def test_rotation_covariance():
    from scipy.spatial.transform import Rotation

    q = Rotation.from_rotvec([0.3, -0.5, 0.7]).as_matrix()
    v = np.array([3.0, -2.0, -6.0])
    w = np.array([40.0, -30.0, 20.0])
    u = np.array([0.2, 0.3, 0.4])
    law = CalibratedContactLaw(0.85, 0.3, 0.26)
    n = np.array([0.0, 0.0, 1.0])
    a = predict_calibrated_contact(v, w, SurfaceContact(normal=n, velocity=u), law)
    b = predict_calibrated_contact(q @ v, q @ w, SurfaceContact(normal=q @ n, velocity=q @ u), law)
    np.testing.assert_allclose(b.velocity, q @ a.velocity, atol=1e-12)
    np.testing.assert_allclose(b.spin, q @ a.spin, atol=1e-12)


def test_dispatch_and_world_independence(monkeypatch):
    from ping_pong_sim.physics.calibrated_contact import predict_controller_contact
    from ping_pong_sim.planning.direct_contact import predict_contact as controller
    import ping_pong_sim.simulation.interception_dynamics as world

    def forbidden(*args, **kwargs):
        raise AssertionError('world oracle called')

    monkeypatch.setattr(world, 'execute', forbidden)
    law = CalibratedContactLaw(0.85, 0.3, 0.26)
    p = controller([3, 0, -8], [0, 0, 0], SurfaceContact(), law)
    q = predict_controller_contact([3, 0, -8], [0, 0, 0], SurfaceContact(), law)
    np.testing.assert_allclose(p.velocity, q.velocity)
    baseline = predict_controller_contact(
        [3, 0, -8], [0, 0, 0], SurfaceContact(), ContactLaw(0.8, 0.3)
    )
    ref = predict_contact([3, 0, -8], [0, 0, 0], SurfaceContact(), ContactLaw(0.8, 0.3))
    np.testing.assert_allclose(baseline.velocity, ref.velocity)


def test_direct_search_accepts_calibrated_law():
    from ping_pong_sim.planning.direct_contact import search_direct_contact, DirectContactConfig
    from ping_pong_sim.physics.forward_flight import BallState
    from ping_pong_sim.planning.inverse_shot import ShotTarget, PositionGoal

    state = BallState([0.75, 0, 1.2], [5, 0, 0], [0, 0, 0])
    target = ShotTarget(position=PositionGoal([-1, 0, 0.78], 0.03, 0.03))
    result = search_direct_contact(
        state,
        target,
        CalibratedContactLaw(0.85, 0.8, 0.26),
        config=DirectContactConfig(max_evaluations=12, starts=1, wall_time_s=2),
    )
    assert result.evaluations > 0
