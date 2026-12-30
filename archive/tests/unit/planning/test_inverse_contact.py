import numpy as np
import pytest
from ping_pong_sim.planning.inverse_contact import solve_contact, impulse_frame
from ping_pong_sim.physics.surface_contact import (
    BallProperties,
    ContactLaw,
    SurfaceContact,
    predict_contact,
)


@pytest.mark.parametrize('e', [0.0, 0.8, 1.0])
@pytest.mark.parametrize('mu', [0.0, 0.1, 0.7, 3.0])
def test_seeded_forward_inverse_roundtrip(e, mu):
    rng = np.random.default_rng(9147)
    ball = BallProperties()
    law = ContactLaw(e, mu)
    for _ in range(80):
        n = rng.normal(size=3)
        n /= np.linalg.norm(n)
        v = rng.normal(size=3) * 10
        w = rng.normal(size=3) * 200
        u = rng.normal(size=3) * 5
        u += (np.dot(v - u, n) + rng.uniform(0.2, 20)) * n
        source = predict_contact(v, w, SurfaceContact(normal=n, velocity=u), law)
        result = solve_contact(v, w, source.velocity, source.spin, law)
        assert result.status == 'solved', result.reason
        np.testing.assert_allclose(result.surface.normal, n, atol=1e-10)
        np.testing.assert_allclose(result.replay.velocity, source.velocity, atol=1e-8)
        np.testing.assert_allclose(result.replay.spin, source.spin, atol=1e-6)
        assert not result.frame.flags.writeable
        assert not result.surface.normal.flags.writeable


def test_known_normal_rebound():
    r = solve_contact([0, 0, -5], [0, 0, 0], [0, 0, 4], [0, 0, 0], ContactLaw(0.8, 0))
    assert r.status == 'solved'
    np.testing.assert_allclose(r.surface.normal, [0, 0, 1], atol=1e-14)
    np.testing.assert_allclose(r.surface.point_velocity, [0, 0, 0], atol=1e-14)


def test_custom_inertia_and_rotating_surface():
    b = BallProperties(0.01, 0.03, 5e-6)
    s = SurfaceContact(velocity=[0, 0, 2], angular_velocity=[1, 2, 3], contact_offset=[0.1, 0.2, 0])
    law = ContactLaw(0.6, 0.5)
    out = predict_contact([3, 2, -4], [40, 50, 60], s, law, b)
    r = solve_contact([3, 2, -4], [40, 50, 60], out.velocity, out.spin, law, b)
    assert r.status == 'solved'


@pytest.mark.parametrize('v', [[0, 0, 0], [1, 0, 0], [-1, 0, 0], [1, 1e-12, 0]])
def test_frame_fallback(v):
    q = impulse_frame([1, 0, 0], v)
    np.testing.assert_allclose(q.T @ q, np.eye(3), atol=1e-14)
    assert np.linalg.det(q) == pytest.approx(1.0)


def test_impossible_and_zero_targets():
    law = ContactLaw(0.8, 0.3)
    assert solve_contact([0] * 3, [0] * 3, [0] * 3, [0] * 3, law).status == 'no_impact'
    assert solve_contact([0] * 3, [0] * 3, [0] * 3, [0, 1, 0], law).status == 'incompatible'
    assert solve_contact([0] * 3, [0] * 3, [1, 0, 0], [1, 0, 0], law).status == 'incompatible'
    assert solve_contact([0] * 3, [0] * 3, [1, 0, 0], [0, 1e6, 0], law).status == 'incompatible'
    source = predict_contact([5, 0, -5], [0] * 3, SurfaceContact(), ContactLaw(0.8, 1))
    r = solve_contact([5, 0, -5], [0] * 3, source.velocity, source.spin, ContactLaw(0.8, 0))
    assert r.status == 'incompatible'
    assert 'Coulomb' in r.reason


def test_rotation_and_boost_covariance():
    v = np.array([4.0, 2.0, -5.0])
    w = np.array([50.0, -100.0, 30.0])
    law = ContactLaw(0.8, 0.3)
    out = predict_contact(v, w, SurfaceContact(velocity=[1, 0, 2]), law)
    a = solve_contact(v, w, out.velocity, out.spin, law)
    q, _ = np.linalg.qr(np.random.default_rng(9).normal(size=(3, 3)))
    q[:, 0] *= np.linalg.det(q)
    boost = np.array([3.0, 5.0, 7.0])
    b = solve_contact(q @ v + boost, q @ w, q @ out.velocity + boost, q @ out.spin, law)
    assert a.status == b.status == 'solved'
    np.testing.assert_allclose(b.surface.normal, q @ a.surface.normal, atol=1e-12)
    np.testing.assert_allclose(
        b.surface.point_velocity, q @ a.surface.point_velocity + boost, atol=1e-11
    )


@pytest.mark.parametrize('bad', [[1, 2], [float('nan'), 0, 0], [float('inf'), 0, 0]])
def test_invalid_vectors(bad):
    with pytest.raises(ValueError):
        solve_contact(bad, [0] * 3, [0] * 3, [0] * 3, ContactLaw(0.8, 0.3))


@pytest.mark.parametrize('tol', [0.0, -1.0, float('nan'), float('inf')])
def test_invalid_tolerances(tol):
    with pytest.raises(ValueError):
        solve_contact(
            [0] * 3, [0] * 3, [0] * 3, [0] * 3, ContactLaw(0.8, 0.3), velocity_tolerance=tol
        )


@pytest.mark.parametrize(
    'ratio,expected', [(1.0, 'incompatible'), (1.000001, 'incompatible'), (0.999, 'solved')]
)
def test_torque_lever_arm_boundary(ratio, expected):
    b = BallProperties()
    dw = [0, 0, ratio * b.mass * b.radius / b.inertia]
    r = solve_contact([0] * 3, [0] * 3, [1, 0, 0], dw, ContactLaw(0.8, 100.0))
    assert r.status == expected


@pytest.mark.parametrize(
    'mu,expected', [(0.5, 'solved'), (0.5 - 1e-7, 'incompatible'), (0.5 + 1e-7, 'solved')]
)
def test_exact_coulomb_boundary(mu, expected):
    b = BallProperties()
    dv = np.array([0.5, 0, 1.0])
    dw = np.cross([0, 0, -b.radius], b.mass * dv) / b.inertia
    r = solve_contact([0] * 3, [0] * 3, dv, dw, ContactLaw(0.8, mu))
    assert r.status == expected


def test_zero_friction_small_but_material_violation():
    b = BallProperties()
    dv = np.array([1e-5, 0, 1.0])
    dw = np.cross([0, 0, -b.radius], b.mass * dv) / b.inertia
    assert solve_contact([0] * 3, [0] * 3, dv, dw, ContactLaw(0.8, 0)).status == 'incompatible'


def test_unchanged_tolerance_requires_both_outputs():
    law = ContactLaw(0.8, 0.5)
    kwargs = dict(velocity_tolerance=1e-4, spin_tolerance=1e-3)
    assert (
        solve_contact([0] * 3, [0] * 3, [1e-5, 0, 0], [0, 1e-4, 0], law, **kwargs).status
        == 'no_impact'
    )
    assert solve_contact([0] * 3, [0] * 3, [1, 0, 0], [0] * 3, law, **kwargs).status != 'no_impact'
    assert solve_contact([0] * 3, [0] * 3, [0] * 3, [0, 1, 0], law, **kwargs).status != 'no_impact'


def test_replay_tolerances_are_final_authority(monkeypatch):
    import ping_pong_sim.planning.inverse_contact as module
    from dataclasses import replace

    original = module.predict_contact
    for field, delta, tolerances in [
        ('velocity', 1e-5, dict(velocity_tolerance=2e-5, spin_tolerance=1e-6)),
        ('spin', 1e-3, dict(velocity_tolerance=1e-8, spin_tolerance=2e-3)),
    ]:

        def perturbed(*args, **kwargs):
            out = original(*args, **kwargs)
            return replace(out, **{field: getattr(out, field) + np.array([delta, 0, 0])})

        monkeypatch.setattr(module, 'predict_contact', perturbed)
        args = ([0, 0, -5], [0] * 3, [0, 0, 4], [0] * 3, ContactLaw(0.8, 0))
        assert solve_contact(*args, **tolerances).status == 'solved'
        tight = tolerances.copy()
        tight[field + '_tolerance'] = delta / 2
        assert solve_contact(*args, **tight).status == 'verification_failed'


def test_out_of_range_frame_and_input_nonmutation():
    with pytest.raises(ValueError, match='range'):
        impulse_frame([1, 0, 0], [1.7e308] * 3)
    v = np.array([0.0, 0.0, -5.0])
    w = np.zeros(3)
    before = v.copy()
    solve_contact(v, w, [0, 0, 4], w, ContactLaw(0.8, 0))
    np.testing.assert_array_equal(v, before)
    np.testing.assert_array_equal(w, np.zeros(3))
