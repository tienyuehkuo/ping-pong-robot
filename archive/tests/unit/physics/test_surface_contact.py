"""Mechanical checks, not experimental calibration."""

import numpy as np
import pytest
from ping_pong_sim.physics.surface_contact import (
    BallProperties,
    ContactLaw,
    SurfaceContact,
    predict_contact,
)
from ping_pong_sim.physics.contact_models import (
    InabaTableContact,
    RubberNormalRestitution,
    RubberRacketContact,
)
from ping_pong_sim.physics.literature_models import UnsupportedRegime


def hit(v=(0, 0, -5), w=(0, 0, 0), e=0.8, mu=0.3, **surface):
    return predict_contact(v, w, SurfaceContact(**surface), ContactLaw(e, mu))


def energy(v, w, ball=BallProperties()):
    return 0.5 * ball.mass * np.dot(v, v) + 0.5 * ball.inertia * np.dot(w, w)


def test_normal_restitution_and_impulse():
    r = hit()
    np.testing.assert_allclose(r.velocity, [0, 0, 4])
    np.testing.assert_allclose(r.spin, 0)
    assert r.normal_impulse == pytest.approx(0.0027 * 9)
    assert r.regime == 'sticking'


def test_frictionless_oblique_preserves_tangent_and_spin():
    r = hit((8, 2, -5), (3, 4, 5), mu=0)
    np.testing.assert_allclose(r.velocity, [8, 2, 4])
    np.testing.assert_allclose(r.spin, [3, 4, 5])
    assert r.regime == 'sliding'


def test_sliding_analytical_impulse_and_torque():
    b = BallProperties()
    r = hit((10, 0, -1), e=1, mu=0.1)
    jt = 0.1 * b.mass * 2
    np.testing.assert_allclose(r.tangential_impulse, [-jt, 0, 0])
    np.testing.assert_allclose(r.velocity, [9.8, 0, 1])
    np.testing.assert_allclose(r.spin, [0, b.radius * jt / b.inertia, 0])
    assert r.regime == 'sliding'


def test_slip_stops_without_reversing():
    b = BallProperties()
    r = hit((1, 0, -5), mu=1)
    jt = 1 / (1 / b.mass + b.radius**2 / b.inertia)
    assert np.linalg.norm(r.tangential_impulse) == pytest.approx(jt)
    np.testing.assert_allclose(r.slip_after, 0, atol=1e-12)
    assert r.regime == 'sliding_to_sticking'
    assert r.velocity[0] > 0  # sticking does not mean stationary ball
    assert r.spin[1] > 0


def test_initial_rolling_and_axial_spin_unchanged():
    r = hit((2, 0, -5), (0, 100, 17))
    np.testing.assert_allclose(r.tangential_impulse, 0, atol=1e-15)
    np.testing.assert_allclose(r.spin, [0, 100, 17])
    assert r.regime == 'sticking'


@pytest.mark.parametrize('vz', [0, 2])
def test_nonapproaching_is_no_impact(vz):
    r = hit((3, 0, vz), (0, -10, 0))
    assert r.regime == 'no_impact'
    np.testing.assert_array_equal(r.velocity, [3, 0, vz])
    assert r.normal_impulse == 0


def test_moving_surface_can_add_ball_energy():
    r = hit((0, 0, -5), e=1, velocity=(0, 0, 2))
    np.testing.assert_allclose(r.velocity, [0, 0, 9])
    assert r.ball_energy_change > 0
    assert r.relative_energy_change == pytest.approx(0, abs=1e-14)


def test_tangentially_moving_surface_transfers_spin():
    r = hit((0, 0, -5), velocity=(2, 0, 0), mu=0.2)
    assert r.velocity[0] > 0
    assert r.spin[1] < 0
    assert np.linalg.norm(r.slip_after) < np.linalg.norm(r.slip_before)
    assert r.relative_energy_change < 0


@pytest.mark.parametrize('slip', [1e-15, 1e-10, 1e-6])
def test_near_zero_slip_stops_without_nan(slip):
    r = hit((slip, 0, -5), mu=0.3)
    assert r.regime == 'sliding_to_sticking'
    assert np.linalg.norm(r.slip_after) < slip * 1e-12


def test_finite_but_overflowing_inputs_fail_explicitly():
    with pytest.raises(ValueError, match='floating-point range'):
        hit(v=(1e308, 1e308, -5))
    with pytest.raises(ValueError, match='floating-point range'):
        predict_contact(
            [1, 0, -5],
            [0, 0, 0],
            SurfaceContact(),
            ContactLaw(0.8, 0.3),
            BallProperties(inertia=1e-320),
        )


def test_rotating_surface_point_velocity():
    # omega cross offset = [0, 0, 2]
    a = hit(angular_velocity=(0, -2, 0), contact_offset=(1, 0, 0))
    b = hit(velocity=(0, 0, 2))
    np.testing.assert_allclose(a.velocity, b.velocity)
    np.testing.assert_allclose(a.surface_velocity, [0, 0, 2])


def test_galilean_and_rotation_covariance():
    v, w = np.array([8.0, 2.0, -5.0]), np.array([30.0, -40.0, 15.0])
    u = np.array([1.0, -2.0, 0.5])
    law = ContactLaw(0.7, 0.2)
    base = predict_contact(v, w, SurfaceContact(velocity=u), law)
    shift = np.array([3.0, -7.0, 4.0])
    moved = predict_contact(v + shift, w, SurfaceContact(velocity=u + shift), law)
    np.testing.assert_allclose(moved.velocity, base.velocity + shift)
    np.testing.assert_allclose(moved.spin, base.spin)
    q, _ = np.linalg.qr(np.array([[1.0, 2, 3], [3.0, -2, 1], [2.0, 1, -1]]))
    if np.linalg.det(q) < 0:
        q[:, 0] *= -1
    rotated = predict_contact(
        q @ v, q @ w, SurfaceContact(normal=q @ [0.0, 0.0, 1.0], velocity=q @ u), law
    )
    np.testing.assert_allclose(rotated.velocity, q @ base.velocity, atol=1e-12)
    np.testing.assert_allclose(rotated.spin, q @ base.spin, atol=1e-12)


def test_seeded_mechanical_invariants():
    rng = np.random.default_rng(20261130)
    b = BallProperties()
    for _ in range(500):
        v = rng.uniform(-20, 20, 3)
        w = rng.uniform(-500, 500, 3)
        n = rng.normal(size=3)
        n /= np.linalg.norm(n)
        u = rng.uniform(-5, 5, 3)
        v -= (abs(np.dot(v - u, n)) + np.dot(v - u, n) + 0.01) * n
        e, mu = rng.uniform(0, 1), rng.uniform(0, 1)
        r = predict_contact(v, w, SurfaceContact(normal=n, velocity=u), ContactLaw(e, mu))
        np.testing.assert_allclose(b.mass * (r.velocity - v), r.impulse, atol=1e-14)
        np.testing.assert_allclose(
            b.inertia * (r.spin - w), np.cross(-b.radius * n, r.impulse), atol=1e-14
        )
        assert np.dot(r.velocity - u, n) == pytest.approx(-e * np.dot(v - u, n))
        assert np.linalg.norm(r.tangential_impulse) <= mu * r.normal_impulse + 1e-12
        assert r.relative_energy_change <= 1e-10
        assert r.ball_energy_change == pytest.approx(energy(r.velocity, r.spin) - energy(v, w))
        assert np.dot(r.slip_before, r.slip_after) >= -1e-10


@pytest.mark.parametrize(
    'factor,regime',
    [(0.99, 'sliding'), (1.0, 'sliding_to_sticking'), (1.01, 'sliding_to_sticking')],
)
def test_sliding_transition_boundary(factor, regime):
    b = BallProperties()
    j_stop = 1 / (1 / b.mass + b.radius**2 / b.inertia)
    mu = factor * j_stop / (b.mass * 10)
    r = hit((1, 0, -5), e=1, mu=mu)
    assert r.regime == regime
    assert r.slip_after[0] == pytest.approx(max(0.0, 1 - factor), abs=1e-12)


@pytest.mark.parametrize('spin,sign', [(-200.0, -1), (200.0, 1)])
def test_spin_can_slow_or_accelerate_tangent(spin, sign):
    r = hit((1, 0, -5), (0, spin, 0), mu=0.3)
    assert sign * (r.velocity[0] - 1) > 0


def test_custom_inertia_changes_spin_transfer():
    ball = BallProperties(mass=0.01, radius=0.1, inertia=0.00004)
    r = predict_contact([1, 0, -5], [0, 0, 0], SurfaceContact(), ContactLaw(0.0, 1.0), ball)
    expected_jt = -1 / (1 / ball.mass + ball.radius**2 / ball.inertia)
    assert r.velocity[0] == pytest.approx(1 + expected_jt / ball.mass)
    assert r.spin[1] == pytest.approx(-ball.radius * expected_jt / ball.inertia)
    assert r.normal_velocity_after == 0


def test_sliding_against_independent_force_time_integration():
    # Prescribed normal half-sine pulse, explicit force/torque integration.
    # Large slip and small mu keep the entire impact kinetic, without clipping.
    b = BallProperties()
    v, w = np.array([12.0, 3.0, -5.0]), np.array([10.0, -20.0, 7.0])
    reference = hit(v, w, e=0.7, mu=0.04)
    radius = np.array([0.0, 0.0, -b.radius])
    duration, steps = 0.001, 10000
    dt = duration / steps
    total_jn = b.mass * 5 * 1.7
    for i in range(steps):
        force_n = total_jn * np.pi / (2 * duration) * np.sin(np.pi * (i + 0.5) / steps)
        slip = v + np.cross(w, radius)
        slip[2] = 0
        friction = -0.04 * force_n * slip / np.linalg.norm(slip)
        v += (friction + [0.0, 0.0, force_n]) * dt / b.mass
        w += np.cross(radius, friction) * dt / b.inertia
    np.testing.assert_allclose(reference.velocity, v, atol=1e-7)
    np.testing.assert_allclose(reference.spin, w, atol=1e-6)


def test_racket_uses_relative_speed_and_explicit_friction():
    material = RubberNormalRestitution(1.0)  # synthetic blade, not identified hardware
    model = RubberRacketContact(material, friction=0.1)
    surface = SurfaceContact(velocity=(0, 0, 2))
    r = model.predict([4, 0, -5], [0, 0, 0], surface)
    assert r.normal_velocity_after == pytest.approx(material.coefficient(7) * 7)
    assert np.linalg.norm(r.tangential_impulse) <= 0.1 * r.normal_impulse
    with pytest.raises(UnsupportedRegime):
        model.predict([0, 0, -40], [0, 0, 0], surface)
    with pytest.raises(ValueError):
        RubberRacketContact(material, -0.1)
    assert model.predict([0, 0, 40], [0, 0, 0], surface).regime == 'no_impact'


def test_inaba_preserves_legacy_mechanics():
    model = InabaTableContact()
    v, w = np.array([5.0, 0, -5.0]), np.array([0.0, -200, 0])
    p = model.parameters(v, w)
    r = predict_contact(v, w, SurfaceContact(), ContactLaw(p['restitution'], p['friction']))
    actual_v, actual_w, actual_p = model.rebound(v, w)
    np.testing.assert_allclose(r.velocity, actual_v)
    np.testing.assert_allclose(r.spin, actual_w)
    assert actual_p == p
    # Analytical reference for the original table law, not another core call.
    np.testing.assert_allclose(actual_v, [2.26777304, 0, 4.479], atol=1e-9)
    np.testing.assert_allclose(actual_w, [0, 4.917022, 0], atol=1e-9)
    assert actual_v.flags.writeable and actual_w.flags.writeable


@pytest.mark.parametrize(
    'kwargs',
    [dict(restitution=-0.1), dict(restitution=1.1), dict(friction=-1), dict(friction=float('nan'))],
)
def test_invalid_law(kwargs):
    values = dict(restitution=0.8, friction=0.3)
    values.update(kwargs)
    with pytest.raises(ValueError):
        ContactLaw(**values)


@pytest.mark.parametrize('kwargs', [dict(mass=0), dict(radius=-1), dict(inertia=0)])
def test_invalid_ball(kwargs):
    with pytest.raises(ValueError):
        BallProperties(**kwargs)


@pytest.mark.parametrize(
    'kwargs',
    [
        dict(normal=(0, 0, 0)),
        dict(normal=(0, 0, 2)),
        dict(velocity=(0, float('inf'), 0)),
        dict(contact_offset=(1, 2)),
    ],
)
def test_invalid_surface(kwargs):
    with pytest.raises(ValueError):
        SurfaceContact(**kwargs)


def test_input_arrays_not_modified_and_result_arrays_readonly():
    v, w = np.array([2.0, 0, -5.0]), np.zeros(3)
    old_v, old_w = v.copy(), w.copy()
    r = predict_contact(v, w, SurfaceContact(), ContactLaw(0.8, 0.3))
    np.testing.assert_array_equal(v, old_v)
    np.testing.assert_array_equal(w, old_w)
    with pytest.raises(ValueError):
        r.velocity[0] = 0


def test_invalid_ball_state():
    with pytest.raises(ValueError):
        hit(v=(0, 1))
    with pytest.raises(ValueError):
        hit(w=(0, float('nan'), 0))
