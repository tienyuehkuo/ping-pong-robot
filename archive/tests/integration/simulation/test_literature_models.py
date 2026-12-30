import math
import numpy as np
import pytest
from ping_pong_sim.physics.ball_physics import RADIUS
from ping_pong_sim.physics.literature_models import (
    PublishedAerodynamics,
    UnsupportedRegime,
    source_profile,
)
from ping_pong_sim.simulation.playground_world import World


def test_exact_drag_nodes():
    model = PublishedAerodynamics(boundary_policy='published')
    for row in source_profile()['drag']:
        for sp, cd in zip(row['spin_ratio'], row['cd']):
            if sp * row['speed'] / RADIUS > 1000:
                continue
            got = model.coefficients(row['speed'], sp * row['speed'] / RADIUS)
            assert got['cd'] == pytest.approx(cd, abs=1e-12)


@pytest.mark.parametrize(
    'v,w,expected', [(7.5, 100, 0.29), (7.5, 400, 0.0947), (10.5, 400, 0.1118), (17, 100, 0.3262)]
)
def test_exact_magnus_values(v, w, expected):
    assert PublishedAerodynamics().coefficients(v, w)['cm'] == pytest.approx(expected)


def test_interpolation_is_not_nearest_neighbor():
    a = PublishedAerodynamics()
    assert a.coefficients(5, 0)['cd'] == pytest.approx(0.52)
    assert a.coefficients(5.5, 100)['cm'] == pytest.approx((0.2 + 0.29) / 2)


def test_magnus_force_convention_and_spin_reversal():
    a = PublishedAerodynamics()
    v, w = np.array([7.5, 0, 0]), np.array([0, 0, 100])
    f, t = a.wrench(v, w)
    expected = a.air_density * (4 / 3) * np.pi * RADIUS**3 * 0.29 * 750
    assert f[1] == pytest.approx(expected)
    assert f[0] < 0 and f[2] == 0
    opposite, _ = a.wrench(v, -w)
    assert opposite[1] == pytest.approx(-f[1])
    assert np.dot(f, v) < 0
    np.testing.assert_array_equal(t, 0)


@pytest.mark.parametrize('v,w', [(1, 0), (18, 100), (5, 600), (10, 1001), (31, 0)])
def test_no_silent_strict_extrapolation(v, w):
    with pytest.raises(UnsupportedRegime):
        PublishedAerodynamics().coefficients(v, w)


def test_explicit_source_endpoint_and_extrapolation_flags():
    a = PublishedAerodynamics(boundary_policy='published')
    assert 'drag_low_speed_endpoint' in a.coefficients(1, 0)['flags']
    assert 'drag_high_speed_extrapolation' in a.coefficients(20, 100)['flags']
    assert 'magnus_speed_endpoint' in a.coefficients(20, 100)['flags']
    np.testing.assert_allclose(a.wrench([0, 0, 0], [0, 0, 100])[0], 0)


def test_world_accepts_reference_without_replacing_baseline():
    w = World(aerodynamics=PublishedAerodynamics(boundary_policy='published'))
    w.step()
    assert w.aero_domain_counts['drag_low_speed_endpoint'] == 1
    assert World().aerodynamics.__class__.__name__ == 'Aerodynamics'


def test_source_provenance_and_magnus_to_lift_conversion():
    d = source_profile()
    assert d['source']['doi'] == '10.48550/arXiv.2606.28805'
    a = PublishedAerodynamics()
    c = a.coefficients(7.5, 100)
    # Equating rho*V*CM*omega*v with .5*rho*A*CL*v² gives this factor.
    cl = (8 / 3) * c['spin_ratio'] * c['cm']
    f, _ = a.wrench([7.5, 0, 0], [0, 0, 100])
    assert f[1] == pytest.approx(0.5 * a.air_density * np.pi * RADIUS**2 * cl * 7.5**2)
