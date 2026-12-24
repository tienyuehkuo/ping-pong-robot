"""Fixed fixture checks against the existing Python aerodynamic models."""

import json
from pathlib import Path

import numpy as np

from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.literature_models import PublishedAerodynamics, UnsupportedRegime

FIXTURE = (
    Path(__file__).parents[3] / 'src/ping_pong_sim/data/reference/gazebo_aerodynamics_parity.json'
)


def test_fixture_matches_python_reference_models():
    fixture = json.loads(FIXTURE.read_text())
    fit = json.loads((FIXTURE.parent / 'spindoe_fit.json').read_text())
    models = {
        'conti2026': PublishedAerodynamics(boundary_policy='published'),
        'spindoe': PublishedAerodynamics(
            boundary_policy='published',
            drag_scale=fit['drag_scale'],
            magnus_scale=fit['magnus_scale'],
        ),
        'baseline': Aerodynamics(),
    }
    for case in fixture['cases']:
        v, w = case['velocity'], case['spin']
        for name, model in models.items():
            try:
                if case['name'] == 'zero_speed_high_spin' and name != 'baseline':
                    raise UnsupportedRegime('zero-speed continuation policy')
                force, torque = model.wrench(v, w)
                continuation = False
                regime = 'baseline' if name == 'baseline' else 'published'
            except UnsupportedRegime:
                force, torque = Aerodynamics().wrench(v, w)
                continuation = True
                regime = 'unsupported_published_regime'
            expected = case['profiles'][name]
            np.testing.assert_allclose(force, expected['force'], rtol=1e-12, atol=1e-14)
            np.testing.assert_allclose(torque, expected['torque'], rtol=1e-12, atol=1e-14)
            assert expected['provisionalContinuation'] is continuation
            assert expected['regime'] == regime
        assert case['profiles']['off'] == {
            'force': [0.0, 0.0, 0.0],
            'torque': [0.0, 0.0, 0.0],
            'provisionalContinuation': False,
            'regime': 'off',
        }


def test_fixture_covers_requested_conventions_and_support_edges():
    fixture = json.loads(FIXTURE.read_text())
    cases = {case['name']: case for case in fixture['cases']}
    assert {
        'supported',
        'opposite_spin',
        'axial_spin',
        'low_speed',
        'zero_speed_high_spin',
        'unsupported_speed',
        'unsupported_spin',
        'unsupported_ratio',
    } <= cases.keys()
    positive = np.array(cases['supported']['profiles']['conti2026']['force'])
    negative = np.array(cases['opposite_spin']['profiles']['conti2026']['force'])
    v = np.array(cases['supported']['velocity'])
    # Reversal flips the Magnus component while leaving drag unchanged.
    drag = -v * np.dot(positive, v) / np.dot(v, v)
    assert not np.allclose(positive - drag, negative - drag)
    for name in (
        'zero_speed_high_spin',
        'unsupported_speed',
        'unsupported_spin',
        'unsupported_ratio',
    ):
        assert cases[name]['profiles']['conti2026']['provisionalContinuation']
