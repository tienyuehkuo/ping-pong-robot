import json
import os
import numpy as np
import pytest
from ping_pong_sim.demos.solver_comparison import (
    make_comparison,
    generate_scenario,
    ComparisonRenderer,
    DEFAULT_SCALES,
)
from ping_pong_sim.physics.forward_flight import BallState
from ping_pong_sim.planning.inverse_shot import score_state


@pytest.fixture(scope='module')
def comparison():
    return make_comparison(7)


def test_shared_scenario_original_target_and_independent_worlds(comparison):
    c = comparison
    shared = c['report']['shared']
    left, right = c['cases'].values()
    assert not shared['witness_disclosed_to_solvers']
    assert (
        c['report']['solvers']['two_stage']['requested']
        == shared['requested']
        == c['report']['solvers']['direct']['requested']
    )
    assert shared['scales'] == list(DEFAULT_SCALES)
    assert left['interaction'] is not right['interaction']
    for case in (left, right):
        clip = case['interaction']
        assert clip['contact_count'] >= 1
        np.testing.assert_array_equal(clip['positions'][0], shared['initial']['position'])
        assert clip['metadata']['gravity'] == [0, 0, -9.81]
        assert abs(clip['times'][0] + 0.14) < 1e-12 and clip['times'][-1] >= 0.65
        assert len(case['predicted']) > 50 and len(case['incoming_path']) > 20
    assert not np.allclose(left['interaction']['velocities'], right['interaction']['velocities'])
    json.dumps(c['report'], allow_nan=False)


def test_reweighting_preserves_original_shot(comparison):
    other = make_comparison(7, scales=(0.06, 1.2, 0.5, 90.0, 0.8, 0.03), budget=120)
    a, b = comparison['report']['shared'], other['report']['shared']
    assert (
        a['initial'] == b['initial']
        and a['incoming'] == b['incoming']
        and a['requested'] == b['requested']
    )
    assert a['scales'] != b['scales']


def test_all_controller_plans_finish_before_any_world_execution(monkeypatch, comparison):
    import ping_pong_sim.demos.solver_comparison as module

    sequence = []
    for name in ('search_shot', 'search_contact', 'search_direct_contact'):
        real = getattr(module, name)

        def wrapped(*a, _name=name, _real=real, **k):
            sequence.append(_name)
            return _real(*a, **k)

        monkeypatch.setattr(module, name, wrapped)

    def world(*a, **k):
        sequence.append('execute')
        return comparison['cases']['two_stage']['interaction']

    monkeypatch.setattr(module, 'execute', world)
    module.make_comparison(7, budget=60)
    assert sequence[:3] == ['search_shot', 'search_contact', 'search_direct_contact']
    assert sequence[3:] == ['execute', 'execute']


@pytest.mark.parametrize(
    'kwargs',
    [
        {'seed': -1},
        {'seed': True},
        {'mode': 'wrong'},
        {'scales': (1, 2)},
        {'scales': (0, 1, 1, 1, 1, 1)},
        {'budget': 2},
    ],
)
def test_invalid_inputs(kwargs):
    with pytest.raises(ValueError):
        make_comparison(**kwargs)


def test_target_generation_deterministic():
    a = generate_scenario(11, 'arbitrary')
    b = generate_scenario(11, 'arbitrary')
    for x, y in zip(a[:3], b[:3]):
        np.testing.assert_array_equal(x.to_vector(), y.to_vector())
    assert a[3] == b[3]


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native display opt-in')
def test_native_paired_render_and_full_paused_trajectories(comparison):
    r = ComparisonRenderer()
    try:
        a = r.frame(comparison, -0.14)
        b = r.frame(comparison, 0.25)
        assert a.shape == b.shape == (600, 1800, 3)
        assert np.mean(np.abs(a.astype(float) - b)) > 0.01
        assert np.mean(np.abs(a[:, :900].astype(float) - b[:, :900])) > 0.01
        assert np.mean(np.abs(a[:, 900:].astype(float) - b[:, 900:])) > 0.01
        for case in comparison['cases'].values():
            assert len(r.single._segments(case)) > 150
    finally:
        r.close()
