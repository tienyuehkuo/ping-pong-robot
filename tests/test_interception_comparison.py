"""Same-shot gradient comparison uses actual incoming/contact/world execution."""
import json
import numpy as np
import pytest
from ping_pong_sim.interception_demo import make_pair, select_solver, make_case


@pytest.fixture(scope='module')
def pair():
    return make_pair(7)


def test_identical_inputs_and_shared_clock(pair):
    cases = pair['_solver_cases']
    a, b = cases.values()
    assert a['report']['initial'] == b['report']['initial']
    assert a['report']['requested'] == b['report']['requested']
    assert a['report']['interception'] == b['report']['interception']
    np.testing.assert_allclose(a['interaction']['times'], b['interaction']['times'])
    assert set(pair['report']['comparison']) == {'finite_difference', 'backprop'}
    json.dumps(pair['report'], allow_nan=False)


def test_both_solutions_execute_real_collision(pair):
    a, b = pair['_solver_cases'].values()
    for name, case in pair['_solver_cases'].items():
        clip, report = case['interaction'], case['report']
        assert report['flight']['gradient_mode'] == name
        assert clip['contact_count'] > 0
        assert clip['outgoing'] is not None
        np.testing.assert_allclose(clip['positions'][0], case['initial'].position)
        assert not report['witness_disclosed_to_solver']
        assert 'target_errors_at_requested_time' in report['simulation']
    assert b['report']['flight']['gradient_evaluations'] > 0
    # Incoming trajectories stay identical before the independently moving disks touch.
    mask = a['interaction']['times'] < -.01
    np.testing.assert_allclose(a['interaction']['positions'][mask], b['interaction']['positions'][mask])
    assert a['interaction'] is not b['interaction']


def test_toggle_retains_cached_solution_and_playback_settings(pair, monkeypatch):
    import ping_pong_sim.interception_demo as demo
    def forbidden(*a, **k):
        raise AssertionError('toggling must not solve or execute again')
    monkeypatch.setattr(demo, 'make_case', forbidden)
    old = pair['_solver_cases']['finite_difference']
    old.update(t=.125, camera='side', paused=True)
    chosen = select_solver(old, 'backprop')
    assert chosen is pair['_solver_cases']['backprop']
    assert chosen['t'] == .125 and chosen['camera'] == 'side' and chosen['paused']
    with pytest.raises(ValueError):
        select_solver(chosen, 'invalid')


def test_invalid_gradient_rejected():
    with pytest.raises(ValueError):
        make_case(gradient_mode='invalid')
