"""Integration checks: independent execution, explicit errors, unchanged targets."""

import json
import os
import numpy as np
import pytest
from ping_pong_sim.demos.interception_demo import make_case, Renderer
from ping_pong_sim.simulation.interception_dynamics import execute
from ping_pong_sim.physics.forward_flight import BallState, predict_states
from ping_pong_sim.physics.surface_contact import SurfaceContact


@pytest.fixture(scope='module')
def reachable():
    return make_case(7)


def test_integrated_pipeline_records_real_contact_and_target_errors(reachable):
    c = reachable
    r = c['report']
    clip = c['interaction']
    assert r['initial']['velocity'][0] > 0 and r['requested']['position'][0] < 0
    assert c['flight'].candidate is not None
    assert c['result'].candidate is not None
    assert clip['contact_count'] >= 1 and clip['outgoing'] is not None
    assert abs(clip['contact_time']) < 0.003
    assert r['simulation']['incoming_prediction_errors']['position'] < 0.002
    assert 'position' in r['simulation']['target_errors_at_requested_time']
    assert 'exact_status' in r['contact_solver']
    assert not r['witness_disclosed_to_solver']
    assert r['interception']['available_motion_s'] == pytest.approx(0.11)
    json.dumps(r, allow_nan=False)
    np.testing.assert_allclose(clip['positions'][0], c['initial'].position)
    assert np.isfinite(clip['positions']).all()


def test_target_generation_is_unchanged_by_error_scales(reachable):
    other = make_case(7, scales=(1.2, 0.5, 90.0, 0.8), budget=180)
    assert other['report']['initial'] == reachable['report']['initial']
    assert other['report']['requested'] == reachable['report']['requested']


def test_independent_random_case_is_reported_honestly():
    c = make_case(11, 'arbitrary', budget=180)
    r = c['report']
    assert r['mode'] == 'arbitrary' and r['requested']['position'][0] < 0
    assert 'target_errors_at_requested_time' in r['simulation']
    assert r['simulation']['rally_legality'].startswith('not_certified')
    json.dumps(r, allow_nan=False)


def test_missed_racket_does_not_inject_planned_launch():
    initial = BallState([0.3, 0, 1.3], [4, 0, 0.4], [0, 20, 0])
    clip = execute(
        initial, [0, 0, -5], SurfaceContact(normal=[-1, 0, 0], velocity=[0, 0, 0]), 0.1, 0.1
    )
    assert clip['contact_count'] == 0 and clip['outgoing'] is None
    expected = predict_states(initial, [0.2])[0]
    np.testing.assert_allclose(clip['positions'][-1], expected.position, atol=0.001)
    np.testing.assert_allclose(clip['velocities'][-1], expected.velocity, atol=0.001)
    assert clip['metadata']['gravity'] == [0, 0, -9.81]


def test_racket_motion_changes_actual_ball_without_predictor_substitution():
    initial = BallState([0.4, 0, 1.3], [4, 0, 0], [0, 0, 0])
    lead = 0.1
    p = predict_states(initial, [lead])[0].position
    a = execute(initial, p, SurfaceContact(normal=[-1, 0, 0], velocity=[0, 0, 0]), lead, 0.06)
    b = execute(initial, p, SurfaceContact(normal=[-1, 0, 0], velocity=[-1, 0, 0]), lead, 0.06)
    assert a['contact_count'] and b['contact_count']
    assert b['outgoing']['velocity'][0] < a['outgoing']['velocity'][0] - 0.5


@pytest.mark.parametrize(
    'kwargs',
    [
        dict(lead=0),
        dict(reaction_delay=0.14),
        dict(reaction_delay=-0.1),
        dict(mode='wrong'),
        dict(scales=(0, 1, 1, 1)),
    ],
)
def test_invalid_input(kwargs):
    with pytest.raises(ValueError):
        make_case(**kwargs)


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt-in')
def test_native_render_full_paths_while_paused(reachable):
    renderer = Renderer()
    try:
        frames = [renderer.frame(reachable, t) for t in (-0.14, 0.0, 0.2)]
        assert all(f.shape == (600, 900, 3) for f in frames)
        assert np.mean(abs(frames[0].astype(float) - frames[-1])) > 0.02
        assert len(renderer._segments(reachable)) > 150
    finally:
        renderer.close()


@pytest.mark.parametrize(
    'initial,obstacle',
    [
        (BallState([0.15, 0, 0.85], [-4, 0, 0], [0, 0, 0]), 'net'),
        (BallState([0.5, 0, 0.86], [0, 0, -1], [0, 0, 0]), 'table'),
    ],
)
def test_environment_contacts_are_actually_stepped(initial, obstacle):
    clip = execute(
        initial, [0, 0, -5], SurfaceContact(normal=[-1, 0, 0], velocity=[0, 0, 0]), 0.08, 0.08
    )
    assert clip['contact_count'] == 0
    assert any(e['object'] == obstacle for e in clip['environment_contacts'])


def test_no_flight_solution_is_explicit_and_does_not_fake_a_hit(monkeypatch):
    import ping_pong_sim.demos.interception_demo as module
    from ping_pong_sim.planning.inverse_shot import SearchResult

    def no_solution(*args, **kwargs):
        return SearchResult(
            'no_valid_candidate', None, 'evaluation_budget', 1, 0.0, 0, 0, 'test no solution'
        )

    monkeypatch.setattr(module, 'search_shot', no_solution)
    case = module.make_case(7)
    assert case['report']['contact_solver']['status'] == 'not_attempted'
    assert case['interaction']['contact_count'] == 0
    assert len(case['predicted']) == 0 and len(case['flight_path']) == 0
