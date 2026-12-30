"""Same-shot gradient comparison uses actual incoming/contact/world execution."""

import json
import numpy as np
import pytest
from ping_pong_sim.demos.interception_demo import make_pair, select_solver, make_case


@pytest.fixture(scope='module')
def pair():
    return make_pair(7)


def test_identical_inputs_and_shared_clock(pair):
    cases = pair['_solver_cases']
    a, b = cases.values()
    assert a['report']['initial'] == b['report']['initial']
    assert a['report']['requested'] == b['report']['requested']
    assert a['report']['interception'] == b['report']['interception']
    assert a['report']['contact_model'] == b['report']['contact_model']
    assert a['report']['contact_model']['type'] == 'calibrated'
    from importlib.resources import files

    frozen = json.loads(
        files('ping_pong_sim').joinpath('data/models/calibrated-contact.json').read_text()
    )
    assert a['report']['contact_model']['law'] == frozen['law']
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
    flight = b['report']['flight']
    if flight['gradient_evaluations'] == 0:
        # A verified seed hit now exits before any derivative is needed.
        assert flight['status'] == flight['termination'] == 'target_met'
        assert flight['evaluations'] == 1
    else:
        assert flight['gradient_evaluations'] > 0
    # Incoming trajectories stay identical before the independently moving disks touch.
    mask = a['interaction']['times'] < -0.01
    np.testing.assert_allclose(
        a['interaction']['positions'][mask], b['interaction']['positions'][mask]
    )
    assert a['interaction'] is not b['interaction']


def test_toggle_retains_cached_solution_and_playback_settings(pair, monkeypatch):
    import ping_pong_sim.demos.interception_demo as demo

    def forbidden(*a, **k):
        raise AssertionError('toggling must not solve or execute again')

    monkeypatch.setattr(demo, 'make_case', forbidden)
    old = pair['_solver_cases']['finite_difference']
    old.update(t=0.125, camera='side', paused=True)
    chosen = select_solver(old, 'backprop')
    assert chosen is pair['_solver_cases']['backprop']
    assert chosen['t'] == 0.125 and chosen['camera'] == 'side' and chosen['paused']
    with pytest.raises(ValueError):
        select_solver(chosen, 'invalid')


def test_invalid_gradient_rejected():
    with pytest.raises(ValueError):
        make_case(gradient_mode='invalid')


def test_clip_query_routes_and_caches_both_solvers_without_switching_focus():
    import threading
    from urllib.request import urlopen
    from urllib.error import HTTPError
    from ping_pong_sim.demos.inverse_contact_demo import Server

    calls = []

    def factory(seed):
        pair = {}
        for mode in ('finite_difference', 'backprop'):
            pair[mode] = dict(
                t=0.0,
                paused=True,
                camera='oblique',
                scale=1.0,
                report={'flight': {'gradient_mode': mode}},
            )
        for case in pair.values():
            case['_solver_cases'] = pair
        return pair['finite_difference']

    class FakeRenderer:
        def bundle(self, case):
            mode = case['report']['flight']['gradient_mode']
            calls.append((mode, case['camera']))
            return {'times': [0.0, 1.0], 'frames': [mode, case['camera']]}

    server = Server('127.0.0.1', 0, case_factory=factory, case_selector=select_solver)
    server.renderer = FakeRenderer()
    thread = threading.Thread(target=server.http.serve_forever)
    thread.start()
    base = 'http://127.0.0.1:' + str(server.http.server_address[1])

    def get(path):
        with urlopen(base + path) as response:
            return json.load(response)

    try:
        for mode in ('finite_difference', 'backprop'):
            clip = get('/clip?solver=' + mode + '&camera=side')
            assert clip['frames'] == [mode, 'side']
            assert get('/clip?solver=' + mode + '&camera=side') == clip
        assert len(calls) == 2
        assert get('/state')['report']['flight']['gradient_mode'] == 'finite_difference'
        with pytest.raises(HTTPError) as error:
            get('/clip?solver=invalid')
        assert error.value.code == 400
        assert get('/state')['report']['flight']['gradient_mode'] == 'finite_difference'
    finally:
        server.http.shutdown()
        thread.join()
        server.http.server_close()
