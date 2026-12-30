import os
import numpy as np
import pytest
from ping_pong_sim.demos import bearing_demo


def test_independent_world_and_measurements(monkeypatch):
    original = bearing_demo.estimate
    received = []

    def spy(observations, **kwargs):
        assert observations.shape == (16, 3)
        assert set(kwargs) == {'angular_sigma_rad'}
        received.append(observations.copy())
        return original(observations, **kwargs)

    monkeypatch.setattr(bearing_demo, 'estimate', spy)
    model, data, truth, predicted, observer, report = bearing_demo.make_case()
    assert len(received) == 1
    # Independent MuJoCo explicit applied wrench vs predictor RK4: integration
    # error and fit conditioning prevent a numerical-exact overlap claim.
    np.testing.assert_allclose(truth, predicted, atol=0.01)
    assert report['observed_until_s'] == 0.5
    assert report['future_200ms_error_m'] < 0.01
    assert report['estimated_initial_spin'] is not None
    assert np.linalg.norm(report['initial_spin']) > 0
    assert report['flight_model'] == 'forward_flight.predict_states + Aerodynamics()'
    assert model.nbody == 2 and model.ngeom == 2
    assert data.ncon == 0


def test_noise_changes_estimate_not_world():
    a = bearing_demo.make_case(0.0)
    b = bearing_demo.make_case(0.001)
    np.testing.assert_array_equal(a[2], b[2])
    assert np.linalg.norm(a[3] - b[3]) > 0.001
    assert b[-1]['future_200ms_error_m'] < 1


@pytest.mark.skipif(os.getenv('TEST_NATIVE_RENDER') != '1', reason='native renderer opt-in')
def test_native_frames():
    frames = bearing_demo.render_case(bearing_demo.make_case(0.001))
    assert set(frames) == {'overview', 'side'}
    for view in frames.values():
        assert len(view) == 31
        assert len(set(view)) == 31
        assert view[0].startswith(b'\x89PNG')


def test_random_cases_are_reproducible_and_diverse():
    a = bearing_demo.make_case(0.001, 16, 42, True)
    b = bearing_demo.make_case(0.001, 16, 42, True)
    c = bearing_demo.make_case(0.001, 16, 43, True)
    np.testing.assert_array_equal(a[2], b[2])
    np.testing.assert_array_equal(a[3], b[3])
    assert not np.array_equal(a[2], c[2])
    exact = bearing_demo.make_case(0, 16, 42, True)
    np.testing.assert_allclose(exact[2], exact[3], atol=0.03)


def test_batch_keeps_all_results_and_statistics():
    cases, batch = bearing_demo.make_batch(0.001, 6, 7, 12)
    assert len(cases) == len(batch['cases']) == 12
    summary = batch['summary']
    errors = [
        r['future_200ms_error_m'] for r in batch['cases'] if r['future_200ms_error_m'] is not None
    ]
    assert summary['returned'] + summary['failed'] == 12
    assert summary['median_m'] == np.median(errors)
    assert summary['p95_m'] == np.percentile(errors, 95)
    assert summary['max_m'] == max(errors)
    assert summary['within_10cm'] == sum(e <= 0.1 for e in errors)


def test_solver_failure_remains_in_batch(monkeypatch):
    def fail(*args, **kwargs):
        raise ValueError('deliberate degeneracy')

    monkeypatch.setattr(bearing_demo, 'estimate', fail)
    cases, batch = bearing_demo.make_batch(size=3)
    assert batch['summary']['failed'] == 3
    assert batch['summary']['median_m'] is None
    assert all(r['status'] == 'failed' and r['predicted'] is None for r in batch['cases'])
    assert all(r['failure'] == 'deliberate degeneracy' for r in batch['cases'])


@pytest.mark.parametrize(
    'kwargs', [{'size': 0}, {'size': 201}, {'seed': -1}, {'noise': 0.2}, {'count': 3}]
)
def test_invalid_batch(kwargs):
    with pytest.raises(ValueError):
        bearing_demo.make_batch(**kwargs)


def test_http_batch_generation_and_versioning(monkeypatch):
    import json
    import threading
    from urllib.request import Request, urlopen
    from urllib.error import HTTPError
    from http.server import ThreadingHTTPServer

    monkeypatch.setattr(
        bearing_demo, 'render_case', lambda case: {'overview': [b'PNG'] * 31, 'side': [b'PNG'] * 31}
    )
    cases, batch = bearing_demo.make_batch(size=2)
    server = ThreadingHTTPServer(('127.0.0.1', 0), bearing_demo.handler(cases, batch))
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    base = 'http://127.0.0.1:' + str(server.server_port)

    def get(path):
        with urlopen(base + path) as r:
            return r.read()

    try:
        assert json.loads(get('/batch'))['summary']['total'] == 2
        assert get('/frame/overview/0?case=1&version=0') == b'PNG'
        args = dict(size=3, seed=42, noise=0, observations=6)
        with urlopen(
            Request(
                base + '/generate',
                data=json.dumps(args).encode(),
                headers={'Content-Type': 'application/json'},
            )
        ) as r:
            generated = json.load(r)
        assert generated['version'] == 1
        assert generated['summary']['total'] == 3
        assert generated['cases'][0]['seed'] == 42
        assert json.loads(get('/state?case=2'))['seed'] == 44
        with pytest.raises(HTTPError) as exc:
            get('/frame/overview/0?case=1&version=0')
        assert exc.value.code == 409
        with pytest.raises(HTTPError):
            get('/state?case=-1')
        with pytest.raises(HTTPError):
            urlopen(Request(base + '/generate', data=b'{}'))
        assert json.loads(get('/batch'))['version'] == 1
    finally:
        server.shutdown()
        server.server_close()
        worker.join()


def test_world_uses_existing_aerodynamics_and_thin_shell():
    from ping_pong_sim.physics.forward_flight import BallState, predict_states
    from ping_pong_sim.physics.ball_physics import INERTIA, MASS, RADIUS

    case = bearing_demo.make_case(0.0, 16, 7)
    model, _, truth, _, _, report = case
    expected = predict_states(
        BallState(report['initial_position'], report['initial_velocity'], report['initial_spin']),
        report['times'],
    )
    np.testing.assert_allclose(truth, [s.position for s in expected], atol=0.002)
    assert model.body('ball').mass == MASS
    np.testing.assert_allclose(model.body('ball').inertia, [INERTIA] * 3)
    assert model.geom('ball').size[0] == RADIUS
    assert np.linalg.norm(np.array(report['truth_spins'][-1])) < np.linalg.norm(
        report['initial_spin']
    )
    ballistic = (
        np.array(report['initial_position'])
        + np.array(report['times'])[:, None] * report['initial_velocity']
    )
    ballistic[:, 2] -= 0.5 * 9.81 * np.array(report['times']) ** 2
    assert np.linalg.norm(truth[-1] - ballistic[-1]) > 0.1
