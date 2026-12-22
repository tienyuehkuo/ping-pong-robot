import json
import os
import threading
from http.server import ThreadingHTTPServer
from urllib.request import Request, urlopen
from urllib.error import HTTPError
import numpy as np
import pytest
from ping_pong_sim.demos import multiview_demo as demo
from ping_pong_sim.physics.forward_flight import BallState, predict_states


def test_independent_world_and_sensor_boundary(monkeypatch):
    real = demo.multi_estimate
    received = []

    def spy(streams, observers, **kwargs):
        assert len(streams) == len(observers) == 2
        assert all(s.shape[1] == 3 for s in streams)
        assert set(kwargs) == {'spin_sigma_rad_s', 'angular_sigma_rad'}
        received.append(streams)
        return real(streams, observers, **kwargs)

    monkeypatch.setattr(demo, 'multi_estimate', spy)
    model, data, r = demo.make_case(noise=0.0)
    expected = predict_states(
        BallState.from_vector(np.array(r['initial_truth']), 0.0), r['times'], dt=0.0005
    )
    np.testing.assert_allclose(r['truth'], [s.position for s in expected], atol=0.002)
    assert len(received) == 1 and r['rates_hz'] == [30, 30]
    assert model.nbody == 2 and data.ncon == 0
    assert r['methods']['two']['future_error_m'] < 0.01
    assert r['target_s'] == 0.4
    assert r['counts'] == list(map(len, r['measurements']))
    json.dumps(r, allow_nan=False)


def test_noise_and_baseline_do_not_change_world():
    a = demo.make_case(noise=0.0)[-1]
    b = demo.make_case(noise=0.001, baseline=0.12)[-1]
    np.testing.assert_array_equal(a['truth'], b['truth'])
    assert a['measurements'] != b['measurements']


def test_failures_retained_and_short_window():
    _, batch = demo.make_batch(window=0.1, size=2)
    assert batch['summary']['mono']['failed'] == 2
    assert batch['summary']['mono']['within_10cm'] == 0
    assert all(c['methods']['mono']['predicted'] is None for c in batch['cases'])


@pytest.mark.parametrize(
    'kwargs',
    [{'noise': float('nan')}, {'window': 0.25}, {'baseline': 0.0}, {'size': 0}, {'seed': -1}],
)
def test_invalid_settings(kwargs):
    with pytest.raises(ValueError):
        demo.make_batch(**kwargs)


def test_http_resources_export_and_versioning(monkeypatch):
    monkeypatch.setattr(
        demo, 'render_case', lambda case, view: {name: [b'PNG'] * 31 for name in demo.METHODS}
    )
    cases, batch = demo.make_batch(size=1)
    server = ThreadingHTTPServer(('127.0.0.1', 0), demo.handler(cases, batch))
    worker = threading.Thread(target=server.serve_forever, daemon=True)
    worker.start()
    base = 'http://127.0.0.1:' + str(server.server_port)

    def get(path):
        with urlopen(base + path) as r:
            return r.read()

    try:
        assert get('/health') == b'ok'
        assert b'Monocular vs two-view' in get('/')
        assert json.loads(get('/batch'))['settings']['size'] == 1
        assert get('/frame/two/overview/0?case=0&version=0') == b'PNG'
        settings = dict(noise=0.001, window=0.1, baseline=0.4, seed=42, size=1)
        with urlopen(
            Request(
                base + '/generate',
                data=json.dumps(settings).encode(),
                headers={'Content-Type': 'application/json'},
            )
        ) as r:
            generated = json.load(r)
        assert generated['version'] == 1
        assert generated['settings'] == settings
        with pytest.raises(HTTPError) as e:
            get('/frame/mono/side/0?version=0')
        assert e.value.code == 409
        with pytest.raises(HTTPError):
            get('/frame/invalid/overview/0')
        with pytest.raises(HTTPError):
            get('/frame/two/overview/31')
        with pytest.raises(HTTPError):
            urlopen(Request(base + '/generate', data=b'{}'))
    finally:
        server.shutdown()
        server.server_close()
        worker.join()


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt-in')
def test_native_side_by_side_frames():
    case = demo.make_case()
    for view in ('overview', 'side'):
        frames = demo.render_case(case, view)
        assert set(frames) == set(demo.METHODS)
        for images in frames.values():
            assert len(images) == len(set(images)) == 31
            assert images[0].startswith(b'\x89PNG')
        assert frames['mono'][-1] != frames['two'][-1]
