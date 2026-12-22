import json
import os
from threading import Thread
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import urlopen
import numpy as np
import pytest
from ping_pong_sim.demos import rgb_demo as demo


@pytest.mark.parametrize(
    'settings',
    [
        (-1, 0, 'clean'),
        (True, 0, 'clean'),
        (0, -1, 'clean'),
        (0, 1000, 'clean'),
        (0, True, 'clean'),
        (0, 0, 'other'),
    ],
)
def test_validate(settings):
    with pytest.raises(ValueError):
        demo.validate(*settings)


def test_project_camera_conventions():
    from ping_pong_sim.perception.camera_bearing import CameraCalibration
    from ping_pong_sim.estimation.multiview_bearing import Observer

    c = CameraCalibration(80, 60, 80, 80, 39.5, 29.5, Observer([0, 0, 0]))
    assert demo.project([[0, 0, 1], [0, 0, -1]], c) == [[39.5, 29.5], None]


def test_http_routes_and_revision(monkeypatch):
    monkeypatch.setattr(
        demo,
        'make_batch',
        lambda *args: (dict(events=[], settings=dict(mode=args[2])), {(0, 0, False): b'png'}),
    )
    state = demo.Demo()
    server = ThreadingHTTPServer(('127.0.0.1', 0), demo.handler(state))
    thread = Thread(target=server.serve_forever, daemon=True)
    thread.start()
    root = f'http://127.0.0.1:{server.server_port}'
    try:
        assert urlopen(root + '/health').read() == b'ok'
        assert b'RGB' in urlopen(root + '/').read()
        with pytest.raises(HTTPError) as exc:
            urlopen(root + '/batch')
        assert exc.value.code == 404
        batch = json.load(urlopen(root + '/generate?seed=2&case=0&mode=clean'))
        assert batch['revision'] == 1
        assert json.load(urlopen(root + '/batch')) == batch
        assert urlopen(root + '/frame?camera=0&index=0&revision=1').read() == b'png'
        for path, code in [
            ('/generate?seed=invalid', 400),
            ('/frame?revision=0', 409),
            ('/frame?revision=1&camera=-1&index=0', 404),
            ('/other', 404),
        ]:
            with pytest.raises(HTTPError) as exc:
                urlopen(root + path)
            assert exc.value.code == code
    finally:
        server.shutdown()
        server.server_close()
        thread.join()


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt-in')
def test_native_per_arrival_pipeline_and_no_ball(monkeypatch):
    from ping_pong_sim.simulation.table_scene import render_case

    captured = render_case(20261207, 0)
    monkeypatch.setattr(demo, 'render_case', lambda *args: captured)
    original = demo.estimate
    counts = []

    def spy(streams, observers, **kwargs):
        assert all(s.shape[1] == 3 for s in streams)
        assert len(observers) == 2
        counts.append(sum(map(len, streams)))
        return original(streams, observers, **kwargs)

    monkeypatch.setattr(demo, 'estimate', spy)
    batch, assets = demo.make_batch()
    assert np.all(np.diff([e['time_s'] for e in batch['events']]) >= 0)
    assert all(e['detection_wall_ms'] > 0 and e['detection_cpu_ms'] > 0 for e in batch['events'])
    assert len(counts) > 5 and np.all(np.diff(counts) == 1)
    final = batch['events'][-1]
    assert final['forecast_error_m'] < 0.1
    assert final['solver_status'] in ('ok', 'weak_spin', 'ill_conditioned')
    assert len(assets) == 3 * len(batch['events'])
    assert batch['scene']['direction'] == 'incoming'
    assert batch['scene']['camera_side'] == '+X'
    assert all(c['position'][0] > 1.37 for c in batch['calibration'])
    assert assets[(2, 0, False)] != assets[(2, len(batch['events']) - 1, False)]
    assert len(final['solved_path_world']) == 61
    assert all(v[0] == 137 and v[1:4] == b'PNG' for v in assets.values())
    assert assets[(0, 0, False)] != assets[(0, 0, True)]
    json.dumps(batch, allow_nan=False)
    for mode in ('blank', 'distractor'):
        rejected, _ = demo.make_batch(mode=mode)
        assert all(e['solver_status'] == 'waiting_for_detections' for e in rejected['events'])
        assert all(e['forecast'] is None for e in rejected['events'])
    clutter, _ = demo.make_batch(mode='distractor_only')
    assert all(e['forecast_error_m'] is None for e in clutter['events'])
    assert all(e['detection']['status'] == 'detected' for e in clutter['events'])


def test_flight_family_diversity_and_repeatability():
    from ping_pong_sim.simulation.table_scene import launch, flight_info, FLIGHT_FAMILIES

    states = [launch(20261207, 2 * i) for i in range(8)]
    assert len(FLIGHT_FAMILIES) == 8
    assert len({flight_info(20261207, 2 * i)['name'] for i in range(8)}) == 8
    speeds = [np.linalg.norm(v) for _, v, _ in states]
    assert max(speeds) - min(speeds) > 4
    assert np.ptp([p[2] for p, _, _ in states]) > 0.9
    assert np.ptp([v[1] for _, v, _ in states]) > 5
    assert max(np.linalg.norm(s) for _, _, s in states) >= 240
    for i in range(8):
        for a, b in zip(states[i], launch(20261207, 2 * i)):
            np.testing.assert_array_equal(a, b)
        assert launch(20261207, 2 * i)[1][0] > 0
        assert launch(20261207, 2 * i + 1)[1][0] < 0
