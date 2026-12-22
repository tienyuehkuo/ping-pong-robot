"""The default demo exposes only the minimal random rally workflow."""

from html.parser import HTMLParser
from http.server import HTTPServer
import json
from threading import Thread
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from ping_pong_sim.demos import blank_app
from ping_pong_sim.demos.lab_app import Lab


@pytest.fixture
def demo():
    calls = []

    def rally(config):
        calls.append(config)
        return (
            dict(
                settings={key: config[key] for key in ('seed', 'case', 'mode')},
                duration_s=0.2,
                samples=[dict(time_s=i / 10) for i in range(3)],
            ),
            {(2, i, False): f'png-frame-{i}'.encode() for i in range(3)},
        )

    lab = Lab(generators=dict(rally=rally), max_runs=1)
    server = HTTPServer(('127.0.0.1', 0), blank_app.handler(lab))
    worker = Thread(target=server.serve_forever, daemon=True)
    worker.start()
    try:
        yield dict(url=f'http://127.0.0.1:{server.server_port}', lab=lab, calls=calls)
    finally:
        server.shutdown()
        server.server_close()
        worker.join()


def generate(demo):
    with urlopen(Request(demo['url'] + '/generate', method='POST')) as response:
        return json.load(response)


def test_default_page_has_generate_viewport_and_time_controls(demo):
    class Document(HTMLParser):
        def __init__(self):
            super().__init__()
            self.tags = []
            self.button = False
            self.label = []

        def handle_starttag(self, tag, attrs):
            self.tags.append((tag, dict(attrs)))
            if tag == 'button':
                self.button = True

        def handle_endtag(self, tag):
            if tag == 'button':
                self.button = False

        def handle_data(self, data):
            if self.button:
                self.label.append(data)

    with urlopen(demo['url'] + '/') as response:
        assert response.status == 200
        assert response.headers.get_content_type() == 'text/html'
        assert response.headers['Cache-Control'] == 'no-store'
        document = Document()
        document.feed(response.read().decode())
    visible = [(tag, attrs) for tag, attrs in document.tags if tag in ('button', 'canvas', 'input')]
    assert len(visible) == 4
    assert visible[0] == ('button', dict(id='generate', type='button'))
    assert visible[1][0] == 'canvas' and visible[1][1]['id'] == 'view'
    assert visible[2] == ('button', dict(id='playback', type='button', disabled=None))
    assert visible[3][0] == 'input'
    assert visible[3][1] == {
        'id': 'timeline',
        'type': 'range',
        'min': '0',
        'max': '0',
        'step': '0.001',
        'value': '0',
        'aria-label': 'Demo time',
        'disabled': None,
    }
    assert document.label == ['Generate random demo', 'Play']
    assert all(
        tag
        in (
            'html',
            'head',
            'meta',
            'title',
            'style',
            'body',
            'button',
            'canvas',
            'div',
            'input',
            'script',
        )
        for tag, _ in document.tags
    )
    assert demo['calls'] == []


def test_random_generation_uses_existing_rally_and_native_frame_routes(demo, monkeypatch):
    choices = iter([314159, 23])
    monkeypatch.setattr(blank_app, 'randbelow', lambda bound: next(choices))
    recording = generate(demo)
    assert recording['settings'] == dict(seed=314159, case=23, mode='clean')
    assert recording['frame_times'] == [0, 0.1, 0.2]
    assert recording['duration_s'] == 0.2
    assert len(demo['calls']) == 1
    config = demo['calls'][0]
    assert config['rally_duration_s'] == 6 and config['rally_turns'] == 8
    assert config['timing']['receive_after_bounce']
    assert not config['timing']['anytime'] and not config['timing']['rail_loops']
    for index in range(3):
        url = f'{demo["url"]}/frame?revision={recording["revision"]}&index={index}'
        with urlopen(url) as response:
            assert response.headers.get_content_type() == 'image/png'
            assert response.read() == f'png-frame-{index}'.encode()


def test_every_click_selects_a_new_random_configuration_and_replaces_retained_run(
    demo, monkeypatch
):
    choices = iter([123, 0, 456, 17])
    monkeypatch.setattr(blank_app, 'randbelow', lambda bound: next(choices))
    first = generate(demo)
    second = generate(demo)
    assert first['revision'] != second['revision']
    assert second['settings'] == dict(seed=456, case=17, mode='clean')
    assert len(demo['calls']) == 2
    assert list(demo['lab'].runs) == [second['revision']]
    with pytest.raises(HTTPError) as error:
        urlopen(f'{demo["url"]}/frame?revision={first["revision"]}&index=0')
    assert error.value.code == 404


def test_random_choices_cover_the_full_receive_gallery(monkeypatch):
    from ping_pong_sim.simulation.table_scene import RECEIVE_FAMILIES

    bounds = []

    def choose(bound):
        bounds.append(bound)
        return bound - 1

    monkeypatch.setattr(blank_app, 'randbelow', choose)
    config = blank_app.random_rally_configuration()
    assert bounds == [2147480001, 2 * len(RECEIVE_FAMILIES)]
    assert config['seed'] == 2147480000
    assert config['case'] == 2 * len(RECEIVE_FAMILIES) - 1


def test_generation_failure_is_reported_without_retry_or_losing_previous_run(demo):
    first = generate(demo)
    calls = []

    def fail(config):
        calls.append(config)
        raise RuntimeError('native generation failed')

    demo['lab'].generators['rally'] = fail
    with pytest.raises(HTTPError) as error:
        generate(demo)
    assert error.value.code == 500
    assert json.load(error.value) == dict(error='RuntimeError: native generation failed')
    assert len(calls) == 1
    assert list(demo['lab'].runs) == [first['revision']]


def test_healthcheck_remains_available(demo):
    with urlopen(demo['url'] + '/health') as response:
        assert response.status == 200
        assert response.read() == b'ok'


@pytest.mark.parametrize(
    'path',
    [
        '/lab/return/',
        '/lab/rally/',
        '/lab/research/',
        '/api/config',
        '/missing',
        '/generate',
        '/frame',
        '/frame?revision=missing&index=0',
        '/frame?revision=missing&index=bad',
    ],
)
def test_default_demo_does_not_mount_legacy_or_invalid_routes(demo, path):
    with pytest.raises(HTTPError) as error:
        urlopen(demo['url'] + path)
    assert error.value.code == 404
    assert error.value.read() == b''
