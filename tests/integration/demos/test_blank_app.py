"""The default demo is empty and does not expose the retained lab."""

from html.parser import HTMLParser
from http.server import HTTPServer
from threading import Thread
from urllib.error import HTTPError
from urllib.request import urlopen

import pytest

from ping_pong_sim.demos.blank_app import BlankDemoHandler


@pytest.fixture
def blank_url():
    server = HTTPServer(('127.0.0.1', 0), BlankDemoHandler)
    worker = Thread(target=server.serve_forever, daemon=True)
    worker.start()
    try:
        yield f'http://127.0.0.1:{server.server_port}'
    finally:
        server.shutdown()
        server.server_close()
        worker.join()


def test_default_page_has_no_visible_content_or_scripts(blank_url):
    class Document(HTMLParser):
        def __init__(self):
            super().__init__()
            self.tags = []
            self.text = []

        def handle_starttag(self, tag, attrs):
            self.tags.append((tag, attrs))

        def handle_data(self, data):
            self.text.append(data)

    with urlopen(blank_url + '/') as response:
        assert response.status == 200
        assert response.headers.get_content_type() == 'text/html'
        assert response.headers['Cache-Control'] == 'no-store'
        document = Document()
        document.feed(response.read().decode())
    assert document.tags == [('html', []), ('head', []), ('title', []), ('body', [])]
    assert document.text == []


def test_healthcheck_remains_available(blank_url):
    with urlopen(blank_url + '/health') as response:
        assert response.status == 200
        assert response.read() == b'ok'


@pytest.mark.parametrize('path', ['/lab/return/', '/lab/research/', '/api/config', '/missing'])
def test_blank_demo_does_not_mount_legacy_routes(blank_url, path):
    with pytest.raises(HTTPError) as error:
        urlopen(blank_url + path)
    assert error.value.code == 404
    assert error.value.read() == b''
