"""Watching a Gazebo rally in a browser. Needs no Gazebo."""

from http.server import ThreadingHTTPServer
from io import BytesIO
import socket
import threading
import time
from urllib.request import urlopen

from PIL import Image
import pytest

from ping_pong_sim.demos.gazebo_view import LiveMinds, LiveViews, handler
from ping_pong_sim.simulation.picture_feed import PictureFeed

SIZE = 64, 48


def plain(color):
    return Image.new('RGB', SIZE, color).tobytes()


def wait_until(ready):
    limit = time.monotonic() + 5
    while not ready():
        assert time.monotonic() < limit, 'nothing happened in time'
        time.sleep(0.01)


@pytest.fixture
def table():
    """The listening socket of a table that may or may not be playing."""
    with socket.create_server(('127.0.0.1', 0)) as server:
        yield server


@pytest.fixture
def page(table):
    views = LiveViews(*table.getsockname())
    notes = socket.create_server(('127.0.0.1', 0))
    server = ThreadingHTTPServer(('127.0.0.1', 0), handler(views, LiveMinds(notes)))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield views, f'http://127.0.0.1:{server.server_port}'
    server.shutdown()
    server.server_close()
    notes.close()


def next_picture(stream):
    while not (line := stream.readline()).startswith(b'Content-Length'):
        assert line
    stream.readline()
    return Image.open(BytesIO(stream.read(int(line.split(b':')[1])))).convert('RGB')


def test_the_page_shows_each_robot_its_own_live_pictures(table, page):
    _, address = page
    assert b'data-side="-1"' in urlopen(address, timeout=5).read()
    feed = PictureFeed(table)
    streams = {side: urlopen(f'{address}/robot/{side}', timeout=5) for side in (1, -1)}
    wait_until(lambda: feed.watchers)
    for colors in ({1: (200, 0, 0), -1: (0, 0, 200)}, {1: (0, 200, 0), -1: (200, 200, 0)}):
        for side, color in colors.items():
            feed.offer(side, *SIZE, plain(color))
        for side, color in colors.items():
            assert next_picture(streams[side]).getpixel((9, 9)) == pytest.approx(color, abs=6)


def test_the_table_sends_nothing_unless_a_page_is_open(table, page):
    views, address = page
    feed = PictureFeed(table)
    urlopen(address, timeout=5).read()
    assert not feed.watchers and not views.receiving
    stream = urlopen(f'{address}/robot/1', timeout=5)
    wait_until(lambda: feed.watchers)
    stream.close()
    wait_until(lambda: not views.receiving)

    def noticed():
        feed.offer(1, *SIZE, plain('red'))
        return not feed.watchers

    wait_until(noticed)


def test_a_closed_page_is_noticed_while_no_rally_is_played(page):
    views, address = page
    stream = urlopen(f'{address}/robot/1', timeout=5)
    wait_until(lambda: views.pages == 1)
    stream.close()
    wait_until(lambda: not views.pages and not views.receiving)


def test_a_watcher_that_stops_reading_does_not_hold_up_the_table(table):
    feed = PictureFeed(table)
    with socket.create_connection(table.getsockname()):
        wait_until(lambda: feed.watchers)
        picture = bytes(640 * 480 * 3)
        started = time.monotonic()
        for _ in range(300):
            feed.offer(1, 640, 480, picture)
        assert time.monotonic() - started < 0.5
        assert len(feed.watchers[0].newest) <= 1
