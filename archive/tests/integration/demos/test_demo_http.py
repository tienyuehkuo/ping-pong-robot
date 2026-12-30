"""HTTP lifecycle regressions; no expensive native generation required."""

from concurrent.futures import Future, ThreadPoolExecutor
from threading import Event, Thread
from http.server import ThreadingHTTPServer
from urllib.request import urlopen
import json
import socket
import struct
from types import SimpleNamespace
import pytest
from ping_pong_sim.demos.rgb_demo import handler
from ping_pong_sim.demos import closed_loop_demo as closed
from ping_pong_sim.control.timing_config import TimingConfig


@pytest.mark.parametrize('error', [BrokenPipeError, ConnectionResetError, ConnectionAbortedError])
@pytest.mark.parametrize('stage', ['headers', 'body'])
@pytest.mark.parametrize('status', [200, 400, 500])
def test_disconnect_never_attempts_a_second_response(error, stage, status):
    def generate(*args):
        if status == 400:
            raise ValueError('invalid input')
        if status == 500:
            raise RuntimeError('generation failed')
        return {'revision': 1}

    cls = handler(SimpleNamespace(generate=generate))
    request = object.__new__(cls)
    request.path = '/generate'
    request.close_connection = False
    sent = []
    request.send_response = lambda code: sent.append(code)
    request.send_header = lambda *args: None

    def disconnected(*args):
        raise error('client disconnected')

    request.end_headers = disconnected if stage == 'headers' else lambda: None
    request.wfile = SimpleNamespace(write=disconnected)
    request.do_GET()
    assert sent == [status]
    assert request.close_connection


def test_unexpected_generation_error_still_returns_500():
    def generate(*args):
        raise RuntimeError('generation failed')

    cls = handler(SimpleNamespace(generate=generate))
    request = object.__new__(cls)
    request.path = '/generate'
    sent = []
    bodies = []
    request.send_response = lambda code: sent.append(code)
    request.send_header = lambda *args: None
    request.end_headers = lambda: None
    request.wfile = SimpleNamespace(write=bodies.append)
    request.do_GET()
    assert sent == [500]
    assert bodies == [b'RuntimeError: generation failed']


def test_real_client_reset_during_generation_then_reload_recovers(monkeypatch):
    entered = Event()
    waiter = Event()
    release = Event()
    finished = Event()
    calls = []
    failures = []
    completed = []

    class WatchedFuture(Future):
        def result(self, *args, **kwargs):
            waiter.set()
            return super().result(*args, **kwargs)

    monkeypatch.setattr(closed, 'Future', WatchedFuture)

    def generate(*args, **kwargs):
        calls.append(1)
        entered.set()
        assert release.wait(5)
        return {'padding': 'x' * 2_000_000}, {}

    monkeypatch.setattr(closed, 'make_batch', generate)
    base = handler(closed.Demo(), 'closed_loop_demo.html', closed.generate_query)

    class Handler(base):
        def do_GET(self):
            try:
                super().do_GET()
            finally:
                completed.append(1)
                if len(completed) >= 2:
                    finished.set()

    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    server.handle_error = lambda *args: failures.append(1)
    thread = Thread(target=server.serve_forever, daemon=True)
    thread.start()
    root = f'http://127.0.0.1:{server.server_port}'
    client = socket.create_connection(server.server_address)
    try:
        client.sendall(b'GET /generate HTTP/1.0\r\nHost: localhost\r\n\r\n')
        assert entered.wait(5)
        with ThreadPoolExecutor(max_workers=1) as pool:
            reload = pool.submit(lambda: json.load(urlopen(root + '/generate', timeout=10)))
            try:
                assert waiter.wait(5)
                client.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
                client.close()
            finally:
                release.set()
            assert reload.result(timeout=10)['revision'] == 1
        assert finished.wait(5)
        assert len(calls) == 1
        assert not failures
        assert urlopen(root + '/health', timeout=3).read() == b'ok'
    finally:
        release.set()
        client.close()
        server.shutdown()
        server.server_close()
        thread.join()


@pytest.mark.parametrize('fail', [False, True])
def test_overlapping_identical_generation_shares_work_and_releases_failure(monkeypatch, fail):
    entered = Event()
    waiter = Event()
    release = Event()
    calls = []

    class WatchedFuture(Future):
        def result(self, *args, **kwargs):
            waiter.set()
            return super().result(*args, **kwargs)

    monkeypatch.setattr(closed, 'Future', WatchedFuture)

    def generate(*args, **kwargs):
        calls.append(args)
        entered.set()
        assert release.wait(5)
        if fail:
            raise RuntimeError('controlled generation failure')
        return {'settings': {'case': args[1]}}, {(2, 0, False): b'png'}

    monkeypatch.setattr(closed, 'make_batch', generate)
    state = closed.Demo()
    cfg = TimingConfig()
    with ThreadPoolExecutor(max_workers=2) as pool:
        first = pool.submit(state.generate, 7, 0, 'clean', cfg)
        assert entered.wait(5)
        second = pool.submit(state.generate, 7, 0, 'clean', cfg)
        try:
            assert waiter.wait(5)
            # The expensive job must not monopolize the current assets lock.
            assert state.lock.acquire(timeout=1)
            state.lock.release()
        finally:
            release.set()
        if fail:
            for future in (first, second):
                with pytest.raises(RuntimeError, match='controlled'):
                    future.result(timeout=5)
            assert state.batch is None and state.revision == 0
        else:
            assert first.result(timeout=5) is second.result(timeout=5)
            assert state.revision == 1
    assert len(calls) == 1
    assert not state._pending
    # No permanent cache: a later explicit Generate is a fresh measured run.
    monkeypatch.setattr(closed, 'make_batch', lambda *args, **kwargs: ({}, {}))
    assert state.generate(7, 0, 'clean', cfg)['revision'] == (1 if fail else 2)
