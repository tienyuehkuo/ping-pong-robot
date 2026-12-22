"""Actual spawned MuJoCo worker plus HTTP/control loop, opt-in CPU renderer."""

import json
import os
import threading
import time
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

from ping_pong_sim.demos.buffered_replay import BufferedReplayState
from ping_pong_sim.demos.demo_server import make_handler


@pytest.mark.skipif(
    os.environ.get('TEST_RENDER') != '1', reason='Opt-in spawned OSMesa worker/HTTP integration'
)
def test_spawned_worker_does_not_block_controls_and_replays_all_objectives():
    state = BufferedReplayState(seed=7)
    state.start()
    server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(state))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    base = f'http://127.0.0.1:{server.server_address[1]}'
    latencies = []

    def request(path, data=None):
        req = urllib.request.Request(
            base + path,
            data=json.dumps(data).encode() if data else None,
            headers={'Content-Type': 'application/json'},
        )
        started = time.monotonic()
        with urllib.request.urlopen(req, timeout=5) as response:
            result = response.read()
        latencies.append(time.monotonic() - started)
        return result

    try:
        pending = json.loads(request('/status'))
        assert pending['search_state'] == 'loading'
        paused = json.loads(request('/control', dict(action='toggle_pause')))
        assert paused['paused'] is True
        assert max(latencies) < 1.0
        assert request('/frame.jpg').startswith(bytes([255, 216]))  # immediate placeholder
        deadline = time.monotonic() + 120
        while time.monotonic() < deadline:
            loaded = json.loads(request('/status'))
            if loaded['search_state'] != 'loading':
                break
            time.sleep(0.1)
        assert loaded['search_state'] == 'ready', loaded
        assert loaded['displayed_preset'] == 'balanced'
        assert len(loaded['metric_rows']) == 6
        assert loaded['replay_source'] == 'buffered actual MuJoCo frames'
        request('/control', dict(action='toggle_pause'))
        request('/control', dict(action='speed', value=2.0))
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            actual = json.loads(request('/status'))
            if actual['actual_position_error_m'] is not None:
                break
            time.sleep(0.1)
        assert actual['actual_position_error_m'] is not None
        assert all(row['actual'] is not None for row in actual['metric_rows'])
        assert actual['actual_arrival_time_s'] == pytest.approx(actual['arrival_s'], abs=1e-10)
        changing = json.loads(request('/control', dict(action='preset', value='velocity_first')))
        assert changing['requested_seed'] == changing['displayed_seed'] == 7
        assert changing['requested_preset'] == 'velocity_first'
        assert changing['preset'] == changing['displayed_preset'] == 'balanced'
        assert changing['search_state'] == 'loading'
        assert max(latencies) < 1.0
    finally:
        server.shutdown()
        server.server_close()
        state.stop()
