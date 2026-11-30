import json
import os

import mujoco
import numpy as np
import pytest

from ping_pong_sim.ball_physics import TIMESTEP
from ping_pong_sim.demo_server import DemoStreamState
from ping_pong_sim.inverse_replay import InverseShotReplay, export_replay
from ping_pong_sim.inverse_shot import SearchConfig

CONFIG = SearchConfig(starts=1, max_evaluations=180, wall_time_s=15,
                      time_bounds=(.25, .65), max_spin=150)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_opposite_side_target_and_actual_physics_arrival(side):
    demo = InverseShotReplay(seed=7, launch_side=side, search_config=CONFIG)
    c = demo.result.candidate
    assert c is not None
    assert demo.last_launch['position'][0] * demo.target_position[0] < 0
    assert demo.world.model.opt.timestep == TIMESTEP
    np.testing.assert_array_equal(demo.world.model.pair_solref, demo.world._initial_pair_solref)
    # Individual movement comes from actual time-stepping, not prescribed poses.
    before = demo.world.data.qpos[demo.world.ball_q:demo.world.ball_q+3].copy()
    demo.step_once()
    after = demo.world.data.qpos[demo.world.ball_q:demo.world.ball_q+3].copy()
    np.testing.assert_allclose(after-before, c.launch.velocity * TIMESTEP, atol=1e-7)
    while demo.arrival_actual is None:
        demo.step_once()
    assert demo.arrival_actual.time == pytest.approx(c.duration, abs=1e-10)
    assert demo.world.data.time == pytest.approx(c.duration, abs=1e-10)
    assert demo.arrival_error_m < .01
    assert demo.arrival_prediction_error_m < .001
    assert demo.contacts_before_arrival == []
    assert demo.arrival_actual.position[0] * demo.last_launch['position'][0] < 0
    status = DemoStreamState(demo).status()
    assert status['mode'] == 'inverse'
    assert status['actual_position_error_m'] == demo.arrival_error_m
    json.dumps(status, allow_nan=False)


def test_markers_do_not_change_physical_state_or_model():
    demo = InverseShotReplay(seed=1, search_config=CONFIG)
    model, data = demo.world.model, demo.world.data
    count, qpos, qvel = model.ngeom, data.qpos.copy(), data.qvel.copy()
    scene = mujoco.MjvScene(model, maxgeom=1000)
    demo.decorate_scene(scene)
    assert scene.ngeom >= 6
    assert model.ngeom == count
    np.testing.assert_array_equal(data.qpos, qpos)
    np.testing.assert_array_equal(data.qvel, qvel)
    rgba = scene.geoms[1].rgba
    assert rgba[1] > rgba[0] and rgba[1] > rgba[2]  # green target marker


@pytest.mark.skipif(os.environ.get('TEST_RENDER') != '1', reason='Opt-in OSMesa inverse GIF export')
def test_rendered_export_contains_actual_measurements(tmp_path):
    from PIL import Image
    report = export_replay(tmp_path/'replay.gif', balls=1, width=480, height=300, fps=10)
    assert report['shots'][0]['actual_position_error_m'] < .01
    assert report['shots'][0]['contacts_before_arrival'] == []
    with Image.open(report['path']) as image:
        assert image.n_frames > 10
        assert image.size == (480, 300)
    assert json.loads((tmp_path/'replay.json').read_text())['shots'] == report['shots']


def test_no_candidate_is_not_animated():
    from dataclasses import replace
    demo = InverseShotReplay(seed=7, search_config=replace(CONFIG, wall_time_s=1e-300))
    assert demo.result.candidate is None
    initial = demo.world.data.qpos.copy()
    assert not demo.advance(.1)
    np.testing.assert_array_equal(demo.world.data.qpos, initial)
    assert demo.arrival_actual is None


@pytest.mark.skipif(os.environ.get('TEST_RENDER') != '1', reason='Opt-in inverse HTTP viewer')
def test_inverse_http_viewer_frame_and_metrics():
    import threading
    import urllib.request
    from http.server import ThreadingHTTPServer
    from ping_pong_sim.demo_server import make_handler
    demo = InverseShotReplay(seed=7, search_config=CONFIG)
    state = DemoStreamState(demo, width=480, height=300, fps=10)
    state.playback_speed = .25
    state.start()
    server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(state))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        base = f'http://127.0.0.1:{server.server_address[1]}'
        with urllib.request.urlopen(base+'/frame.jpg', timeout=30) as response:
            jpeg = response.read()
            assert jpeg.startswith(bytes([255, 216])) and len(jpeg) > 1000
        with urllib.request.urlopen(base+'/status', timeout=30) as response:
            status = json.loads(response.read())
            assert status['mode'] == 'inverse'
            assert status['launch']['position'][0] * status['target_position_m'][0] < 0
        request = urllib.request.Request(base+'/control',
            data=json.dumps(dict(action='camera', value='side_view')).encode(),
            headers={'Content-Type': 'application/json'}, method='POST')
        with urllib.request.urlopen(request, timeout=30) as response:
            assert json.loads(response.read())['camera'] == 'side_view'
    finally:
        server.shutdown()
        server.server_close()
        state.stop()
