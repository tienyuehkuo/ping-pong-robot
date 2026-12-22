import json
import os

import mujoco
import numpy as np
import pytest

from ping_pong_sim.physics.ball_physics import TIMESTEP
from ping_pong_sim.demos.demo_server import DemoStreamState
from ping_pong_sim.demos.inverse_replay import InverseShotReplay, export_replay
from ping_pong_sim.planning.inverse_shot import SearchConfig

CONFIG = SearchConfig(
    starts=1, max_evaluations=180, wall_time_s=15, time_bounds=(0.25, 0.65), max_spin=150
)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_opposite_side_target_and_actual_physics_arrival(side):
    demo = InverseShotReplay(
        seed=7, launch_side=side, search_config=CONFIG, objectives='position_time'
    )
    c = demo.result.candidate
    assert c is not None
    assert demo.last_launch['position'][0] * demo.target_position[0] < 0
    assert demo.world.model.opt.timestep == TIMESTEP
    np.testing.assert_array_equal(demo.world.model.pair_solref, demo.world._initial_pair_solref)
    # Individual movement comes from actual time-stepping, not prescribed poses.
    before = demo.world.data.qpos[demo.world.ball_q : demo.world.ball_q + 3].copy()
    demo.step_once()
    after = demo.world.data.qpos[demo.world.ball_q : demo.world.ball_q + 3].copy()
    np.testing.assert_allclose(after - before, c.launch.velocity * TIMESTEP, atol=1e-7)
    while demo.arrival_actual is None:
        demo.step_once()
    assert demo.arrival_actual.time == pytest.approx(c.duration, abs=1e-10)
    assert demo.world.data.time == pytest.approx(c.duration, abs=1e-10)
    assert demo.arrival_error_m < 0.01
    assert demo.arrival_prediction_error_m < 0.001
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

    report = export_replay(
        tmp_path / 'replay.gif',
        balls=1,
        width=480,
        height=300,
        fps=10,
        objectives='position_time',
        search_budget_ms=1000.0,
    )
    assert report['shots'][0]['actual_position_error_m'] < 0.01
    assert report['shots'][0]['contacts_before_arrival'] == []
    with Image.open(report['path']) as image:
        assert image.n_frames > 10
        assert image.size == (480, 300)
    assert json.loads((tmp_path / 'replay.json').read_text())['shots'] == report['shots']


def test_no_candidate_is_not_animated():
    from dataclasses import replace

    demo = InverseShotReplay(seed=7, search_config=replace(CONFIG, wall_time_s=1e-300))
    assert demo.result.candidate is None
    initial = demo.world.data.qpos.copy()
    assert not demo.advance(0.1)
    np.testing.assert_array_equal(demo.world.data.qpos, initial)
    assert demo.arrival_actual is None


@pytest.mark.skipif(os.environ.get('TEST_RENDER') != '1', reason='Opt-in inverse HTTP viewer')
def test_inverse_http_viewer_frame_and_metrics():
    import threading
    import urllib.request
    from http.server import ThreadingHTTPServer
    from ping_pong_sim.demos.demo_server import make_handler

    demo = InverseShotReplay(seed=7, search_config=CONFIG)
    state = DemoStreamState(demo, width=480, height=300, fps=10)
    state.playback_speed = 0.25
    state.start()
    server = ThreadingHTTPServer(('127.0.0.1', 0), make_handler(state))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        base = f'http://127.0.0.1:{server.server_address[1]}'
        with urllib.request.urlopen(base + '/frame.jpg', timeout=30) as response:
            jpeg = response.read()
            assert jpeg.startswith(bytes([255, 216])) and len(jpeg) > 1000
        with urllib.request.urlopen(base + '/status', timeout=30) as response:
            status = json.loads(response.read())
            assert status['mode'] == 'inverse'
            assert status['launch']['position'][0] * status['target_position_m'][0] < 0
        request = urllib.request.Request(
            base + '/control',
            data=json.dumps(dict(action='camera', value='side_view')).encode(),
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        with urllib.request.urlopen(request, timeout=30) as response:
            assert json.loads(response.read())['camera'] == 'side_view'
    finally:
        server.shutdown()
        server.server_close()
        state.stop()


def test_scale_presets_keep_same_six_target_values():
    from dataclasses import replace
    from ping_pong_sim.demos.inverse_replay import SCALE_PRESETS, GOAL_NAMES

    goals = []
    scales = []
    for preset in SCALE_PRESETS:
        demo = InverseShotReplay(
            seed=7, preset=preset, search_config=replace(CONFIG, max_evaluations=1)
        )
        assert demo.objectives == 'all'
        goals.append([np.asarray(getattr(demo.target, name).value) for name in GOAL_NAMES])
        scales.append([getattr(demo.target, name).scale for name in GOAL_NAMES])
        assert len(demo.metric_rows()) == 6
    for target_values in goals[1:]:
        for first, second in zip(goals[0], target_values):
            np.testing.assert_array_equal(first, second)
    assert len({tuple(scale) for scale in scales}) == 5


def test_all_objective_actual_metrics_and_vector_arrows():
    from ping_pong_sim.demos.inverse_replay import GOAL_NAMES
    from ping_pong_sim.planning.inverse_shot import score_state

    demo = InverseShotReplay(seed=7, search_config=CONFIG)
    assert demo.result.candidate is not None
    while demo.arrival_actual is None:
        demo.step_once()
    _, errors, normalized = score_state(demo.arrival_actual, demo.arrival_actual.time, demo.target)
    rows = demo.metric_rows()
    assert {r['name'] for r in rows} == set(GOAL_NAMES)
    for row in rows:
        assert row['actual'] is not None
        assert row['normalized_actual_error'] == pytest.approx(normalized[row['name']])
        expected = (
            np.degrees(errors[row['name']])
            if row['name'].endswith('_direction')
            else errors[row['name']]
        )
        assert row['actual_error'] == pytest.approx(expected)
    assert demo.contacts_before_arrival == []
    assert demo.result.status == 'best_effort'  # scales are not success thresholds
    scene = mujoco.MjvScene(demo.world.model, maxgeom=1000)
    demo.decorate_scene(scene)
    arrows = [g for g in scene.geoms[: scene.ngeom] if g.type == mujoco.mjtGeom.mjGEOM_ARROW]
    assert len(arrows) == 4  # desired and actual velocity and oriented spin
    assert all(np.isfinite(g.pos).all() for g in arrows)


@pytest.mark.skipif(os.environ.get('TEST_RENDER') != '1', reason='Opt-in all-objective worker clip')
def test_all_objective_precomputed_clip_has_world_metrics():
    from ping_pong_sim.demos.inverse_replay import render_clip

    clip = render_clip(seed=7, preset='velocity_first', width=320, height=240, fps=10)
    assert len(clip['frames']) == len(clip['statuses']) > 20
    assert all(jpeg.startswith(bytes([255, 216])) for jpeg in clip['frames'])
    first, last = clip['statuses'][0], clip['statuses'][-1]
    assert first['actual_position_error_m'] is None
    assert last['actual_position_error_m'] is not None
    assert last['replay_source'] == 'buffered actual MuJoCo frames'
    assert len(last['metric_rows']) == 6
    assert all(row['actual'] is not None for row in last['metric_rows'])
    assert last['actual_arrival_time_s'] == pytest.approx(last['arrival_s'], abs=1e-10)


@pytest.mark.parametrize('fps', [0, -1, 1.5, True])
def test_worker_clip_rejects_invalid_fps_before_solving(fps):
    from ping_pong_sim.demos.inverse_replay import render_clip

    with pytest.raises(ValueError, match='positive integer'):
        render_clip(fps=fps)


def test_default_search_budget_is_short_and_reported_honestly():
    from dataclasses import replace

    demo = InverseShotReplay(seed=7)
    assert demo.search_config.wall_time_s == 0.020
    assert demo.search_config.max_evaluations == 32
    status = demo.replay_status()
    assert status['search_evaluations'] <= 32
    assert status['search_budget_ms'] == 20.0
    assert status['search_overrun_ms'] == pytest.approx(
        max(0.0, demo.result.elapsed_s - 0.020) * 1000
    )
    demo.result = replace(demo.result, elapsed_s=0.031)
    assert demo.replay_status()['search_overrun_ms'] == pytest.approx(11.0)
    assert 'not hard real-time' in demo.replay_status()['search_deadline_kind']


@pytest.mark.parametrize('budget', [0, -1, float('nan'), float('inf')])
def test_search_budget_requires_positive_finite_value(budget):
    with pytest.raises(ValueError, match='search_budget_ms'):
        InverseShotReplay(search_budget_ms=budget)


def test_inverse_replay_disables_contacts_even_inside_visual_geometry():
    from dataclasses import replace

    demo = InverseShotReplay(seed=7, search_config=replace(CONFIG, max_evaluations=1))
    w = demo.world
    assert w.model.opt.disableflags & int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
    w.data.qpos[w.ball_q : w.ball_q + 3] = [0, 0, 0.8]  # inside the visual net
    w.data.qvel[w.ball_v : w.ball_v + 3] = [0, 0, -1]
    mujoco.mj_forward(w.model, w.data)
    for _ in range(10):
        demo.step_once()
        assert w.data.ncon == 0
    assert w.data.qvel[w.ball_v + 2] < -1
    assert demo.replay_status()['collisions_enabled'] is False
    assert demo.replay_status()['physics_scope'] == 'pure_flight'
