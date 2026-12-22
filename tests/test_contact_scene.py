"""Native MuJoCo scene replay must preserve recorded dynamics."""

import base64
import copy
import io
import json
import os

import numpy as np
from PIL import Image
import pytest

from ping_pong_sim.demos.contact_comparison import build_clip, _cached_simulation, render_worker
from ping_pong_sim.demos.contact_scene import camera_spec, trajectory_segments


def test_full_approach_and_rebound_segments_and_common_camera():
    c = build_clip(8)
    assert c['impact_time'] >= 0.099
    assert c['frames'][0]['time'] == 0
    assert c['frames'][-1]['time'] == pytest.approx(0.26, abs=1e-8)
    for key in ('prediction', 'simulation'):
        segments = trajectory_segments(c, key)
        np.testing.assert_array_equal(segments[0][0], c['frames'][0][key]['position'])
        np.testing.assert_array_equal(segments[-1][1], c['frames'][-1][key]['position'])
        assert len({tuple(s[2]) for s in segments}) == 2
    a = camera_spec(c, 'oblique')
    assert a['distance'] > 0 and len(a['lookat']) == 3
    with pytest.raises(ValueError):
        camera_spec(c, 'fake')


def test_camera_changes_reuse_identical_simulation(monkeypatch):
    import ping_pong_sim.demos.contact_comparison as comparison
    import ping_pong_sim.demos.contact_scene as scene

    calls = []

    def builder(seed, friction, dt):
        calls.append(seed)
        return {'seed': seed}

    monkeypatch.setattr(comparison, 'build_clip', builder)
    monkeypatch.setattr(scene, 'render_scene_clip', lambda clip, camera: dict(clip, camera=camera))
    _cached_simulation.cache_clear()
    render_worker.cache_clear()
    try:
        assert render_worker(7, 0.3, 0.000015625, 'oblique')['camera'] == 'oblique'
        assert render_worker(7, 0.3, 0.000015625, 'side')['camera'] == 'side'
        assert calls == [7]
    finally:
        _cached_simulation.cache_clear()
        render_worker.cache_clear()


@pytest.mark.skipif(
    os.environ.get('TEST_NATIVE_RENDER') != '1', reason='Opt-in actual native renderer'
)
def test_native_frames_preserve_states_and_do_not_step_physics(monkeypatch):
    import mujoco
    from ping_pong_sim.demos.contact_scene import SceneRenderer, render_scene_clip

    clip = build_clip(8)
    before = json.dumps(clip, sort_keys=True)

    def forbidden(*args):
        raise AssertionError('Replay renderer must never step physics')

    monkeypatch.setattr(mujoco, 'mj_step', forbidden)
    renderer = SceneRenderer(clip)
    try:
        assert np.all(renderer.model.geom_contype == 0)
        assert np.all(renderer.model.geom_conaffinity == 0)
        images = []
        for index, key in [
            (0, 'simulation'),
            (len(clip['frames']) - 1, 'prediction'),
            (len(clip['frames']) - 1, 'simulation'),
        ]:
            raw = renderer.frame(index, key)
            with Image.open(io.BytesIO(raw)) as im:
                assert im.size == (560, 360)
                assert np.asarray(im).std() > 10
            images.append(raw)
        assert len(set(images)) == 3
    finally:
        renderer.close()
    assert before == json.dumps(clip, sort_keys=True)
    small = copy.deepcopy(clip)
    small['frames'] = [small['frames'][0], small['frames'][-1]]
    result = render_scene_clip(small)
    assert result['rendering']['source'] == 'native MuJoCo Renderer'
    assert result['rendering']['full_pre_post_trajectories'] is True
    assert result['preparation_s'] >= result['rendering']['render_s']
    for frame in result['frames']:
        for key in ('prediction', 'simulation'):
            assert base64.b64decode(frame['images'][key]).startswith(bytes([255, 216]))
    assert 'images' not in small['frames'][0]
