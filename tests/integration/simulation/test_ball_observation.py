import os
import subprocess
import sys

import numpy as np
import pytest

from ping_pong_sim.perception.ball_observation import observe_ball


def frame():
    image = np.zeros((60, 80, 3), dtype=np.uint8)
    image[20:25, 30:35] = [255, 120, 10]
    return image


def test_observation_uses_capture_time_and_does_not_mutate():
    image = frame()
    before = image.copy()
    result = observe_ball(image, 0.125)
    assert result.status == 'detected'
    assert result.center == (32.0, 22.0)
    assert result.capture_time == 0.125
    assert result.radius_px == pytest.approx(np.sqrt(25 / np.pi))
    np.testing.assert_array_equal(image, before)


def test_distractor_components_are_not_averaged():
    image = frame()
    image[40:45, 60:65] = [255, 120, 10]
    result = observe_ball(image, 0.0)
    assert result.status == 'ambiguous'
    assert result.candidate_count == 2
    assert result.center is None and result.radius_px is None


def test_noise_and_elongated_clutter_are_rejected():
    image = frame()
    image[2, 2] = [255, 120, 10]
    image[45:48, 10:50] = [255, 120, 10]
    assert observe_ball(image, 0.0).center == (32.0, 22.0)


def test_missing_and_clipped_ball():
    image = np.zeros((60, 80, 3), dtype=np.uint8)
    assert observe_ball(image, 0.0).status == 'missing'
    image[:4, 30:35] = [255, 120, 10]
    assert observe_ball(image, 0.0).status == 'missing'


ARM_YELLOW = [255, 156, 0]


def test_arm_colored_shapes_are_not_balls():
    image = frame()
    expected = observe_ball(image, 0.0)
    image[40:46, 60:66] = ARM_YELLOW
    image[45:58, 5:50] = ARM_YELLOW
    assert observe_ball(image, 0.0) == expected
    image[20:25, 30:35] = 0
    assert observe_ball(image, 0.0).status == 'missing'


def test_ball_in_front_of_the_arm_is_measured_by_its_orange_part():
    image = np.zeros((60, 80, 3), dtype=np.uint8)
    image[10:50, 10:60] = ARM_YELLOW
    image[20:25, 30:35] = [255, 120, 10]
    result = observe_ball(image, 0.0)
    assert result.status == 'detected' and result.center == (32.0, 22.0)


def test_pale_highlight_still_counts_towards_the_center():
    image = frame()
    image[20:22, 30:35] = [255, 175, 60]
    assert observe_ball(image, 0.0).center == (32.0, 22.0)


@pytest.mark.skipif(not os.getenv('TEST_NATIVE_RENDER'), reason='native render opt-in')
def test_ball_is_found_among_rendered_arms():
    import mujoco as m

    from ping_pong_sim.demos.arm_gallery import add_parts
    from ping_pong_sim.simulation import rally_arm
    from ping_pong_sim.simulation.rally_world import rally_xml

    model = m.MjModel.from_xml_string(*rally_arm.with_arm_meshes(rally_xml()))
    data = m.MjData(model)
    ball = model.jnt_qposadr[model.body_jntadr[model.body('ball').id]]
    normals = {1: [-1.0, 0.0, 0.0], -1: [1.0, 0.0, 0.0]}
    parts = []
    for side, normal in normals.items():
        held = np.array([[1.45 * side, 0.3 * side, 0.3]] * 2)
        joints = rally_arm.follow(side, np.array([0.0, 0.1]), held, np.array([normal] * 2))[0]
        state = dict(joints_rad=joints, flags=[], reachable=True)
        parts += rally_arm.arm_parts(side, state, dict(position=held[0]))
    with m.Renderer(model, height=480, width=640) as renderer:
        for x, y, z in ((-0.6, 0.2, 0.3), (0.1, -0.3, 0.25), (0.5, 0.1, 0.1)):
            data.qpos[ball : ball + 3] = [x, y, z]
            m.mj_forward(model, data)
            for camera in range(4):
                renderer.update_scene(data, camera=f'sensor{camera}')
                alone = observe_ball(renderer.render(), 0.0)
                add_parts(renderer.scene, parts, model)
                together = observe_ball(renderer.render(), 0.0)
                assert alone.status == together.status == 'detected'
                # In front of an arm only the orange part counts, about a pixel off.
                np.testing.assert_allclose(together.center, alone.center, atol=1.5)


@pytest.mark.parametrize(
    'image',
    [
        np.zeros((2, 3)),
        np.zeros((2, 3, 3)),
        np.zeros((0, 3, 3), dtype=np.uint8),
        np.zeros((2, 3, 4), dtype=np.uint8),
    ],
)
def test_invalid_image(image):
    with pytest.raises(ValueError):
        observe_ball(image, 0.0)


@pytest.mark.parametrize('timestamp', [-1, np.nan, np.inf])
def test_invalid_timestamp(timestamp):
    with pytest.raises(ValueError):
        observe_ball(frame(), timestamp)


def test_no_world_import_in_fresh_process():
    code = """
import sys
from ping_pong_sim.perception.ball_observation import observe_ball
assert 'mujoco' not in sys.modules
assert 'ping_pong_sim.demos.playground' not in sys.modules
"""
    subprocess.run(
        [sys.executable, '-c', code],
        check=True,
        env={**os.environ, 'PYTHONPATH': os.pathsep.join(sys.path)},
    )
