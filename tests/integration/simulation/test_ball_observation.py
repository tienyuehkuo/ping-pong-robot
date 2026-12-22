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
