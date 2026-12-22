from dataclasses import replace
import os
import subprocess
import sys
import numpy as np
import pytest
from ping_pong_sim.perception.camera_bearing import (
    CameraCalibration,
    frame_to_bearing,
    solver_stream,
)
from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.estimation.bearing_aero import directions


def camera(**kwargs):
    return replace(CameraCalibration(80, 60, 80.0, 90.0, 39.5, 29.5, Observer([0, 0, 0])), **kwargs)


def frame():
    im = np.zeros((60, 80, 3), dtype=np.uint8)
    im[20:25, 30:35] = [255, 120, 10]
    return im


def test_optical_axes_and_angle_convention():
    c = camera()
    np.testing.assert_allclose(c.pixel_ray([39.5, 29.5]), [0, 0, 1])
    assert c.pixel_ray([50, 40])[0] > 0
    assert c.pixel_ray([50, 40])[1] > 0
    out = frame_to_bearing(frame(), 0.12, c)
    np.testing.assert_allclose(
        directions(np.array([out.theta]), np.array([out.phi]))[0],
        c.pixel_ray(out.detection.center),
        atol=1e-14,
    )
    assert out.row[2] == 0.12


def test_distortion_roundtrip_and_world_rotation():
    rotation = np.array([[0.0, 0, 1], [1, 0, 0], [0, 1, 0]])
    c = camera(
        observer=Observer([3, 1, 2], rotation), distortion=(0.12, -0.03, 0.002, -0.004, 0.01)
    )
    for xy in ([0.0, 0.0], [0.2, -0.15], [-0.3, 0.1]):
        pixel = c.distort(xy) * [c.fx, c.fy] + [c.cx, c.cy]
        ray = np.r_[xy, 1.0]
        ray /= np.linalg.norm(ray)
        np.testing.assert_allclose(c.pixel_ray(pixel), ray, atol=1e-10)
        np.testing.assert_allclose(
            c.observer.rotation_to_world @ c.pixel_ray(pixel), rotation @ ray, atol=1e-10
        )


def test_missing_ambiguous_no_fabricated_rows_or_offset_application():
    c = camera(observer=Observer([0, 0, 0], clock_offset_s=0.023))
    blank = np.zeros_like(frame())
    ambiguous = frame()
    ambiguous[40:45, 60:65] = [255, 120, 10]
    observations = [
        frame_to_bearing(im, t, c)
        for im, t in [(blank, 0.1), (frame(), 0.2), (ambiguous, 0.3), (frame(), 0.4)]
    ]
    assert [o.detection.status for o in observations] == [
        'missing',
        'detected',
        'ambiguous',
        'detected',
    ]
    stream = solver_stream(observations)
    np.testing.assert_array_equal(stream[:, 2], [0.2, 0.4])
    assert solver_stream(observations[:1]).shape == (0, 3)
    with pytest.raises(ValueError):
        solver_stream(observations[::-1])
    with pytest.raises(ValueError):
        solver_stream([observations[1], observations[1]])


@pytest.mark.parametrize(
    'change',
    [
        dict(fx=0),
        dict(fy=np.nan),
        dict(width=0),
        dict(height=2.3),
        dict(width=True),
        dict(distortion=[0, 0]),
        dict(distortion=[0, 0, 0, 0, np.inf]),
    ],
)
def test_invalid_calibration(change):
    with pytest.raises((ValueError, TypeError)):
        camera(**change)


@pytest.mark.parametrize('pixel', [[-1, 20], [80, 20], [10, np.nan], [0, 1, 2]])
def test_bad_pixels(pixel):
    with pytest.raises(ValueError):
        camera().pixel_ray(pixel)


def test_wrong_resolution_rejected():
    with pytest.raises(ValueError):
        frame_to_bearing(np.zeros((30, 40, 3), dtype=np.uint8), 0.0, camera())


def test_no_simulator_import_in_camera_boundary():
    subprocess.run(
        [
            sys.executable,
            '-c',
            "import sys; import ping_pong_sim.perception.camera_bearing; assert 'mujoco' not in sys.modules",
        ],
        check=True,
        env={**os.environ, 'PYTHONPATH': os.pathsep.join(sys.path)},
    )


@pytest.mark.skipif(os.environ.get('TEST_NATIVE_RENDER') != '1', reason='native rendering opt-in')
def test_native_rgb_end_to_end(tmp_path):
    from ping_pong_sim.experiments.bearing.rgb_bearing_audit import evaluate

    report = evaluate(
        cases=2, output=tmp_path, modes=('clean', 'blank', 'distractor', 'distractor_only')
    )
    clean = report['modes']['clean']
    assert clean['detected'] > 0.9 * clean['frames']
    assert clean['fits_returned'] == 2
    assert clean['future_error_m']['max'] < 0.1
    assert clean['pixel_error_px']['max'] < 2.0
    assert report['modes']['blank']['detected'] == 0
    assert report['modes']['blank']['fits_returned'] == 0
    assert report['modes']['distractor']['fits_returned'] == 0
    lone = report['modes']['distractor_only']
    assert lone['false_positive_frames'] == lone['frames']
    assert lone['future_error_m'] is None and lone['pixel_error_px'] is None
    assert lone['fits_returned'] == sum(
        r['fit_returned'] for r in report['rows'] if r['mode'] == 'distractor_only'
    )
