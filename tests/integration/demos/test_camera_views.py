"""Camera views show the controllers' own pictures and detections, nothing else."""

import io

import numpy as np
from PIL import Image

from ping_pong_sim.demos.camera_views import CameraFilm, camera_views, sight_line
from ping_pong_sim.estimation.multiview_bearing import Observer
from ping_pong_sim.perception.ball_observation import observe_ball
from ping_pong_sim.perception.camera_bearing import CameraCalibration, frame_to_bearing

UPWARD = [np.pi, 0.0, 0.0]
CAMERAS = [dict(position=[0, 0, z], rotation_to_world=np.eye(3).tolist()) for z in (1, 2)]
SAMPLES = [dict(time_s=t, position=[0, 0, 3 + 10 * t]) for t in (0.0, 0.1)]


def observation(name, camera, capture_s, available_s, center=(320.0, 240.0)):
    found = center is not None
    detection = dict(
        status='detected' if found else 'missing',
        center=center,
        radius_px=4.0 if found else None,
    )
    return dict(
        id=name,
        camera=camera,
        capture_s=capture_s,
        available_s=available_s,
        observation=dict(detection=detection, row=UPWARD if found else None),
    )


def test_each_camera_gets_its_own_frames_and_misses_stay_unmarked():
    peers = {
        '1': dict(
            cameras=CAMERAS,
            observations=[
                observation('1:1:0', 1, 0.01, 0.03, center=None),
                observation('1:0:0', 0, 0.00, 0.02),
            ],
        ),
        '-1': dict(
            cameras=CAMERAS,
            observations=[observation('-1:0:0', 0, 0.00, 0.02, center=(10.5, 20.25))],
        ),
    }
    views = camera_views(dict(continuous_peers=peers, samples=SAMPLES))
    assert [view['label'] for view in views] == [
        'Controller +X · camera 1',
        'Controller +X · camera 2',
        'Controller −X · camera 1',
    ]
    assert views[0]['frames'] == [
        dict(
            id='1:0:0',
            capture_s=0.0,
            from_s=0.02,
            ball=[320, 240, 4],
            line=[[0, 0, 1], [0, 0, 3]],
        )
    ]
    assert views[1]['frames'][0]['ball'] is None and views[1]['frames'][0]['line'] is None
    assert views[2]['frames'][0]['ball'] == [10.5, 20.25, 4]


def test_views_never_step_back_to_an_older_picture():
    late, early = observation('a', 0, 0.00, 0.09), observation('b', 0, 0.03, 0.05)
    frames = camera_views(
        dict(
            continuous_peers={'1': dict(cameras=CAMERAS, observations=[early, late])},
            samples=SAMPLES,
        )
    )[0]['frames']
    assert [(f['id'], f['from_s']) for f in frames] == [('a', 0.09), ('b', 0.09)]


def test_recordings_without_cameras_have_no_views():
    assert camera_views({}) == []


def test_film_keeps_the_picture_the_detector_saw():
    image = np.full((480, 640, 3), 30, np.uint8)
    y, x = np.ogrid[:480, :640]
    image[(x - 400) ** 2 + (y - 120) ** 2 <= 36] = (255, 120, 20)
    film = CameraFilm()
    film.keep('1:0:0', image)
    kept = np.asarray(Image.open(io.BytesIO(film.pictures[('camera', '1:0:0')])))
    assert kept.shape == image.shape
    assert np.abs(kept.astype(int) - image).mean() < 1
    seen, found = observe_ball(image, 0.0), observe_ball(kept, 0.0)
    np.testing.assert_allclose(found.center, seen.center, atol=0.5)


def test_sight_line_keeps_the_measured_direction_and_ends_beside_the_ball():
    position, ball = np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.1, 0.5])
    forward = np.array([0.8, 0.0, -0.6])
    right = np.array([0.0, -1.0, 0.0])
    rotation = np.column_stack([right, np.cross(forward, right), forward])
    calibration = CameraCalibration(640, 480, 433, 433, 319.5, 239.5, Observer(position, rotation))
    local = rotation.T @ (ball - position)
    center = 433 * local[:2] / local[2] + [319.5, 239.5]
    y, x = np.ogrid[:480, :640]
    image = np.zeros((480, 640, 3), np.uint8)
    image[(x - center[0]) ** 2 + (y - center[1]) ** 2 <= 64] = (255, 120, 20)
    row = frame_to_bearing(image, 0.0, calibration).row
    camera = dict(position=position, rotation_to_world=rotation)
    start, end = np.array(sight_line(camera, row, ball))
    assert np.allclose(start, position)
    assert np.linalg.norm(end - ball) < 0.002
    # A wrong measurement stays visibly wrong: the ball sets the length, not the direction.
    _, elsewhere = np.array(sight_line(camera, row, ball + [0, 0.3, 0]))
    assert np.linalg.norm(np.cross(elsewhere - start, end - start)) < 1e-3
    assert np.linalg.norm(elsewhere - ball - [0, 0.3, 0]) > 0.2
