"""Camera views show the controllers' own pictures and detections, nothing else."""

import io

import numpy as np
from PIL import Image

from ping_pong_sim.demos.camera_views import CameraFilm, camera_views
from ping_pong_sim.perception.ball_observation import observe_ball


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
        observation=dict(detection=detection),
    )


def test_each_camera_gets_its_own_frames_and_misses_stay_unmarked():
    peers = {
        '1': dict(
            observations=[
                observation('1:1:0', 1, 0.01, 0.03, center=None),
                observation('1:0:0', 0, 0.00, 0.02),
            ]
        ),
        '-1': dict(observations=[observation('-1:0:0', 0, 0.00, 0.02, center=(10.5, 20.25))]),
    }
    views = camera_views(dict(continuous_peers=peers))
    assert [view['label'] for view in views] == [
        'Controller +X · camera 1',
        'Controller +X · camera 2',
        'Controller −X · camera 1',
    ]
    assert views[0]['frames'] == [dict(id='1:0:0', capture_s=0.0, from_s=0.02, ball=[320, 240, 4])]
    assert views[1]['frames'][0]['ball'] is None
    assert views[2]['frames'][0]['ball'] == [10.5, 20.25, 4]


def test_views_never_step_back_to_an_older_picture():
    late, early = observation('a', 0, 0.00, 0.09), observation('b', 0, 0.03, 0.05)
    frames = camera_views(dict(continuous_peers={'1': dict(observations=[early, late])}))[0][
        'frames'
    ]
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
