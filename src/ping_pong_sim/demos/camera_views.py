"""What each robot's cameras saw, and where its own detector found the ball.

Display only. The pictures are compressed copies of the images handed to the controllers,
and the marks and directions come from their recorded detections. The simulated ball only
sets how long each direction is drawn.
"""

import io

import numpy as np
from PIL import Image

from ping_pong_sim.estimation.bearing_aero import directions


def jpeg(image):
    buffer = io.BytesIO()
    Image.fromarray(image).save(buffer, format='JPEG', quality=90)
    return buffer.getvalue()


class CameraFilm:
    """Keeps one compressed copy of every captured image, by capture id."""

    def __init__(self):
        self.pictures = {}

    def keep(self, capture_id, image):
        self.pictures[('camera', capture_id)] = jpeg(image)


def sight_line(camera, row, ball):
    """The measured direction as a line from the camera, ending beside the ball.

    The direction is the robot's own measurement. One camera cannot tell how far away the
    ball is, so only the drawn length comes from the simulated ball, to keep the view clear.
    """
    start = np.asarray(camera['position'], float)
    local = np.ravel(directions([row[0]], [row[1]]))
    direction = np.asarray(camera['rotation_to_world'], float) @ local
    length = max(0.0, (np.asarray(ball, float) - start) @ direction)
    return np.round([start, start + length * direction], 4).tolist()


def camera_views(batch):
    """Each camera's processed images in capture order, with the detector's answer for each.

    `from_s` is when detection finished, so a picture appears once the robot knows its
    result. A slower earlier detection never makes a view step back to an older picture.
    `line` is the direction measured from the picture.
    """
    views = []
    sample_times = [sample['time_s'] for sample in batch.get('samples', [])]
    positions = np.array([sample['position'] for sample in batch.get('samples', [])], float)

    def ball_at(time_s):
        return [np.interp(time_s, sample_times, axis) for axis in positions.T]

    for side in (1, -1):
        peer = batch.get('continuous_peers', {}).get(str(side), {})
        by_camera = {}
        for observation in peer.get('observations', []):
            by_camera.setdefault(observation['camera'], []).append(observation)
        for camera, observations in sorted(by_camera.items()):
            frames, shown_from = [], 0.0
            for observation in sorted(observations, key=lambda o: o['capture_s']):
                found = observation['observation']
                detection = found['detection']
                shown_from = max(shown_from, observation['available_s'])
                frames.append(
                    dict(
                        id=observation['id'],
                        capture_s=observation['capture_s'],
                        from_s=shown_from,
                        ball=None
                        if detection['center'] is None
                        else [*detection['center'], detection['radius_px']],
                        line=None
                        if found['row'] is None
                        else sight_line(
                            peer['cameras'][camera], found['row'], ball_at(observation['capture_s'])
                        ),
                    )
                )
            label = f'Controller {"+X" if side == 1 else "−X"} · camera {camera + 1}'
            views.append(dict(side=side, camera=camera, label=label, frames=frames))
    return views
