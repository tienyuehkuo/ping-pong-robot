"""What each robot's cameras saw, and where its own detector found the ball.

Display only. The pictures are compressed copies of the images handed to the controllers,
and the marks come from their recorded detections, never from the simulated ball.
"""

import io

from PIL import Image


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


def camera_views(batch):
    """Each camera's processed images in capture order, with the detector's answer for each.

    `from_s` is when detection finished, so a picture appears once the robot knows its
    result. A slower earlier detection never makes a view step back to an older picture.
    """
    views = []
    for side in (1, -1):
        peer = batch.get('continuous_peers', {}).get(str(side), {})
        by_camera = {}
        for observation in peer.get('observations', []):
            by_camera.setdefault(observation['camera'], []).append(observation)
        for camera, observations in sorted(by_camera.items()):
            frames, shown_from = [], 0.0
            for observation in sorted(observations, key=lambda o: o['capture_s']):
                detection = observation['observation']['detection']
                shown_from = max(shown_from, observation['available_s'])
                frames.append(
                    dict(
                        id=observation['id'],
                        capture_s=observation['capture_s'],
                        from_s=shown_from,
                        ball=None
                        if detection['center'] is None
                        else [*detection['center'], detection['radius_px']],
                    )
                )
            label = f'Controller {"+X" if side == 1 else "−X"} · camera {camera + 1}'
            views.append(dict(side=side, camera=camera, label=label, frames=frames))
    return views
