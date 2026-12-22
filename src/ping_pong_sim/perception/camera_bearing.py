"""RGB-only camera boundary. OpenCV optical axes: right, down, forward.

No MuJoCo, depth, world state or truth projection is available to this module.
Calibration is supplied, not estimated. Brown-Conrady distortion order k1,k2,p1,p2,k3.
"""

from dataclasses import dataclass
import math
import numpy as np
from scipy.optimize import root
from ping_pong_sim.perception.ball_observation import BallObservation, observe_ball
from ping_pong_sim.estimation.multiview_bearing import Observer


@dataclass(frozen=True)
class CameraCalibration:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    observer: Observer
    distortion: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)

    def __post_init__(self):
        if any(
            isinstance(v, bool) or not isinstance(v, (int, np.integer)) or v < 1
            for v in (self.width, self.height)
        ):
            raise ValueError('positive integer image dimensions required')
        if (
            not np.isfinite([self.fx, self.fy, self.cx, self.cy]).all()
            or min(self.fx, self.fy) <= 0
        ):
            raise ValueError('finite calibration with positive focal lengths required')
        if not isinstance(self.observer, Observer):
            raise TypeError('Observer required in optical axes right/down/forward')
        d = np.array(self.distortion, dtype=float)
        if d.shape != (5,) or not np.isfinite(d).all():
            raise ValueError('five finite distortion coefficients required')
        object.__setattr__(self, 'distortion', tuple(d))

    def distort(self, xy):
        x, y = np.asarray(xy, dtype=float)
        k1, k2, p1, p2, k3 = self.distortion
        r2 = x * x + y * y
        scale = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
        return np.array(
            [
                x * scale + 2 * p1 * x * y + p2 * (r2 + 2 * x * x),
                y * scale + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y,
            ]
        )

    def pixel_ray(self, center):
        uv = np.asarray(center, dtype=float)
        if (
            uv.shape != (2,)
            or not np.isfinite(uv).all()
            or not (0 <= uv[0] < self.width and 0 <= uv[1] < self.height)
        ):
            raise ValueError('finite in-frame pixel center required')
        distorted = (uv - [self.cx, self.cy]) / [self.fx, self.fy]
        if any(self.distortion):
            fit = root(lambda xy: self.distort(xy) - distorted, distorted)
            if (
                not fit.success
                or not np.isfinite(fit.x).all()
                or np.linalg.norm(self.distort(fit.x) - distorted) > 1e-9
            ):
                raise ValueError('distortion inversion failed')
            xy = fit.x
        else:
            xy = distorted
        ray = np.r_[xy, 1.0]
        return ray / np.linalg.norm(ray)


@dataclass(frozen=True)
class BearingObservation:
    detection: BallObservation
    theta: float | None
    phi: float | None

    @property
    def row(self):
        if self.theta is None:
            return None
        return (self.theta, self.phi, self.detection.capture_time)


def frame_to_bearing(image, capture_time, calibration):
    """Capture time is in the camera clock, never processing completion time.

    Rejected frames produce no ray; no tracking, interpolation or fabricated data.
    Detector output is geometric evidence, not a calibrated probability.
    """
    if not isinstance(calibration, CameraCalibration):
        raise TypeError('CameraCalibration required')
    if not isinstance(image, np.ndarray) or image.shape != (
        calibration.height,
        calibration.width,
        3,
    ):
        raise ValueError('frame dimensions must match calibration')
    detection = observe_ball(image, capture_time)
    if detection.status != 'detected':
        return BearingObservation(detection, None, None)
    ray = calibration.pixel_ray(detection.center)
    return BearingObservation(
        detection, math.acos(float(np.clip(-ray[2], -1, 1))), math.atan2(ray[1], ray[0])
    )


def solver_stream(observations):
    """Filter abstentions without pairing frames; enforce acquisition order.

    May return fewer than two rows: caller must not fit until solver has enough.
    Clock offset is applied by Observer inside the solver, not here.
    """
    observations = list(observations)
    times = np.array([o.detection.capture_time for o in observations])
    if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise ValueError('strictly increasing finite capture timestamps required')
    return np.array([o.row for o in observations if o.row is not None], dtype=float).reshape(-1, 3)
