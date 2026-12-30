"""RGB-only, single-camera orange-ball observations; no depth or world access.

A deliberately limited color/shape baseline, not a general object recognizer.
Ambiguous compact orange objects are rejected, not silently averaged.

A yellow robot arm shares most of the ball's color range, so a ball must also be
clearly orange. The dividing hue is a calibration for this ball and arm under white
light: green is about 0.4 of red on the ball and 0.6 on the arm.
"""

from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage

ORANGE_MAX_GREEN = 0.52
# A lit ball has a pale highlight, so only part of it needs to be clearly orange.
MIN_ORANGE_SHARE = 1 / 3


@dataclass(frozen=True)
class BallObservation:
    capture_time: float
    status: str
    center: tuple[float, float] | None
    radius_px: float | None
    candidate_count: int


def _compact_blobs(mask):
    """Yield each connected region's slices and pixels, and whether it could be a ball."""
    labels, _ = ndimage.label(mask, structure=np.ones((3, 3)))
    for label, region in enumerate(ndimage.find_objects(labels), start=1):
        pixels = labels[region] == label
        area = np.count_nonzero(pixels)
        height, width = pixels.shape
        # Reject isolated noise and elongated/sparse orange clutter. Bounds
        # describe this baseline's domain, not a universal ball-size prior.
        compact = (
            area >= 4
            and max(width, height) / min(width, height) <= 1.8
            and area / (width * height) >= 0.45
        )
        # Partial frame-edge blobs have biased centers/radii: abstain.
        clipped = any(
            side.start == 0 or side.stop == size for side, size in zip(region, mask.shape)
        )
        yield region, pixels, compact and not clipped


def _center_and_radius(region, pixels):
    ys, xs = np.nonzero(pixels)
    center = (float(xs.mean() + region[1].start), float(ys.mean() + region[0].start))
    return center, math.sqrt(len(xs) / math.pi)


def _ball_candidates(warm, orange):
    """Compact warm-colored blobs that are orange enough, or orange parts of larger ones.

    Measuring the whole warm blob keeps the ball's highlight, and so its true center.
    Where the ball overlaps the arm in the picture, only its orange part can be told apart.
    """
    candidates = []
    unexplained = orange.copy()
    for region, pixels, ball_like in _compact_blobs(warm):
        if ball_like:
            orange_area = np.count_nonzero(orange[region] & pixels)
            if orange_area >= MIN_ORANGE_SHARE * np.count_nonzero(pixels):
                unexplained[region] &= ~pixels
                candidates.append(_center_and_radius(region, pixels))
    if unexplained.any():
        candidates.extend(
            _center_and_radius(region, pixels)
            for region, pixels, ball_like in _compact_blobs(unexplained)
            if ball_like
        )
    return candidates


def observe_ball(image: np.ndarray, capture_time: float) -> BallObservation:
    """Accept uint8 HxWx3 RGB and capture time (not processing completion).

    Centers use zero-based pixel coordinates. Radius is equivalent segmented
    area radius, NOT a depth measurement. No spatial/temporal world-state hint
    is accepted. Missing and ambiguous frames carry no invented measurement.
    """
    if not math.isfinite(capture_time) or capture_time < 0:
        raise ValueError('capture_time must be finite and nonnegative')
    if (
        not isinstance(image, np.ndarray)
        or image.dtype != np.uint8
        or image.ndim != 3
        or image.shape[2] != 3
        or min(image.shape[:2]) < 1
    ):
        raise ValueError('image must be a nonempty uint8 HxWx3 RGB array')
    r, g, b = image.astype(np.float32).transpose(2, 0, 1)
    warm = (r > 100) & (g > 30) & (r > 1.4 * g) & (g > 1.4 * b)
    candidates = _ball_candidates(warm, warm & (g < ORANGE_MAX_GREEN * r))
    count = len(candidates)
    if count != 1:
        return BallObservation(
            float(capture_time), 'missing' if count == 0 else 'ambiguous', None, None, count
        )
    center, radius = candidates[0]
    return BallObservation(float(capture_time), 'detected', center, radius, count)
