"""RGB-only, single-camera orange-ball observations; no depth or world access.

A deliberately limited color/shape baseline, not a general object recognizer.
Ambiguous compact orange objects are rejected, not silently averaged.
"""

from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage


@dataclass(frozen=True)
class BallObservation:
    capture_time: float
    status: str
    center: tuple[float, float] | None
    radius_px: float | None
    candidate_count: int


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
    mask = (r > 100) & (g > 30) & (r > 1.4 * g) & (g > 1.4 * b)
    labels, _ = ndimage.label(mask, structure=np.ones((3, 3)))
    candidates = []
    for label, region in enumerate(ndimage.find_objects(labels), start=1):
        if region is None:
            continue
        ys, xs = np.nonzero(labels[region] == label)
        area = len(xs)
        height, width = (s.stop - s.start for s in region)
        # Reject isolated noise and elongated/sparse orange clutter. Bounds
        # describe this baseline's domain, not a universal ball-size prior.
        if area < 4 or max(width, height) / min(width, height) > 1.8:
            continue
        if area / (width * height) < 0.45:
            continue
        # Partial frame-edge blobs have biased centers/radii: abstain.
        if (
            region[0].start == 0
            or region[1].start == 0
            or region[0].stop == image.shape[0]
            or region[1].stop == image.shape[1]
        ):
            continue
        candidates.append(
            (
                (float(xs.mean() + region[1].start), float(ys.mean() + region[0].start)),
                math.sqrt(area / math.pi),
            )
        )
    count = len(candidates)
    if count != 1:
        return BallObservation(
            float(capture_time), 'missing' if count == 0 else 'ambiguous', None, None, count
        )
    center, radius = candidates[0]
    return BallObservation(float(capture_time), 'detected', center, radius, count)
