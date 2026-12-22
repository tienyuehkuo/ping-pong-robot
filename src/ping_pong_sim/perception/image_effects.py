"""Seeded image degradation; never follows privileged target position."""

import numpy as np
from PIL import Image, ImageFilter

MODES = ('clean', 'noise', 'blur', 'occlusion', 'distractor', 'blank', 'distractor_only')


def degrade(image, mode, rng):
    if mode == 'noise':
        return np.clip(image.astype(float) + rng.normal(0, 8, image.shape), 0, 255).astype(np.uint8)
    if mode == 'blur':
        return np.asarray(Image.fromarray(image).filter(ImageFilter.GaussianBlur(2))).copy()
    im = image.copy()
    if mode in ('blank', 'distractor_only'):
        im[:] = 0
    if mode in ('distractor', 'distractor_only'):
        im[30:39, 30:39] = [255, 120, 10]
    elif mode == 'occlusion':
        # Fixed screen-space occluder; never follows privileged target position.
        h, w = im.shape[:2]
        im[:, w // 2 - 50 : w // 2 + 50] = [60, 60, 60]
    return im
