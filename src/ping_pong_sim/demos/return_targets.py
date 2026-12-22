"""Reproducible requested targets, independent of observations and world outcomes."""

import numpy as np
from ..timing_return import ReturnTarget
from ..ball_physics import RADIUS
from ..world_profile import WORLD_PROFILE

TARGET_GALLERY_VERSION = 'v2_tabletop'


def scenario_target(seed, case, receiving_side=1):
    """Opponent tabletop aims; target coordinates describe the ball centre.

    The ball bottom touches the canonical tabletop at this height. The existing
    X/Y ranges leave at least 160 mm to the outer edges; no outcome filtering.
    """
    rng = np.random.default_rng([seed, case // 2, 7101])
    side = receiving_side
    return ReturnTarget(
        x=float(-side * rng.uniform(0.45, 1.2)),
        y=float(side * rng.uniform(-0.6, 0.6)),
        z=WORLD_PROFILE.table_surface_z_m + RADIUS,
        duration_s=float(rng.uniform(0.32, 0.5)),
    )


def query_target(query, seed, case, config):
    # Existing explicit-coordinate API calls retain their fixed-target meaning.
    explicit = any('target_' + key in query for key in ReturnTarget.__dataclass_fields__)
    mode = query.get('target_mode', ['fixed' if explicit else 'varied'])[0]
    if mode not in ('varied', 'fixed'):
        raise ValueError('target_mode must be varied or fixed')
    if mode == 'varied':
        return mode, scenario_target(seed, case, config.receiving_side)
    return mode, ReturnTarget(
        **{
            key: float(query['target_' + key][0])
            for key in ReturnTarget.__dataclass_fields__
            if 'target_' + key in query
        }
    )
