"""Deterministic requested targets, independent of observations and execution outcomes."""

import numpy as np
from ping_pong_sim.planning.return_planning import ReturnTarget
from ping_pong_sim.physics.ball_physics import RADIUS
from ping_pong_sim.physics.world_profile import WORLD_PROFILE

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
