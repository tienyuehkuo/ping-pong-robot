"""Causal return eligibility and prediction-only stroke motion."""

import numpy as np
from ping_pong_sim.physics.ball_physics import RADIUS


def eligible_return_updates(updates, cutoff, policy='aware'):
    """Respect camera segmentation holds only after their command becomes effective."""
    ready = [u for u in updates if u['effective_s'] <= cutoff]
    blocked = max(
        (u['effective_s'] for u in ready if u['result'].get('blocks_previous_plan')),
        default=-float('inf'),
    )
    return [
        u
        for u in ready
        if u['effective_s'] > blocked
        and u['result'].get('return_plan') is not None
        and u.get(policy + '_point') is not None
    ]


def stroke_state(plan, point, when, activation):
    """Prediction-only retracted placement with a C2 contact-time join.

    Initial placement remains unconstrained, but is offset 80 mm away from the
    solved face. Unknown world-state errors can still cause a miss or collision.
    """
    hit = plan['deadline_s']
    n = np.asarray(plan['normal'])
    u = np.asarray(plan['surface_velocity'])
    remaining = max(0.0, min(1.0, (hit - when) / (hit - activation)))
    anchor = np.asarray(point) - (RADIUS + 0.008) * n
    position = anchor + u * (when - hit) - 0.08 * remaining**3 * n
    velocity = u + (0.24 * remaining**2 / (hit - activation)) * n
    return position, velocity
