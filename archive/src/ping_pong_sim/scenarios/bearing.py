"""Deterministic initial states for bearing experiments and viewers."""

from __future__ import annotations
import numpy as np
from ping_pong_sim.physics.forward_flight import BallState


def launch(seed, case):
    rng = np.random.default_rng(np.random.SeedSequence([seed, case, 0]))
    return BallState(
        np.array([-1.0, rng.uniform(-0.4, 0.4), rng.uniform(0.25, 0.8)]),
        np.array([rng.uniform(4.0, 10.0), rng.uniform(-1.5, 1.5), rng.uniform(0.5, 3.0)]),
        rng.uniform(-150.0, 150.0, 3),
    )
