"""Reproducible requested targets, independent of observations and world outcomes."""
import numpy as np
from ..timing_return import ReturnTarget


def scenario_target(seed, case, receiving_side=1):
    """Version-one target gallery; separate RNG leaves incoming shots unchanged."""
    rng = np.random.default_rng([seed, case//2, 7101])
    side = receiving_side
    return ReturnTarget(x=float(-side*rng.uniform(.45, 1.2)),
                        y=float(side*rng.uniform(-.6, .6)),
                        z=float(rng.uniform(.18, .55)),
                        duration_s=float(rng.uniform(.32, .5)))


def query_target(query, seed, case, config):
    # Existing explicit-coordinate API calls retain their fixed-target meaning.
    explicit = any("target_"+key in query for key in ReturnTarget.__dataclass_fields__)
    mode = query.get("target_mode", ["fixed" if explicit else "varied"])[0]
    if mode not in ("varied", "fixed"):
        raise ValueError("target_mode must be varied or fixed")
    if mode == "varied":
        return mode, scenario_target(seed, case, config.receiving_side)
    return mode, ReturnTarget(**{key:float(query["target_"+key][0])
        for key in ReturnTarget.__dataclass_fields__ if "target_"+key in query})
