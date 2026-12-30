"""Reproducible incoming states and requested targets for paired interception."""

import itertools
import numpy as np
from ping_pong_sim.physics.forward_flight import BallState, predict_states


def scenario(i):
    cell, sb, wb, ob, rep = list(
        itertools.product(range(9), range(3), range(3), range(2), range(2))
    )[i]
    rng = np.random.default_rng(202612010000 + i)
    speed = rng.uniform(*[(3, 6), (6, 10), (10, 15)][sb])
    direction = np.array([1.0, rng.uniform(-0.22, 0.22), rng.uniform(-0.12, 0.12)])
    direction /= np.linalg.norm(direction)
    v = speed * direction

    def spin():
        axis = np.array([[0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]][rng.integers(4)], float)
        if rep:
            axis = rng.normal(size=3)
            axis /= np.linalg.norm(axis)
        return axis * rng.uniform(*[(0, 20), (20, 60), (60, 100)][wb]) * 2 * np.pi

    initial = BallState(
        [0.75 - v[0] * 0.05, rng.uniform(-0.45, 0.45), rng.uniform(1.05, 1.3)], v, spin()
    )
    intercept = predict_states(initial, [0.05])[0]
    x = -1.32 + (cell // 3 + rng.random()) * (1.27 / 3)
    y = -0.7125 + (cell % 3 + rng.random()) * (1.425 / 3)
    pos = np.array([x, y, 0.78])
    # Aim mostly toward requested location, with independently perturbed direction.
    dv = pos - intercept.position
    horizontal = np.array([dv[0], dv[1], 0.0])
    horizontal /= np.linalg.norm(horizontal)
    angle = rng.uniform(-0.12, 0.12)
    c, s = np.cos(angle), np.sin(angle)
    horizontal[:2] = [c * horizontal[0] - s * horizontal[1], s * horizontal[0] + c * horizontal[1]]
    descent = rng.uniform(0.12, 0.5)
    direction = horizontal * np.sqrt(1 - descent**2)
    direction[2] = -descent
    requested_speed = rng.uniform(*[(3, 7), (7, 12)][ob])
    target = BallState(pos, direction * requested_speed, spin())
    duration = float(
        np.clip(np.linalg.norm(dv[:2]) / (requested_speed * np.sqrt(1 - descent**2)), 0.08, 0.85)
    )
    return (initial, target, duration), dict(
        trial=i,
        seed=202612010000 + i,
        cell=cell,
        incoming_speed_bin=sb,
        spin_bin=wb,
        requested_speed_bin=ob,
        rep=rep,
        incoming_speed=speed,
        requested_speed=requested_speed,
    )
