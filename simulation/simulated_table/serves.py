"""The serves. Each is one of a few kinds, varied at random, but the same in every run."""

import numpy as np

SEED = 701
# Height, speed toward the robot, speed upward, place and speed across the table, and spin, in
# metres, seconds and radians.
KINDS = {
    'standard drive': (0.45, 3.3, 1.6, 0.0, 0.0, (0, 25, 0)),
    'fast low drive': (0.30, 5.0, 1.35, 0.0, 0.0, (0, 40, 0)),
    'high arc': (0.65, 3.2, 1.8, 0.0, 0.0, (0, -20, 0)),
    'wide to one corner': (0.45, 3.6, 1.6, -0.50, 1.5, (0, 20, 0)),
    'wide to the other corner': (0.45, 3.6, 1.6, 0.50, -1.5, (0, 20, 0)),
    'high descending': (1.15, 3.8, -0.45, -0.25, 0.2, (0, -15, 0)),
}


def serve(number):
    """Where serve `number` starts, and its velocity and spin. It flies toward negative x."""
    kind = number % len(KINDS)
    height, speed, upward, across, sideways, spin = list(KINDS.values())[kind]
    # The variations are drawn once and never chosen to suit the robot.
    draw = np.random.default_rng([SEED + number // len(KINDS), kind, 920]).uniform
    position = np.array(
        [draw(1.0, 1.16), -(across + draw(-0.08, 0.08)), height + draw(-0.035, 0.035)]
    )
    velocity = np.array(
        [
            -speed * draw(0.93, 1.07),
            -(sideways + draw(-0.16, 0.16)),
            upward + draw(-0.12, 0.12),
        ]
    )
    varied_spin = np.array(spin, dtype=float) * draw(0.7, 1.3) + draw(-10.0, 10.0, 3)
    return position, velocity, np.array([-1, -1, 1]) * varied_spin
