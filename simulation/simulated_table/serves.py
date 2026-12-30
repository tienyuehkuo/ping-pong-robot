"""The serves of a pretend human, along the path that the rules ask for.

The ball starts behind the end of the table, bounces on the server's half, crosses the net and
bounces on the robot's half. Each serve is one of a few kinds, varied at random, but the same in
every run. Nobody is seen throwing or hitting the ball.
"""

import numpy as np

SEED = 701
# From the corner beside the other robot, whose arm and racket are in the way elsewhere.
START_M = np.array([1.52, 0.5, 0.27])
# Speed toward the robot, downward and to its right, and spin, in metres, seconds and radians.
KINDS = {
    'down the line': (6.0, 3.1, 0.0, (0, 0, 0)),
    'to the middle': (6.0, 3.1, 0.7, (0, 0, 0)),
    'crosscourt': (6.0, 3.1, 1.6, (0, 0, 0)),
    'fast with topspin': (6.2, 2.6, 0.7, (0, -60, 0)),
    'with backspin': (6.0, 3.1, 0.6, (0, 60, 0)),
    'with sidespin': (6.1, 3.1, 0.2, (0, 0, 60)),
}


def serve(number):
    """Where serve `number` starts, and its velocity and spin. It flies toward negative x."""
    kind = number % len(KINDS)
    forward, downward, sideways, spin = list(KINDS.values())[kind]
    # The variations are drawn once and never chosen to suit the robot.
    draw = np.random.default_rng([SEED + number // len(KINDS), kind, 920]).uniform
    position = START_M + [draw(-0.07, 0.07), draw(-0.1, 0.1), draw(-0.03, 0.03)]
    velocity = np.array(
        [
            -forward * draw(0.96, 1.04),
            -(sideways + draw(-0.1, 0.1)),
            -(downward + draw(-0.15, 0.15)),
        ]
    )
    varied_spin = np.array(spin, dtype=float) * draw(0.7, 1.3) + draw(-10.0, 10.0, 3)
    return position, velocity, varied_spin
