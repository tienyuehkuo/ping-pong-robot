"""The force of the air on the ball. The numbers are assumptions, not measured on a real ball."""

import math

import numpy as np

RADIUS_M, MASS_KG = 0.02, 0.0027
INERTIA_KG_M2 = 2 / 3 * MASS_KG * RADIUS_M**2  # A thin shell, not a solid sphere.
AIR_DENSITY_KG_M3 = 1.225
DRAG = 0.47
LIFT_PER_SPIN_RATIO, MOST_LIFT = 0.6, 0.6
SPIN_LOSS_PER_S = 0.1


def wrench(velocity, spin):
    """Force and torque on a ball in still air, in the axes that velocity and spin have."""
    velocity, spin = np.asarray(velocity, dtype=float), np.asarray(spin, dtype=float)
    speed = np.linalg.norm(velocity)
    factor = 0.5 * AIR_DENSITY_KG_M3 * np.pi * RADIUS_M**2
    drag = -factor * DRAG * speed * velocity
    # Written out because np.cross is slow and this runs at every simulation step.
    (vx, vy, vz), (wx, wy, wz) = velocity.tolist(), spin.tolist()
    across = np.array([wy * vz - wz * vy, wz * vx - wx * vz, wx * vy - wy * vx])
    length = math.sqrt(across @ across)
    lift = np.zeros(3)
    if speed > 1e-12 and length > 1e-12:
        # Only spin across the flight bends it.
        spin_ratio = RADIUS_M * length / speed**2
        amount = min(MOST_LIFT, LIFT_PER_SPIN_RATIO * spin_ratio)
        lift = factor * amount * speed**2 * across / length
    return drag + lift, -INERTIA_KG_M2 * SPIN_LOSS_PER_S * spin
