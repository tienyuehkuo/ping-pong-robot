"""Explicit provisional ball model. Coefficients are assumptions, not fitted data."""
from dataclasses import asdict, dataclass
import math
import numpy as np

RADIUS = .02
MASS = .0027
INERTIA = 2/3 * MASS * RADIUS**2  # Uniform thin shell, not a solid sphere.
CONTACT_SOLREF = '-100000000 -1000'  # Direct acceleration-format stiffness/damping.
CONTACT_SOLIMP = '.999 .999 .001 .5 2'
TIMESTEP = .000015625
# Shared provisional MuJoCo numerical contact model (not experimentally validated).
CONTACT_PROFILE = {'id': 'mujoco-direct-acceleration-v1', 'solref': CONTACT_SOLREF,
                   'solimp': CONTACT_SOLIMP, 'friction': '.3 .3 .005 .0001 .0001',
                   'timestep_s': TIMESTEP}


@dataclass(frozen=True)
class Aerodynamics:
    air_density: float = 1.225
    drag_coefficient: float = .47
    lift_slope: float = .6
    max_lift_coefficient: float = .6
    spin_decay_per_second: float = .1

    def __post_init__(self):
        if not all(math.isfinite(v) and v >= 0 for v in asdict(self).values()):
            raise ValueError('Aerodynamic parameters must be finite and nonnegative')

    def wrench(self, velocity, spin):
        """World-frame force/torque. Spin in rad/s; still air, no double counting."""
        v = np.asarray(velocity, dtype=float)
        omega = np.asarray(spin, dtype=float)
        if v.shape != (3,) or omega.shape != (3,) or not np.isfinite([v, omega]).all():
            raise ValueError('Expected finite 3D velocity and spin')
        speed = np.linalg.norm(v)
        factor = .5 * self.air_density * np.pi * RADIUS**2
        drag = -factor * self.drag_coefficient * speed * v
        cross = np.cross(omega, v)
        cross_norm = np.linalg.norm(cross)
        lift = np.zeros(3)
        if speed > 1e-12 and cross_norm > 1e-12:
            # Use transverse spin: axial spin cannot create this model's Magnus lift.
            spin_ratio = RADIUS * cross_norm / speed**2
            cl = min(self.max_lift_coefficient, self.lift_slope*spin_ratio)
            lift = factor * cl * speed**2 * cross / cross_norm
        torque = -INERTIA * self.spin_decay_per_second * omega
        return drag+lift, torque
