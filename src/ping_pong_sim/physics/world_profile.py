"""Shared numerical world contract and independent contact experiment.

Provisional simulation profile, not measured material calibration. Experiments
are evaluation instrumentation, never controller input.
"""

from dataclasses import asdict, dataclass
import math
import numpy as np
from ping_pong_sim.physics.ball_physics import CONTACT_SOLREF, CONTACT_SOLIMP, TIMESTEP


@dataclass(frozen=True)
class WorldProfile:
    id: str = 'table-world-v1'
    solref: str = CONTACT_SOLREF
    solimp: str = CONTACT_SOLIMP
    friction: str = '.3 .3 .005 .0001 .0001'
    timestep_s: float = TIMESTEP
    table_length_m: float = 2.74
    table_width_m: float = 1.525
    table_surface_z_m: float = 0.0
    net_height_m: float = 0.1525

    @property
    def reference_restitution(self):
        stiffness, damping = -np.fromstring(self.solref, sep=' ')
        zeta = damping / (2 * math.sqrt(stiffness))
        return math.exp(-math.pi * zeta / math.sqrt(1 - zeta * zeta))

    def metadata(self):
        return dict(
            asdict(self),
            reference_restitution=self.reference_restitution,
            validation='Provisional numerical contact; not experimentally calibrated',
            frame='SI, table surface z=0; +z up',
            contact_model='MuJoCo compliant contact, not analytical impact',
        )

    def table_pair(self, ball='ball', table='table'):
        return (
            f'<pair name="ball_table" geom1="{ball}" geom2="{table}" condim="3" '
            f'friction="{self.friction}" solref="{self.solref}" solimp="{self.solimp}"/>'
        )


WORLD_PROFILE = WorldProfile()
