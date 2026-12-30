"""Controller-owned table bounce identified from its own camera flight fits.

The rigid `TableBounceModel` assumes slip is removed up to the friction limit and
so forecasts too little forward speed after a bounce. This applies the existing
partial-slip law with a frozen, offline identification. It is never refitted to
the current shot, and it does not change the simulated world.
"""

from dataclasses import dataclass
from functools import lru_cache
from importlib.resources import files
import json
import numpy as np
from ping_pong_sim.physics.calibrated_contact import (
    CalibratedContactLaw,
    predict_calibrated_contact,
)
from ping_pong_sim.physics.surface_contact import SurfaceContact

TABLE = SurfaceContact(normal=(0.0, 0.0, 1.0))


@dataclass(frozen=True)
class CalibratedTableBounce:
    """Drop-in `bounce_model` for `simulate_flight`."""

    law: CalibratedContactLaw

    def rebound(self, velocity, spin):
        contact = predict_calibrated_contact(velocity, spin, TABLE, self.law)
        if contact.regime == 'no_impact':
            raise ValueError('Table rebound requires downward velocity (v_z < 0)')
        info = dict(
            restitution=self.law.restitution,
            friction=self.law.friction,
            slip_removal=self.law.slip_removal,
            normal_speed_m_s=float(-np.asarray(velocity, dtype=float)[2]),
            slip_speed_m_s=float(np.linalg.norm(contact.slip_before)),
            sticking=contact.regime == 'sticking',
        )
        return contact.velocity, contact.spin, info


MODELS = dict(mujoco='calibrated-table-bounce.json', gazebo='gazebo-table.json')


@lru_cache(maxsize=None)
def frozen_table_bounce(surfaces='mujoco'):
    """The bounce identified beforehand for the table in use."""
    path = files('ping_pong_sim').joinpath('data/models', MODELS[surfaces])
    return CalibratedTableBounce(CalibratedContactLaw(**json.loads(path.read_text())['law']))
