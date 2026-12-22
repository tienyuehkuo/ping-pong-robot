"""Reproduction of published empirical flight fits, separate from guessed baseline."""

from dataclasses import dataclass
from functools import lru_cache
from importlib.resources import files
import json
import math
import numpy as np
from ping_pong_sim.physics.ball_physics import RADIUS, INERTIA


@lru_cache(maxsize=1)
def source_profile():
    return json.loads(files('ping_pong_sim.data').joinpath('reference/conti2026.json').read_text())


class UnsupportedRegime(ValueError):
    pass


def _linear(x, xs, ys, extrapolate=False):
    if extrapolate and x > xs[-1]:
        return float(ys[-1] + (x - xs[-1]) * (ys[-1] - ys[-2]) / (xs[-1] - xs[-2]))
    return float(np.interp(x, xs, ys))


@dataclass(frozen=True)
class PublishedAerodynamics:
    profile: str = 'conti2026v2'
    boundary_policy: str = 'strict'
    air_density: float = 1.225
    drag_scale: float = 1.0
    magnus_scale: float = 1.0
    spin_decay_per_second: float = 0.0

    def __post_init__(self):
        if self.profile != 'conti2026v2' or self.boundary_policy not in ['strict', 'published']:
            raise ValueError('Unsupported profile or boundary policy')
        if not all(
            math.isfinite(v) and v >= 0
            for v in [
                self.air_density,
                self.drag_scale,
                self.magnus_scale,
                self.spin_decay_per_second,
            ]
        ):
            raise ValueError('Expected finite nonnegative model parameters')

    def coefficients(self, speed, spin):
        if not np.isfinite([speed, spin]).all() or speed < 0 or spin < 0:
            raise ValueError('Speed and spin magnitude must be finite and nonnegative')
        flags = []
        if speed < 1e-12:
            return {
                'cd': 0.55 * self.drag_scale,
                'cm': 0.0,
                'spin_ratio': None,
                'flags': ['zero_speed_force_limit'],
            }
        sp = RADIUS * spin / speed
        if spin > 1000 or sp > 2 or speed > 30:
            raise UnsupportedRegime(
                f'Outside declared support: speed={speed:g}, spin={spin:g}, Sp={sp:g}'
            )
        if self.boundary_policy == 'strict' and not 2.5 <= speed <= 17:
            raise UnsupportedRegime('Strict combined coefficient range is 2.5–17 m/s')
        if speed < 2.5:
            flags.append('drag_low_speed_endpoint')
        if speed > 17.5:
            flags.append('drag_high_speed_extrapolation')
        if not 2 <= speed <= 17:
            flags.append('magnus_speed_endpoint')
        d = source_profile()
        drag_values = [_linear(sp, row['spin_ratio'], row['cd']) for row in d['drag']]
        cd = _linear(speed, [row['speed'] for row in d['drag']], drag_values, extrapolate=True)
        cms = []
        for row in d['magnus']:
            value = (
                row['m1'] * spin + row['s']
                if spin <= row['omega_b']
                else row['a'] * spin**2 + row['b'] * spin + row['c']
            )
            cms.append(max(0.0, value))
        cm = _linear(speed, [row['speed'] for row in d['magnus']], cms)
        return {
            'cd': cd * self.drag_scale,
            'cm': cm * self.magnus_scale,
            'spin_ratio': sp,
            'flags': flags,
        }

    def wrench_with_info(self, velocity, spin):
        v, w = np.asarray(velocity, dtype=float), np.asarray(spin, dtype=float)
        if v.shape != (3,) or w.shape != (3,) or not np.isfinite([v, w]).all():
            raise ValueError('Expected finite world-frame 3-vectors')
        info = self.coefficients(float(np.linalg.norm(v)), float(np.linalg.norm(w)))
        force = -0.5 * self.air_density * np.pi * RADIUS**2 * info['cd'] * np.linalg.norm(
            v
        ) * v + self.air_density * (4 / 3) * np.pi * RADIUS**3 * info['cm'] * np.cross(w, v)
        torque = -INERTIA * self.spin_decay_per_second * w
        return force, torque, info

    def wrench(self, velocity, spin):
        force, torque, _ = self.wrench_with_info(velocity, spin)
        return force, torque

    def metadata(self):
        return {
            'source': source_profile()['source'],
            'boundary_policy': self.boundary_policy,
            'magnus_convention': 'F_M = rho*(4/3)*pi*r^3*C_M*(omega cross v)',
            'spin_decay_is_empirically_calibrated': False,
            'validation_scope': 'Model object alone does not establish validation; see dataset-specific empirical report',
        }
