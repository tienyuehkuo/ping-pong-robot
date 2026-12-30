"""Forward sensitivities of the shared, discrete RK4 flight predictor.

Fixed observation times/step schedule; built-in Aerodynamics only. At the lift
cap we select the unsaturated branch. At zero transverse spin we use the smooth
unsaturated limit (rather than differentiate the numerical cross-norm guard).
"""

from __future__ import annotations

import math
import numpy as np

from ping_pong_sim.physics.ball_physics import Aerodynamics, MASS, INERTIA, RADIUS
from ping_pong_sim.physics.forward_flight import GRAVITY, _rk4_step


def _rhs_jvp(state, sensitivity, aero):
    """RHS Jacobian times tangent columns; scalar coefficients avoid tiny BLAS ops."""
    vx, vy, vz, wx, wy, wz = (float(x) for x in state[3:9])
    sp2 = vx * vx + vy * vy + vz * vz
    sp = math.sqrt(sp2)
    factor = 0.5 * aero.air_density * math.pi * RADIUS**2 / MASS
    drag = -factor * aero.drag_coefficient
    dk = drag * sp
    ds = drag / sp if sp > 0 else 0.0
    cx, cy, cz = wy * vz - wz * vy, wz * vx - wx * vz, wx * vy - wy * vx
    cn2 = cx * cx + cy * cy + cz * cz
    cn = math.sqrt(cn2)
    lk = 0.0
    gx = gy = gz = hx = hy = hz = 0.0
    if sp > 1e-12 and aero.lift_slope > 0 and aero.max_lift_coefficient > 0:
        if aero.lift_slope * RADIUS * cn <= aero.max_lift_coefficient * sp2:
            # Smooth unsaturated limit also at zero/axial spin.
            lk = factor * aero.lift_slope * RADIUS
        elif cn > 1e-12:
            lk = factor * aero.max_lift_coefficient * sp2 / cn
            gx = lk * (2 * vx / sp2 - (cy * wz - cz * wy) / cn2)
            gy = lk * (2 * vy / sp2 - (-cx * wz + cz * wx) / cn2)
            gz = lk * (2 * vz / sp2 - (cx * wy - cy * wx) / cn2)
            hx = -lk * (-cy * vz + cz * vy) / cn2
            hy = -lk * (cx * vz - cz * vx) / cn2
            hz = -lk * (-cx * vy + cy * vx) / cn2
    A = np.array(
        [
            [
                dk + ds * vx * vx + cx * gx,
                ds * vx * vy - lk * wz + cx * gy,
                ds * vx * vz + lk * wy + cx * gz,
                cx * hx,
                lk * vz + cx * hy,
                -lk * vy + cx * hz,
            ],
            [
                ds * vy * vx + lk * wz + cy * gx,
                dk + ds * vy * vy + cy * gy,
                ds * vy * vz - lk * wx + cy * gz,
                -lk * vz + cy * hx,
                cy * hy,
                lk * vx + cy * hz,
            ],
            [
                ds * vz * vx - lk * wy + cz * gx,
                ds * vz * vy + lk * wx + cz * gy,
                dk + ds * vz * vz + cz * gz,
                lk * vy + cz * hx,
                -lk * vx + cz * hy,
                cz * hz,
            ],
        ]
    )
    out = np.empty_like(sensitivity)
    out[:3] = sensitivity[3:6]
    out[3:6] = A @ sensitivity[3:9]
    out[6:9] = -aero.spin_decay_per_second * sensitivity[6:9]
    return out


def predict_position_sensitivities(initial, times, *, aerodynamics=Aerodynamics(), dt=0.01):
    """Return (positions[N,3], dpositions/dinitial_state[N,3,9]).

    States and RK4 stages come from the existing forward kernel, not a surrogate.
    The sensitivity recurrence differentiates those same discrete RK4 steps.
    """
    if type(aerodynamics) is not Aerodynamics:
        raise TypeError('sensitivities require built-in Aerodynamics')
    ts = np.asarray(times, dtype=float)
    if (
        ts.ndim != 1
        or not np.isfinite(ts).all()
        or np.any(np.diff(ts) < 0)
        or (len(ts) and ts[0] < initial.time - 1e-12)
    ):
        raise ValueError('times must be finite, sorted, and >= initial.time')
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError('dt must be positive and finite')
    state, now = initial.to_vector(), initial.time
    sensitivity = np.eye(9)
    positions, jacobians = [], []
    factor = 0.5 * aerodynamics.air_density * math.pi * RADIUS**2
    for target in ts:
        while target - now > 1e-12:
            h = min(dt, target - now)
            tape = []
            state = _rk4_step(
                state, h, aerodynamics, np.asarray(GRAVITY), MASS, INERTIA, factor, record=tape
            )
            s, _, y2, y3, y4, *_ = tape[0]
            d1 = _rhs_jvp(s, sensitivity, aerodynamics)
            d2 = _rhs_jvp(y2, sensitivity + h / 2 * d1, aerodynamics)
            d3 = _rhs_jvp(y3, sensitivity + h / 2 * d2, aerodynamics)
            d4 = _rhs_jvp(y4, sensitivity + h * d3, aerodynamics)
            sensitivity = sensitivity + h / 6 * (d1 + 2 * d2 + 2 * d3 + d4)
            now += h
        positions.append(state[:3].copy())
        jacobians.append(sensitivity[:3].copy())
    return np.asarray(positions).reshape(-1, 3), np.asarray(jacobians).reshape(-1, 3, 9)
