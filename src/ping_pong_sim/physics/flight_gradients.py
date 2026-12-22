"""Discrete reverse-mode derivatives of collision-free RK4 flight.

Supports only the built-in provisional Aerodynamics or gravity-only flight.
No world/ MuJoCo calls. Step sizes match predict_states: full dt steps followed
by one partial step. Duration derivatives are local to that step schedule (the
left derivative at an exact step boundary). Guard/cap derivatives follow the
active branch; angular loss has no unique derivative at exact antiparallelism.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
import numpy as np

from ping_pong_sim.physics.ball_physics import Aerodynamics, MASS, INERTIA, RADIUS
from ping_pong_sim.physics.forward_flight import BallState, GRAVITY, predict_states


def validate_backend(aerodynamics):
    if aerodynamics is not None and type(aerodynamics) is not Aerodynamics:
        raise ValueError('backprop supports only built-in Aerodynamics or None')


def _rhs_vjp(state, adjoint, aero):
    """Analytical RHS transpose product; scalar arithmetic avoids tiny BLAS ops."""
    pvx, pvy, pvz = (float(x) for x in adjoint[:3])
    if aero is None:
        return np.array([0.0, 0.0, 0.0, pvx, pvy, pvz, 0.0, 0.0, 0.0])
    vx, vy, vz, wx, wy, wz = (float(x) for x in state[3:9])
    qx, qy, qz = (float(x) for x in adjoint[3:6])
    speed2 = vx * vx + vy * vy + vz * vz
    speed = math.sqrt(speed2)
    factor = 0.5 * aero.air_density * math.pi * RADIUS**2 / MASS
    decay = aero.spin_decay_per_second
    bwx, bwy, bwz = (-decay * float(x) for x in adjoint[6:9])
    if speed > 0:
        k = factor * aero.drag_coefficient
        dot = (vx * qx + vy * qy + vz * qz) / speed
        pvx -= k * (speed * qx + vx * dot)
        pvy -= k * (speed * qy + vy * dot)
        pvz -= k * (speed * qz + vz * dot)
    cx, cy, cz = wy * vz - wz * vy, wz * vx - wx * vz, wx * vy - wy * vx
    cn2 = cx * cx + cy * cy + cz * cz
    cn = math.sqrt(cn2)
    if speed > 1e-12 and cn > 1e-12:
        cl = aero.lift_slope * RADIUS * cn / speed2
        if cl <= aero.max_lift_coefficient:
            k = factor * aero.lift_slope * RADIUS
            bx, by, bz = k * qx, k * qy, k * qz
        else:
            k = factor * aero.max_lift_coefficient
            dot = qx * cx + qy * cy + qz * cz
            vscale = 2 * k * dot / cn
            pvx += vscale * vx
            pvy += vscale * vy
            pvz += vscale * vz
            cscale = k * speed2 / cn
            bx = cscale * (qx - cx * dot / cn2)
            by = cscale * (qy - cy * dot / cn2)
            bz = cscale * (qz - cz * dot / cn2)
        # c = omega cross v: vbar += cbar cross omega; wbar += v cross cbar.
        pvx += by * wz - bz * wy
        pvy += bz * wx - bx * wz
        pvz += bx * wy - by * wx
        bwx += vy * bz - vz * by
        bwy += vz * bx - vx * bz
        bwz += vx * by - vy * bx
    return np.array([0.0, 0.0, 0.0, pvx, pvy, pvz, bwx, bwy, bwz])


def _step_vjp(tape, adjoint, aero):
    if aero is None:
        s, h, gravity = tape
        sbar = adjoint.copy()
        sbar[3:6] += h * adjoint[:3]
        hbar = np.dot(adjoint[:3], s[3:6] + h * gravity) + np.dot(adjoint[3:6], gravity)
        return sbar, float(hbar)
    s, h, y2, y3, y4, k1, k2, k3, k4 = tape
    sbar = adjoint.copy()
    hbar = np.dot(adjoint, (k1 + 2 * k2 + 2 * k3 + k4) / 6)
    b1 = h / 6 * adjoint
    b2 = h / 3 * adjoint
    b3 = h / 3 * adjoint
    b4 = h / 6 * adjoint
    ybar = _rhs_vjp(y4, b4, aero)
    sbar += ybar
    hbar += np.dot(ybar, k3)
    b3 += h * ybar
    ybar = _rhs_vjp(y3, b3, aero)
    sbar += ybar
    hbar += np.dot(ybar, k2) / 2
    b2 += h / 2 * ybar
    ybar = _rhs_vjp(y2, b2, aero)
    sbar += ybar
    hbar += np.dot(ybar, k1) / 2
    b1 += h / 2 * ybar
    sbar += _rhs_vjp(s, b1, aero)
    return sbar, float(hbar)


def _angle_loss_gradient(vector, goal):
    """Derivative of squared angular error, including objective scale."""
    norm = np.linalg.norm(vector)
    if norm < 1e-12:
        return np.zeros(3)  # Same locally constant exploratory penalty as scoring.
    unit = vector / norm
    cosine = np.clip(np.dot(unit, goal.value), -1.0, 1.0)
    sine = np.linalg.norm(np.cross(unit, goal.value))
    angle = math.atan2(sine, cosine)
    if sine < 1e-14:
        # Aligned squared angle has zero gradient. At the antipode the loss is
        # nonsmooth: choose zero as a deterministic convention, not a derivative.
        return np.zeros(3)
    return -2 * angle / (goal.scale**2 * norm * sine) * (goal.value - cosine * unit)


def terminal_loss_gradient(state, duration, target):
    """Gradient of inverse_shot.score_state wrt terminal state and duration."""
    g = np.zeros(9)
    if target.position is not None:
        g[:3] = 2 * (state.position - target.position.value) / target.position.scale**2
    for vector, magnitude, direction, sl in (
        (state.velocity, target.speed, target.velocity_direction, slice(3, 6)),
        (state.spin, target.spin_rate, target.spin_direction, slice(6, 9)),
    ):
        norm = np.linalg.norm(vector)
        if magnitude is not None and norm > 0:
            g[sl] += 2 * (norm - magnitude.value) / magnitude.scale**2 * vector / norm
        if direction is not None:
            g[sl] += _angle_loss_gradient(vector, direction)
    gt = (
        2 * (duration - target.arrival_time.value) / target.arrival_time.scale**2
        if target.arrival_time is not None
        else 0.0
    )
    return g, gt


@dataclass(frozen=True)
class RecordedFlight:
    """Forward result and RK4 working, bound to its dynamics and duration."""

    arrival: BallState
    duration: float
    aerodynamics: Aerodynamics | None
    tapes: tuple


def record_flight(initial, duration, *, aerodynamics=Aerodynamics(), dt=0.004):
    """Simulate once, retaining the working needed by reverse mode.

    Duration is elapsed time. Callers not needing derivatives can continue to
    use predict_states without recording overhead. Memory is O(RK4 steps).
    """
    validate_backend(aerodynamics)
    if not math.isfinite(duration) or duration <= 0:
        raise ValueError('duration must be positive and finite')
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError('dt must be positive and finite')
    tapes = []
    arrival = predict_states(
        initial, [initial.time + duration], aerodynamics=aerodynamics, dt=dt, record=tapes
    )[0]
    return RecordedFlight(arrival, duration, aerodynamics, tuple(tapes))


def recorded_loss_gradient(record, target):
    """Differentiate an existing recording; performs no forward integration."""
    tapes = record.tapes
    adjoint, gt = terminal_loss_gradient(record.arrival, record.duration, target)
    for i in range(len(tapes) - 1, -1, -1):
        adjoint, gh = _step_vjp(tapes[i], adjoint, record.aerodynamics)
        if i == len(tapes) - 1:
            gt += gh  # Only final step length varies inside this schedule.
    return np.r_[adjoint[3:9], gt]


def flight_loss_gradient(initial, duration, target, *, aerodynamics=Aerodynamics(), dt=0.004):
    """Return (arrival, gradient wrt [v0_xyz, spin0_xyz, duration]).

    Convenience wrapper for callers needing both passes immediately. The inverse
    solver instead shares record_flight between its objective and gradient.
    """
    record = record_flight(initial, duration, aerodynamics=aerodynamics, dt=dt)
    return record.arrival, recorded_loss_gradient(record, target)
