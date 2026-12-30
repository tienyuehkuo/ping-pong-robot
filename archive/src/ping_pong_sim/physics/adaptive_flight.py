"""Adaptive continuous free-flight ODE and variational sensitivities.

Uses shared force/JVP physics. These are continuous-ODE sensitivities, not
derivatives of the discrete RK4 predictor. No collisions or contact events.
"""

from __future__ import annotations
import math
import numpy as np
from scipy.integrate import solve_ivp
from ping_pong_sim.physics.ball_physics import Aerodynamics, INERTIA, MASS, RADIUS
from ping_pong_sim.physics.forward_flight import BallState, GRAVITY, _state_derivative
from ping_pong_sim.physics.flight_sensitivities import _rhs_jvp


def _sample(initial, times, aerodynamics, rtol, atol, sensitivities):
    if not isinstance(initial, BallState):
        raise TypeError('initial must be BallState')
    if type(aerodynamics) is not Aerodynamics:
        raise ValueError('adaptive flight supports only built-in Aerodynamics')
    if not (math.isfinite(rtol) and rtol > 0 and math.isfinite(atol) and atol > 0):
        raise ValueError('rtol and atol must be positive finite values')
    ts = np.asarray(times, dtype=float)
    if ts.ndim != 1 or not np.isfinite(ts).all():
        raise ValueError('times must be a finite one-dimensional sequence')
    if ts.size and (np.any(np.diff(ts) < 0) or ts[0] < initial.time):
        raise ValueError('times must be nondecreasing and >= initial.time')
    x = initial.to_vector()
    y0 = np.r_[x, np.eye(9).ravel()] if sensitivities else x
    if not ts.size:
        return np.empty((0, len(y0)))
    if ts[-1] == initial.time:
        return np.repeat(y0[None, :], len(ts), axis=0)
    af = 0.5 * aerodynamics.air_density * math.pi * RADIUS**2

    def rhs(t, y):
        f = _state_derivative(y[:9], aerodynamics, GRAVITY, MASS, INERTIA, af)
        if not sensitivities:
            return f
        return np.concatenate((f, _rhs_jvp(y[:9], y[9:].reshape(9, 9), aerodynamics).ravel()))

    sol = solve_ivp(
        rhs,
        (initial.time, float(ts[-1])),
        y0,
        method='RK45',
        dense_output=True,
        rtol=rtol,
        atol=atol,
    )
    if not sol.success:
        raise RuntimeError(sol.message)
    return sol.sol(ts).T


def predict_states(initial, times, *, aerodynamics=Aerodynamics(), rtol=1e-8, atol=1e-10):
    sampled = _sample(initial, times, aerodynamics, rtol, atol, False)
    return tuple(BallState.from_vector(x, float(t)) for x, t in zip(sampled, times))


def position_prediction(initial, times, *, aerodynamics=Aerodynamics(), rtol=1e-8, atol=1e-10):
    return _sample(initial, times, aerodynamics, rtol, atol, False)[:, :3]


def position_sensitivities(initial, times, *, aerodynamics=Aerodynamics(), rtol=1e-8, atol=1e-10):
    sampled = _sample(initial, times, aerodynamics, rtol, atol, True)
    return sampled[:, :3], sampled[:, 9:].reshape(-1, 9, 9)[:, :3, :]
