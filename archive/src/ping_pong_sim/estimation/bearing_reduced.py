"""Experimental restricted-spin bearing-only estimator.

Modes: ``zero`` fixes spin to zero; ``transverse`` fits two coefficients in a
fixed plane perpendicular to the gravity-seeded initial velocity. The latter
is an ablation, not a claim that axial spin is unobservable over a full flight.
"""

from __future__ import annotations
import math
import numpy as np
from scipy.optimize import least_squares
from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.forward_flight import BallState, GRAVITY, predict_states
from ping_pong_sim.physics.flight_sensitivities import predict_position_sensitivities
from ping_pong_sim.estimation.bearing_aero import BearingAeroEstimate, directions


def _spin_basis(seed_velocity):
    v = np.asarray(seed_velocity, float)
    if v.shape != (3,) or not np.isfinite(v).all() or np.linalg.norm(v) < 1e-10:
        raise ValueError('gravity seed velocity must be a finite nonzero 3-vector')
    axis = v / np.linalg.norm(v)
    ref = np.eye(3)[np.argmin(np.abs(axis))]
    a = np.cross(axis, ref)
    a /= np.linalg.norm(a)
    b = np.cross(axis, a)
    return np.column_stack((a, b))


def reduced_map(x, basis, epoch, times, *, mode='zero', aerodynamics=Aerodynamics(), dt=0.01):
    """Return predicted positions and reduced-chain-rule position Jacobian."""
    x = np.asarray(x, float)
    basis = np.asarray(basis, float)
    n = 6 if mode == 'zero' else 8 if mode == 'transverse' else None
    if n is None or x.shape != (n,):
        raise ValueError('invalid mode or reduced parameter shape')
    if mode == 'zero':
        spin = np.zeros(3)
    else:
        if basis.shape != (3, 2):
            raise ValueError('transverse basis must be 3x2')
        spin = basis @ x[6:8]
    pos, tangent = predict_position_sensitivities(
        BallState(x[:3], x[3:6], spin, epoch), times, aerodynamics=aerodynamics, dt=dt
    )
    chain = (
        tangent[:, :, :6]
        if mode == 'zero'
        else np.concatenate((tangent[:, :, :6], tangent[:, :, 6:9] @ basis), axis=2)
    )
    return pos, chain


def estimate(
    observations,
    *,
    mode='zero',
    angular_sigma_rad=0.001,
    max_nfev=100,
    dt=0.01,
    aerodynamics=Aerodynamics(),
):
    """Estimate position/velocity and optionally fixed-plane transverse spin.

    Each linear and robust stage is limited to ``max_nfev``. Transverse spin
    coefficients are bounded at +/-1500 rad/s (inside baseline component bounds).
    Diagnostics describe only this restricted model; ``state_std`` is withheld.
    """
    if mode not in ('zero', 'transverse'):
        raise ValueError('mode must be zero or transverse')
    if type(aerodynamics) is not Aerodynamics:
        raise TypeError('reduced sensitivities require built-in Aerodynamics')
    if (
        not math.isfinite(angular_sigma_rad)
        or angular_sigma_rad <= 0
        or not math.isfinite(dt)
        or dt <= 0
    ):
        raise ValueError('angular_sigma_rad and dt must be positive finite values')
    if isinstance(max_nfev, bool) or not isinstance(max_nfev, (int, np.integer)) or max_nfev < 1:
        raise ValueError('max_nfev must be a positive integer')
    obs = np.asarray(observations, float)
    if obs.ndim != 2 or obs.shape[1] != 3 or len(obs) < 5 or not np.isfinite(obs).all():
        raise ValueError('at least five finite (theta, phi, timestamp) observations required')
    if np.any((obs[:, 0] < 0) | (obs[:, 0] > np.pi)) or np.any(np.diff(obs[:, 2]) <= 0):
        raise ValueError('theta must be in [0, pi] and timestamps strictly increasing')
    u = directions(obs[:, 0], obs[:, 1])
    epoch = float(obs[0, 2])
    times = obs[:, 2]
    from ping_pong_sim.estimation.bearing_flight import estimate as gravity_estimate

    try:
        seed = gravity_estimate(obs, gravity=9.81, angular_sigma_rad=angular_sigma_rad)
        p0 = seed.position.copy()
        v0 = seed.velocity.copy()
        p0[2] *= -1
        v0[2] *= -1
    except (ValueError, np.linalg.LinAlgError):
        pts = 2 * u
        pv, *_ = np.linalg.lstsq(
            np.column_stack((np.ones(len(obs)), times - epoch)), pts, rcond=None
        )
        p0, v0 = pv
    basis = _spin_basis(v0) if mode == 'transverse' else np.zeros((3, 2))
    n = 6 if mode == 'zero' else 8
    x0 = np.r_[p0, v0] if mode == 'zero' else np.r_[p0, v0, 0.0, 0.0]
    lower = np.array(
        [-20, -20, -5, -80, -80, -50] + ([] if mode == 'zero' else [-1500, -1500]), float
    )
    upper = np.array([20, 20, 20, 80, 80, 50] + ([] if mode == 'zero' else [1500, 1500]), float)
    x0 = np.clip(x0, lower + 1e-8, upper - 1e-8)
    counts = {'flight_rollouts': 0, 'sensitivity_rollouts': 0}

    def residual(x):
        spin = np.zeros(3) if mode == 'zero' else basis @ x[6:8]
        p = np.asarray(
            [
                s.position
                for s in predict_states(
                    BallState(x[:3], x[3:6], spin, epoch), times, aerodynamics=aerodynamics, dt=dt
                )
            ]
        )
        counts['flight_rollouts'] += 1
        return (
            (p / np.maximum(np.linalg.norm(p, axis=1), 1e-12)[:, None] - u) / angular_sigma_rad
        ).ravel()

    def jac(x):
        counts['sensitivity_rollouts'] += 1
        p, d = reduced_map(x, basis, epoch, times, mode=mode, aerodynamics=aerodynamics, dt=dt)
        norm = np.maximum(np.linalg.norm(p, axis=1), 1e-12)
        unit = p / norm[:, None]
        proj = np.broadcast_to(np.eye(3), (len(p), 3, 3)).copy()
        active = norm > 1e-12
        proj[active] -= unit[active, :, None] * unit[active, None, :]
        return ((proj @ d) / norm[:, None, None] / angular_sigma_rad).reshape(-1, n)

    scale = np.array([5, 5, 5, 10, 10, 10] + ([] if mode == 'zero' else [100, 100]), float)
    fit = least_squares(
        residual,
        x0,
        jac=jac,
        bounds=(lower, upper),
        loss='linear',
        x_scale=scale,
        max_nfev=int(max_nfev),
    )
    nf, nj = fit.nfev, fit.njev
    if angular_sigma_rad >= 1e-5:
        fit2 = least_squares(
            residual,
            fit.x,
            jac=jac,
            bounds=(lower, upper),
            loss='soft_l1',
            x_scale='jac',
            max_nfev=int(max_nfev),
        )
        fit = fit2
        nf += fit2.nfev
        nj += fit2.njev
    p, d = reduced_map(fit.x, basis, epoch, times, mode=mode, aerodynamics=aerodynamics, dt=dt)
    counts['sensitivity_rollouts'] += 1
    norms = np.linalg.norm(p, axis=1)
    if np.any(norms < 1e-8) or np.any(np.sum(p * u, axis=1) <= 0):
        raise ValueError('fit does not place observations on positive-range rays')
    q = p / norms[:, None]
    ang = np.arctan2(np.linalg.norm(np.cross(q, u), axis=1), np.sum(q * u, axis=1))
    scales = scale
    singular = np.linalg.svd(jac(fit.x) * scales, compute_uv=False)
    rank = int(np.sum(singular > singular[0] * 1e-8)) if len(singular) and singular[0] else 0
    condition = float(singular[0] / singular[-1]) if rank == n else float('inf')
    status = 'model_restricted' if fit.success else 'not_converged'
    if mode == 'transverse':
        spin = basis @ fit.x[6:8]
    else:
        spin = np.zeros(3)
    return BearingAeroEstimate(
        epoch,
        fit.x[:3].copy(),
        fit.x[3:6].copy(),
        spin,
        status,
        float(np.sqrt(np.mean(ang**2))),
        rank,
        condition,
        None,
        aerodynamics,
        dt,
        dict(counts, solver_nfev=nf, solver_njev=nj, model=mode, parameter_count=n),
    )
