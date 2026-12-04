"""Spin-aware bearing-only flight estimation using the shared aerodynamic predictor.

Angles are radians, times seconds, and states SI in a right-handed +Z-up frame.
The observer is fixed at the origin. This estimates a local nine-parameter fit;
spin is not guaranteed observable from a short or poorly conditioned arc.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np
from scipy.optimize import least_squares

from ping_pong_sim.ball_physics import Aerodynamics
from ping_pong_sim.forward_flight import BallState, GRAVITY, predict_states


def directions(theta: Sequence[float], phi: Sequence[float]) -> np.ndarray:
    """Convert angles (theta from downward gravity, phi +X toward +Y) to rays."""
    theta, phi = np.broadcast_arrays(np.asarray(theta, float), np.asarray(phi, float))
    if not np.isfinite(theta).all() or not np.isfinite(phi).all() or np.any((theta < 0) | (theta > np.pi)):
        raise ValueError("finite angles required; theta must be in [0, pi]")
    return np.stack((np.sin(theta)*np.cos(phi), np.sin(theta)*np.sin(phi), -np.cos(theta)), axis=-1)


@dataclass(frozen=True)
class BearingAeroEstimate:
    epoch: float
    position: np.ndarray
    velocity: np.ndarray
    spin: np.ndarray
    status: str
    angular_rms_rad: float
    rank: int
    condition: float
    state_std: np.ndarray | None
    aerodynamics: Aerodynamics
    dt: float

    def predict(self, times: Sequence[float]) -> np.ndarray:
        """Predict positions at absolute timestamps, through the shared flight integrator."""
        ts = np.asarray(times, dtype=float)
        if ts.ndim != 1 or not np.isfinite(ts).all() or np.any(np.diff(ts) < 0) or (len(ts) and ts[0] < self.epoch-1e-12):
            raise ValueError("prediction times must be finite, sorted, and >= epoch")
        states = predict_states(BallState(self.position, self.velocity, self.spin, self.epoch), ts,
                                aerodynamics=self.aerodynamics, dt=self.dt, gravity=GRAVITY)
        return np.asarray([s.position for s in states])


def estimate(observations, *, angular_sigma_rad: float = 1e-3,
             aerodynamics: Aerodynamics = Aerodynamics(), dt: float = 0.01,
             max_nfev: int = 100) -> BearingAeroEstimate:
    """Fit initial position, velocity and spin to Nx3 (theta, phi, timestamp).

    Uses geometric least squares then robust angular refinement, with broad
    finite state bounds. Each stage is bounded by max_nfev evaluations. Local
    Jacobian rank/conditioning describe this fit only; a good fit cannot establish
    unique spin. `state_std` is a local linearized scale, not a full posterior.
    """
    obs = np.asarray(observations, dtype=float)
    if obs.ndim != 2 or obs.shape[1] != 3 or len(obs) < 5 or not np.isfinite(obs).all():
        raise ValueError("at least five finite (theta, phi, timestamp) observations required")
    if np.any((obs[:, 0] < 0) | (obs[:, 0] > np.pi)) or np.any(np.diff(obs[:, 2]) <= 0):
        raise ValueError("theta must be in [0, pi] and timestamps strictly increasing")
    if not math.isfinite(angular_sigma_rad) or angular_sigma_rad <= 0 or not math.isfinite(dt) or dt <= 0:
        raise ValueError("angular_sigma_rad and dt must be positive and finite")
    if isinstance(max_nfev, bool) or not isinstance(max_nfev, (int, np.integer)) or max_nfev < 1:
        raise ValueError("max_nfev must be a positive integer")
    if not isinstance(aerodynamics, Aerodynamics):
        raise TypeError("aerodynamics must be an Aerodynamics instance")

    u = directions(obs[:, 0], obs[:, 1]); epoch = float(obs[0, 2]); times = obs[:, 2]
    # Initialize range/velocity by linearizing ray constraints around a nominal range.
    # Gravity-only estimator provides a principled seed in the matching angle convention;
    # its downward-Z coordinates are reflected to this module's +Z-up frame.
    from ping_pong_sim.bearing_flight import estimate as gravity_estimate
    try:
        seed = gravity_estimate(obs, gravity=9.81, angular_sigma_rad=angular_sigma_rad)
        p0, v0 = seed.position.copy(), seed.velocity.copy()
        p0[2] *= -1; v0[2] *= -1
    except (ValueError, np.linalg.LinAlgError):
        ranges = np.full(len(obs), 2.0)
        points = ranges[:, None] * u
        A = np.column_stack((np.ones(len(obs)), times-epoch))
        pv, *_ = np.linalg.lstsq(A, points, rcond=None)
        p0, v0 = pv[0], pv[1]
    x0 = np.r_[p0, v0, np.zeros(3)]
    # Broad physical/numerical bounds prevent pathological ranges and optimizer excursions.
    lower = np.array([-20., -20., -5., -80., -80., -50., -3000., -3000., -3000.])
    upper = np.array([ 20.,  20., 20.,  80.,  80.,  50.,  3000.,  3000.,  3000.])
    x0 = np.clip(x0, lower+1e-8, upper-1e-8)

    def predicted(x):
        return np.asarray([s.position for s in predict_states(
            BallState(x[:3], x[3:6], x[6:9], epoch), times,
            aerodynamics=aerodynamics, dt=dt, gravity=GRAVITY)])

    def residual(x):
        p = predicted(x)
        norm = np.maximum(np.linalg.norm(p, axis=1), 1e-12)
        q = p / norm[:, None]
        # Chord residual is sign-sensitive and locally equivalent to angular residual.
        return ((q-u) / angular_sigma_rad).ravel()

    # First solve the smooth geometric objective. Starting a robust loss at
    # tiny sensor sigma flattens large initialization errors and stalls depth/spin.
    fit = least_squares(residual, x0, bounds=(lower, upper), loss="linear",
                        x_scale=np.array([5., 5., 5., 10., 10., 10., 100., 100., 100.]),
                        max_nfev=int(max_nfev))
    if angular_sigma_rad >= 1e-5:
        refined = least_squares(residual, fit.x, bounds=(lower, upper), loss="soft_l1",
                                x_scale="jac", max_nfev=int(max_nfev))
        fit = refined
    p = predicted(fit.x); norms = np.linalg.norm(p, axis=1)
    if np.any(norms < 1e-8) or np.any(np.sum(p*u, axis=1) <= 0):
        raise ValueError("fit does not place observations on positive-range rays")
    q = p / norms[:, None]
    angles = np.arctan2(np.linalg.norm(np.cross(q, u), axis=1), np.sum(q*u, axis=1))
    # Recompute geometric sensitivity, not scipy's robust-loss modified Jacobian.
    # Characteristic SI scales make conditioning independent of arbitrary units.
    scales = np.array([5., 5., 5., 10., 10., 10., 100., 100., 100.])
    steps = 1e-5 * scales
    J = np.column_stack([(residual(fit.x + np.eye(9)[i]*steps[i]) -
                          residual(fit.x - np.eye(9)[i]*steps[i])) *
                         angular_sigma_rad / (2*steps[i]) for i in range(9)])
    J *= scales
    singular = np.linalg.svd(J, compute_uv=False)
    threshold = singular[0] * 1e-8 if len(singular) and singular[0] else 0.
    rank = int(np.sum(singular > threshold))
    condition = float(singular[0]/singular[-1]) if len(singular) and singular[-1] > threshold else float("inf")
    _, _, vh = np.linalg.svd(J, full_matrices=False)
    std = None
    if rank == 9 and condition < 1e8:
        std = scales * np.sqrt(np.sum((vh.T * (angular_sigma_rad / np.maximum(singular, 1e-300)))**2, axis=1))
    status = "ill_conditioned" if rank < 9 or condition >= 1e8 else ("ok" if fit.success else "not_converged")
    if aerodynamics.lift_slope == 0 or aerodynamics.max_lift_coefficient == 0:
        status = "spin_unobservable"
    elif np.any(np.abs(fit.x[6:]) > 0.95*upper[6:]):
        status = "spin_at_bound"
    elif status == "ok" and std is not None and np.linalg.norm(std[6:]) > max(20., np.linalg.norm(fit.x[6:])):
        status = "weak_spin"
    return BearingAeroEstimate(epoch, fit.x[:3].copy(), fit.x[3:6].copy(), fit.x[6:9].copy(),
        status, float(np.sqrt(np.mean(angles**2))), rank, condition, std, aerodynamics, dt)
