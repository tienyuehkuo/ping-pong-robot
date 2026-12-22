"""Gravity-only free-flight estimation from bearings; no world-state access.

Observer fixed at origin. +Z is downward gravity; theta is measured from +Z,
phi from +X toward +Y. Angles are radians; times seconds; state SI units.
"""

from dataclasses import dataclass
import numpy as np
from scipy.optimize import least_squares


def directions(theta, phi):
    theta, phi = np.broadcast_arrays(np.asarray(theta, float), np.asarray(phi, float))
    if (
        not np.all(np.isfinite(theta))
        or not np.all(np.isfinite(phi))
        or np.any((theta < 0) | (theta > np.pi))
    ):
        raise ValueError('finite angles required; theta in [0, pi]')
    return np.stack(
        (np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), np.cos(theta)), axis=-1
    )


@dataclass(frozen=True)
class FlightEstimate:
    epoch: float
    position: np.ndarray
    velocity: np.ndarray
    gravity: np.ndarray
    status: str
    angular_rms_rad: float
    rank: int
    condition: float
    state_std: np.ndarray | None

    def predict(self, times):
        dt = np.asarray(times, float) - self.epoch
        return (
            self.position + dt[..., None] * self.velocity + 0.5 * dt[..., None] ** 2 * self.gravity
        )


def estimate(observations, *, gravity=9.81, angular_sigma_rad=1e-3):
    """Fit Nx3 (theta, phi, timestamp); rank/conditioning flags are not a guarantee.

    state_std is a local linearized approximation for the supplied independent,
    isotropic tangent-plane angular noise. It excludes model/timing errors.
    Rank-deficient inputs deliberately return no arbitrary depth estimate.
    """
    obs = np.asarray(observations, float)
    if obs.ndim != 2 or obs.shape[1] != 3 or len(obs) < 3 or not np.all(np.isfinite(obs)):
        raise ValueError('at least three finite (theta, phi, time) observations required')
    if (
        not np.isfinite(gravity)
        or gravity <= 0
        or not np.isfinite(angular_sigma_rad)
        or angular_sigma_rad <= 0
    ):
        raise ValueError('positive finite gravity and angular uncertainty required')
    if np.any(np.diff(obs[:, 2]) <= 0):
        raise ValueError('timestamps must strictly increase')
    u = directions(obs[:, 0], obs[:, 1])
    t = obs[:, 2] - obs[0, 2]
    g = np.array([0.0, 0.0, gravity])
    # Two orthonormal tangent directions per bearing.
    axis = np.eye(3)[np.argmin(np.abs(u), axis=1)]
    a = np.cross(u, axis)
    a /= np.linalg.norm(a, axis=1)[:, None]
    tangent = np.stack((a, np.cross(u, a)), axis=1)
    A = np.concatenate((tangent, tangent * t[:, None, None]), axis=2).reshape(-1, 6)
    b = -np.einsum('nij,nj->ni', tangent, 0.5 * t[:, None] ** 2 * g).ravel()
    x, _, rank, _ = np.linalg.lstsq(A, b, rcond=None)
    if rank < 6:
        raise ValueError('unobservable flight: bearings do not determine all six state components')

    def residual(state):
        p = state[:3] + t[:, None] * state[3:] + 0.5 * t[:, None] ** 2 * g
        norm = np.maximum(np.linalg.norm(p, axis=1), 1e-12)
        predicted = p / norm[:, None]
        # 3D chord distance handles opposite-facing rays, unlike cross product alone.
        return ((predicted - u) / angular_sigma_rad).ravel()

    fit = least_squares(residual, x, loss='soft_l1', x_scale='jac', max_nfev=300)
    x = fit.x
    p = x[:3] + t[:, None] * x[3:] + 0.5 * t[:, None] ** 2 * g
    lengths = np.linalg.norm(p, axis=1)
    if np.any(lengths < 1e-8) or np.any(np.sum(p * u, axis=1) <= 0):
        raise ValueError('no positive-range solution found')
    angles = np.arctan2(np.linalg.norm(np.cross(p, u), axis=1), np.sum(p * u, axis=1))
    # Unweighted geometric angular Jacobian, evaluated at the returned state.
    unit = p / lengths[:, None]
    projection = (np.eye(3)[None] - unit[:, :, None] * unit[:, None, :]) / lengths[:, None, None]
    J = np.concatenate((projection, projection * t[:, None, None]), axis=2).reshape(-1, 6)
    _, sj, vh = np.linalg.svd(J, full_matrices=False)
    condition = float(sj[0] / sj[-1]) if sj[-1] > 0 else float('inf')
    std = (
        np.sqrt(np.sum((vh.T * (angular_sigma_rad / np.maximum(sj, 1e-300))) ** 2, axis=1))
        if condition < 1e8
        else None
    )
    status = 'ill_conditioned' if condition >= 1e8 else ('ok' if fit.success else 'not_converged')
    if (
        status == 'ok'
        and std is not None
        and np.linalg.norm(std[:3]) > 0.25 * np.linalg.norm(x[:3])
    ):
        status = 'weak_depth'  # Heuristic: local position uncertainty exceeds 25% of range.
    return FlightEstimate(
        float(obs[0, 2]),
        x[:3].copy(),
        x[3:].copy(),
        g,
        status,
        float(np.sqrt(np.mean(angles**2))),
        int(rank),
        condition,
        std,
    )
