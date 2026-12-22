"""Calibrated asynchronous multi-view free-flight estimation; SI, world +Z up.

Fits rays at their capture timestamps, not triangulated matched frame pairs.
Known clock offsets are supported; unknown clock drift/offset is not inferred.
"""

from __future__ import annotations
from dataclasses import dataclass, field
import math
import numpy as np
from scipy.optimize import least_squares
from ping_pong_sim.physics.adaptive_flight import position_sensitivities
from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.estimation.bearing_aero import BearingAeroEstimate, directions, _bearing_jacobian
from ping_pong_sim.physics.forward_flight import BallState, GRAVITY


@dataclass(frozen=True)
class OptimizationCheckpoint:
    """Unaccepted optimizer iterate, usable only as a same-segment initial guess."""

    epoch: float
    aerodynamics: Aerodynamics
    state: np.ndarray

    def __post_init__(self):
        state = np.array(self.state, dtype=float, copy=True)
        if state.shape != (9,) or not np.isfinite(state).all():
            raise ValueError('checkpoint requires a finite 9-vector')
        state.setflags(write=False)
        object.__setattr__(self, 'state', state)


class EstimationInterrupted(Exception):
    """Cooperative refresh, not a numerical failure or accepted estimate."""

    def __init__(self, checkpoint, evaluations):
        super().__init__('new observations available at optimizer iteration boundary')
        self.checkpoint = checkpoint
        self.evaluations = evaluations


@dataclass(frozen=True)
class Observer:
    """Fixed calibrated pose; R maps local vectors to world vectors.

    timestamp_world = timestamp_local + clock_offset_s.
    Local angles use theta from local -Z, phi from local +X toward +Y.
    Camera pixels require an intrinsics/distortion adapter before this API.
    """

    position: np.ndarray
    rotation_to_world: np.ndarray = field(default_factory=lambda: np.eye(3))
    clock_offset_s: float = 0.0

    def __post_init__(self):
        p = np.array(self.position, dtype=float, copy=True)
        r = np.array(self.rotation_to_world, dtype=float, copy=True)
        if p.shape != (3,) or not np.isfinite(p).all():
            raise ValueError('observer position must be a finite 3-vector')
        if (
            r.shape != (3, 3)
            or not np.isfinite(r).all()
            or not np.allclose(r.T @ r, np.eye(3), atol=1e-10, rtol=0)
            or not np.isclose(np.linalg.det(r), 1.0, atol=1e-10, rtol=0)
        ):
            raise ValueError('rotation_to_world must be a proper orthonormal 3x3 rotation')
        if not math.isfinite(self.clock_offset_s):
            raise ValueError('clock_offset_s must be finite')
        p.setflags(write=False)
        r.setflags(write=False)
        object.__setattr__(self, 'position', p)
        object.__setattr__(self, 'rotation_to_world', r)


def _prepare(streams, observers, sigmas):
    if len(streams) != len(observers) or len(observers) < 2:
        raise ValueError('at least two corresponding streams and observers required')
    sigma = np.asarray(sigmas, dtype=float)
    if sigma.ndim == 0:
        sigma = np.full(len(observers), float(sigma))
    if sigma.shape != (len(observers),) or not np.isfinite(sigma).all() or np.any(sigma <= 0):
        raise ValueError('angular_sigma_rad must be positive, scalar or per observer')
    origins, rays, times, noise = [], [], [], []
    for obs, camera, s in zip(streams, observers, sigma):
        if not isinstance(camera, Observer):
            raise TypeError('observers must contain Observer instances')
        obs = np.asarray(obs, dtype=float)
        if (
            obs.ndim != 2
            or obs.shape[1] != 3
            or len(obs) < 2
            or not np.isfinite(obs).all()
            or np.any(np.diff(obs[:, 2]) <= 0)
        ):
            raise ValueError(
                'each stream needs >=2 finite theta/phi/time rows with increasing timestamps'
            )
        rays.append(directions(obs[:, 0], obs[:, 1]) @ camera.rotation_to_world.T)
        times.append(obs[:, 2] + camera.clock_offset_s)
        origins.append(np.broadcast_to(camera.position, (len(obs), 3)))
        noise.append(np.full(len(obs), s))
    if max(np.linalg.norm(c.position - observers[0].position) for c in observers) < 1e-8:
        raise ValueError('distinct observer positions required')
    t = np.concatenate(times)
    if not np.isfinite(t).all():
        raise ValueError('corrected timestamps must be finite')
    order = np.argsort(t, kind='stable')
    return (
        np.concatenate(origins)[order],
        np.concatenate(rays)[order],
        t[order],
        np.concatenate(noise)[order],
    )


def _seed(origins, rays, elapsed, sigma):
    # Project p0 + v0*t + gravity*t²/2 - camera_position onto each ray's
    # tangent plane. This uses every asynchronous ray, not fictitious pairs.
    a = np.cross(rays, np.eye(3)[np.argmin(np.abs(rays), axis=1)])
    a /= np.linalg.norm(a, axis=1)[:, None]
    tangent = np.stack((a, np.cross(rays, a)), axis=1) / sigma[:, None, None]
    matrix = np.concatenate((tangent, tangent * elapsed[:, None, None]), axis=2).reshape(-1, 6)
    rhs = np.einsum('nij,nj->ni', tangent, origins - 0.5 * elapsed[:, None] ** 2 * GRAVITY).ravel()
    x, _, rank, _ = np.linalg.lstsq(matrix, rhs, rcond=None)
    if rank < 6:
        raise ValueError('unobservable multi-view position/velocity seed')
    return np.r_[x, np.zeros(3)]


@dataclass(frozen=True)
class _FitInitialization:
    """Selected optimizer seed and reasons an earlier source was rejected."""

    state: np.ndarray | None
    source: str
    previous_fit_fallback: str | None
    checkpoint_fallback: str | None


def _select_initialization(epoch, aerodynamics, initial_estimate, checkpoint):
    """Prefer a compatible checkpoint, then an accepted same-segment fit."""
    initialization = 'linear_seed'
    warm_start_fallback = None
    x0 = None
    if initial_estimate is not None:
        if not isinstance(initial_estimate, BearingAeroEstimate):
            raise TypeError('initial_estimate must be a BearingAeroEstimate')
        if initial_estimate.status not in ('ok', 'weak_spin'):
            warm_start_fallback = 'unaccepted_fit'
        elif initial_estimate.epoch != epoch:
            warm_start_fallback = 'epoch_changed'
        elif initial_estimate.aerodynamics != aerodynamics:
            warm_start_fallback = 'model_changed'
        else:
            state = np.r_[
                initial_estimate.position, initial_estimate.velocity, initial_estimate.spin
            ]
            if state.shape != (9,) or not np.isfinite(state).all():
                warm_start_fallback = 'invalid_state'
            else:
                x0 = state.copy()
                initialization = 'previous_estimate'
    checkpoint_fallback = None
    if checkpoint is not None:
        if not isinstance(checkpoint, OptimizationCheckpoint):
            raise TypeError('checkpoint must be an OptimizationCheckpoint')
        if checkpoint.epoch != epoch:
            checkpoint_fallback = 'epoch_changed'
        elif checkpoint.aerodynamics != aerodynamics:
            checkpoint_fallback = 'model_changed'
        else:
            x0 = checkpoint.state.copy()
            initialization = 'interrupted_iterate'
    return _FitInitialization(x0, initialization, warm_start_fallback, checkpoint_fallback)


@dataclass(frozen=True)
class _FitGeometry:
    rank: int
    condition: float
    state_std: np.ndarray | None


def _observation_angles(delta, rays):
    """Reject invalid ray ranges before computing per-observation angular errors."""
    norms = np.linalg.norm(delta, axis=1)
    if np.any(norms < 1e-8) or np.any(np.sum(delta * rays, axis=1) <= 0):
        raise ValueError('fit does not place observations on positive-range rays')
    unit_directions = delta / norms[:, None]
    angles = np.arctan2(
        np.linalg.norm(np.cross(unit_directions, rays), axis=1),
        np.sum(unit_directions * rays, axis=1),
    )
    return angles


def _fit_geometry(geometry_jacobian, scales):
    """Assess geometry-only covariance; a spin prior must not conceal rank loss."""
    _, singular, right_vectors = np.linalg.svd(geometry_jacobian * scales, full_matrices=False)
    threshold = singular[0] * 1e-8
    rank = int(np.sum(singular > threshold))
    condition = float(singular[0] / singular[-1]) if rank == 9 else float('inf')
    state_std = (
        scales * np.sqrt(np.sum((right_vectors.T / singular) ** 2, axis=1)) if rank == 9 else None
    )
    return _FitGeometry(rank, condition, state_std)


def estimate(
    streams,
    observers,
    *,
    angular_sigma_rad=1e-3,
    aerodynamics=Aerodynamics(),
    spin_sigma_rad_s=None,
    max_nfev=100,
    integration_rtol=1e-7,
    integration_atol=1e-9,
    prediction_dt=0.001,
    initial_estimate=None,
    refresh_check=None,
    checkpoint=None,
    iteration_callback=None,
    step_iterations=None,
):
    """Estimate world-frame state at earliest corrected timestamp.

    streams[k] contains Nx3 (theta, phi, local capture timestamp) rows.
    Simultaneous timestamps across observers are allowed; frame rates and start
    times need not match. Noise is independent isotropic tangent noise, with a
    scalar or per-observer marginal sigma. Gaussian likelihood; no outlier or
    correlated-noise model. Optional spin prior is explicit, not sensor data.
    Scope: fixed poses, calibrated clocks, one associated ball, no intervening
    impacts. Optional initial_estimate is a previous accepted same-segment fit.
    It seeds optimization only (not a prior or extra observation); incompatible
    epochs/models or invalid states use the normal linear seed instead. Callers
    must not pass estimates across impact/ball boundaries. Does not certify spin
    identifiability or interception reliability.

    Optional refresh_check(iteration) runs at SciPy trust-region iteration
    boundaries. If true, EstimationInterrupted carries an unaccepted checkpoint
    and work counters. A checkpoint only seeds a later same-segment fit; it is
    never an accepted estimate and never bypasses quality/impact checks. A
    changed epoch/model discards it. Requires SciPy >=1.16 callback support.
    """
    if type(aerodynamics) is not Aerodynamics:
        raise TypeError('built-in Aerodynamics required')
    if step_iterations is not None and (type(step_iterations) is not int or step_iterations < 1):
        raise ValueError('step_iterations must be a positive integer or None')
    if isinstance(max_nfev, bool) or not isinstance(max_nfev, (int, np.integer)) or max_nfev < 1:
        raise ValueError('max_nfev must be a positive integer')
    for name, value in (
        ('integration_rtol', integration_rtol),
        ('integration_atol', integration_atol),
        ('prediction_dt', prediction_dt),
    ):
        if not math.isfinite(value) or value <= 0:
            raise ValueError(name + ' must be positive finite')
    if spin_sigma_rad_s is not None and (
        not math.isfinite(spin_sigma_rad_s) or spin_sigma_rad_s <= 0
    ):
        raise ValueError('spin_sigma_rad_s must be positive finite')
    origins, rays, times, sigma = _prepare(streams, observers, angular_sigma_rad)
    epoch = float(times[0])
    # Relative integration times avoid losing precision with Unix timestamps.
    elapsed = times - epoch
    initial = _select_initialization(epoch, aerodynamics, initial_estimate, checkpoint)
    x0 = initial.state
    initialization = initial.source
    warm_start_fallback = initial.previous_fit_fallback
    checkpoint_fallback = initial.checkpoint_fallback
    if x0 is None:
        x0 = _seed(origins, rays, elapsed, sigma)
    cache = [None, None, None]
    rollouts = 0
    jac_calls = 0
    iterations = 0

    def joint(x):
        nonlocal rollouts
        if cache[0] is None or not np.array_equal(cache[0], x):
            p, dp = position_sensitivities(
                BallState.from_vector(x, 0.0),
                elapsed,
                aerodynamics=aerodynamics,
                rtol=integration_rtol,
                atol=integration_atol,
            )
            cache[:] = [x.copy(), p, dp]
            rollouts += 1
        return cache[1], cache[2]

    def residual(x):
        p, _ = joint(x)
        delta = p - origins
        q = delta / np.maximum(np.linalg.norm(delta, axis=1), 1e-12)[:, None]
        b = ((q - rays) / sigma[:, None]).ravel()
        return np.r_[b, x[6:] / spin_sigma_rad_s] if spin_sigma_rad_s is not None else b

    def geometry_jac(x):
        p, dp = joint(x)
        j = _bearing_jacobian(p - origins, dp, 1.0).reshape(-1, 3, 9)
        return (j / sigma[:, None, None]).reshape(-1, 9)

    def jac(x):
        nonlocal jac_calls
        jac_calls += 1
        j = geometry_jac(x)
        if spin_sigma_rad_s is not None:
            j = np.vstack((j, np.column_stack((np.zeros((3, 6)), np.eye(3) / spin_sigma_rad_s))))
        return j

    scales = np.array([5.0, 5.0, 5.0, 10.0, 10.0, 10.0, 100.0, 100.0, 100.0])

    def validated(state, converged, diagnostics):
        p, _ = joint(state)
        angles = _observation_angles(p - origins, rays)
        geometry = _fit_geometry(geometry_jac(state), scales)
        rank, condition, std = geometry.rank, geometry.condition, geometry.state_std
        status = 'not_converged' if not converged else ('ill_conditioned' if rank < 9 else 'ok')
        if status == 'ok' and np.linalg.norm(std[6:]) > max(20.0, np.linalg.norm(state[6:])):
            status = 'weak_spin'
        return BearingAeroEstimate(
            epoch,
            state[:3].copy(),
            state[3:6].copy(),
            state[6:].copy(),
            status,
            float(np.sqrt(np.mean(angles**2))),
            rank,
            condition,
            std,
            aerodynamics,
            prediction_dt,
            diagnostics,
        )

    # Compare on this exact snapshot, including the unchanged explicit spin prior.
    # Extra validation/evaluation is charged to the actual worker runtime.
    best_objective = float('inf')
    if (
        iteration_callback is not None
        and initial_estimate is not None
        and warm_start_fallback is None
    ):
        baseline = np.r_[
            initial_estimate.position, initial_estimate.velocity, initial_estimate.spin
        ]
        best_objective = float(np.dot(residual(baseline), residual(baseline)))

    def callback(intermediate_result):
        nonlocal iterations, best_objective
        iterations += 1
        if iteration_callback is not None:
            try:
                candidate = validated(
                    intermediate_result.x,
                    True,
                    dict(
                        solver_nfev=intermediate_result.nfev,
                        solver_njev=jac_calls,
                        sensitivity_rollouts=rollouts,
                        observations=len(times),
                        initialization=initialization,
                        provisional=True,
                        iteration=iterations,
                        optimizer_converged=False,
                    ),
                )
            except (ValueError, np.linalg.LinAlgError):
                candidate = None
            if candidate is not None and candidate.status in ('ok', 'weak_spin'):
                r = residual(intermediate_result.x)
                objective = float(np.dot(r, r))
                if np.isfinite(objective) and objective < best_objective:
                    best_objective = objective
                    candidate.evaluations['snapshot_objective'] = objective
                    iteration_callback(candidate)
        if refresh_check is not None and refresh_check(iterations):
            # SciPy supplies the current accepted trust-region iterate, not an
            # arbitrary residual trial. Do not publish it as a converged fit.
            raise EstimationInterrupted(
                OptimizationCheckpoint(epoch, aerodynamics, intermediate_result.x),
                dict(
                    solver_nfev=intermediate_result.nfev,
                    solver_njev=jac_calls,
                    sensitivity_rollouts=rollouts,
                    iterations=iterations,
                    observations=len(times),
                    initialization=initialization,
                ),
            )
        if step_iterations is not None and iterations >= step_iterations:
            # Public SciPy boundary stop. Subsequent calls warm-start x only;
            # trust radius/Jacobian factorization are deliberately not retained.
            raise StopIteration

    options = (
        {}
        if refresh_check is None and iteration_callback is None and step_iterations is None
        else dict(callback=callback)
    )
    fit = least_squares(
        residual,
        x0,
        jac=jac,
        x_scale=scales,
        max_nfev=max_nfev,
        ftol=1e-9,
        xtol=1e-9,
        gtol=1e-9,
        **options,
    )
    result = validated(
        fit.x,
        fit.success,
        dict(
            solver_nfev=fit.nfev,
            solver_njev=fit.njev,
            sensitivity_rollouts=rollouts,
            observations=len(times),
            initialization=initialization,
            warm_start_fallback=warm_start_fallback,
            checkpoint_fallback=checkpoint_fallback,
            optimizer_converged=bool(fit.success),
            solver_status=int(fit.status),
            iterations=iterations,
            snapshot_objective=float(np.dot(residual(fit.x), residual(fit.x))),
        ),
    )
    if step_iterations is not None:
        # Numerical/geometry usability is distinct from optimizer convergence.
        result.evaluations['validation_status'] = validated(fit.x, True, {}).status
        result.evaluations['provisional'] = not bool(fit.success)
    return result
