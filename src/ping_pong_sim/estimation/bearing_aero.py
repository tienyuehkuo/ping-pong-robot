"""Spin-aware bearing-only flight estimation using the shared aerodynamic predictor.

Angles are radians, times seconds, and states SI in a right-handed +Z-up frame.
The observer is fixed at the origin. This estimates a local nine-parameter fit;
spin is not guaranteed observable from a short or poorly conditioned arc.
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import partial
import math
from time import perf_counter
from typing import Sequence

import numpy as np
from scipy.optimize import least_squares

from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.forward_flight import BallState, GRAVITY, predict_states
from ping_pong_sim.physics.flight_sensitivities import predict_position_sensitivities


def _ar1_whiten(values, rho):
    """Stationary AR1 innovation transform along time; preserves all chord axes.

    This separable chord-noise approximation is not the exact covariance of
    tangent-projected noise when the viewing direction changes.
    """
    if rho == 0:
        return values
    out = np.array(values, copy=True)
    out[1:] = (values[1:] - rho * values[:-1]) / np.sqrt(1 - rho * rho)
    return out


def _bearing_jacobian(positions, position_jacobian, sigma):
    """Derivative of normalized chord residuals, including the range guard."""
    norms = np.linalg.norm(positions, axis=1)
    safe = np.maximum(norms, 1e-12)
    unit = positions / safe[:, None]
    projection = np.broadcast_to(np.eye(3), (len(positions), 3, 3)).copy()
    active = norms > 1e-12
    projection[active] -= unit[active, :, None] * unit[active, None, :]
    return ((projection @ position_jacobian) / safe[:, None, None] / sigma).reshape(-1, 9)


def directions(theta: Sequence[float], phi: Sequence[float]) -> np.ndarray:
    """Convert angles (theta from downward gravity, phi +X toward +Y) to rays."""
    theta, phi = np.broadcast_arrays(np.asarray(theta, float), np.asarray(phi, float))
    if (
        not np.isfinite(theta).all()
        or not np.isfinite(phi).all()
        or np.any((theta < 0) | (theta > np.pi))
    ):
        raise ValueError('finite angles required; theta must be in [0, pi]')
    return np.stack(
        (np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), -np.cos(theta)), axis=-1
    )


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
    evaluations: dict | None = None

    def predict(self, times: Sequence[float]) -> np.ndarray:
        """Predict positions at absolute timestamps, through the shared flight integrator."""
        ts = np.asarray(times, dtype=float)
        if (
            ts.ndim != 1
            or not np.isfinite(ts).all()
            or np.any(np.diff(ts) < 0)
            or (len(ts) and ts[0] < self.epoch - 1e-12)
        ):
            raise ValueError('prediction times must be finite, sorted, and >= epoch')
        states = predict_states(
            BallState(self.position, self.velocity, self.spin, self.epoch),
            ts,
            aerodynamics=self.aerodynamics,
            dt=self.dt,
            gravity=GRAVITY,
        )
        return np.asarray([s.position for s in states])


def _linear_gravity_seed(rays, elapsed_times):
    """Linear gravity-only ray seed in this module's +Z-up frame."""
    axis = np.eye(3)[np.argmin(np.abs(rays), axis=1)]
    perpendicular = np.cross(rays, axis)
    perpendicular /= np.linalg.norm(perpendicular, axis=1)[:, None]
    tangent = np.stack((perpendicular, np.cross(rays, perpendicular)), axis=1)
    matrix = np.concatenate(
        (tangent, tangent * elapsed_times[:, None, None]),
        axis=2,
    ).reshape(-1, 6)
    rhs = -np.einsum(
        'nij,nj->ni',
        tangent,
        0.5 * elapsed_times[:, None] ** 2 * GRAVITY,
    ).ravel()
    state, _, rank, _ = np.linalg.lstsq(matrix, rhs, rcond=None)
    if rank < 6:
        raise ValueError('unobservable linear gravity seed')
    positions = (
        state[:3] + elapsed_times[:, None] * state[3:] + 0.5 * elapsed_times[:, None] ** 2 * GRAVITY
    )
    if np.any(np.sum(positions * rays, axis=1) <= 0):
        raise ValueError('negative-range gravity seed')
    return state[:3], state[3:]


def _prepare_observations(observations):
    """Validate the angular/time measurement contract without modifying inputs."""
    obs = np.asarray(observations, dtype=float)
    if obs.ndim != 2 or obs.shape[1] != 3 or len(obs) < 5 or not np.isfinite(obs).all():
        raise ValueError('at least five finite (theta, phi, timestamp) observations required')
    if np.any((obs[:, 0] < 0) | (obs[:, 0] > np.pi)) or np.any(np.diff(obs[:, 2]) <= 0):
        raise ValueError('theta must be in [0, pi] and timestamps strictly increasing')
    return obs


def _prepare_position_prior(initial_position, initial_position_cov):
    """Prepare Gaussian whitening; a prior is a soft measurement, not a seed."""
    if (initial_position is None) != (initial_position_cov is None):
        raise ValueError('initial_position and initial_position_cov must be supplied together')
    prior = chol = None
    if initial_position is not None:
        prior = np.asarray(initial_position, dtype=float)
        cov = np.asarray(initial_position_cov, dtype=float)
        if prior.shape != (3,) or not np.isfinite(prior).all():
            raise ValueError('initial_position must be a finite 3-vector')
        if (
            cov.shape != (3, 3)
            or not np.isfinite(cov).all()
            or not np.allclose(cov, cov.T, rtol=1e-10, atol=1e-14)
        ):
            raise ValueError('initial_position_cov must be finite and symmetric 3x3')
        try:
            chol = np.linalg.cholesky(cov)
        except np.linalg.LinAlgError as exc:
            raise ValueError('initial_position_cov must be positive definite') from exc
    return prior, chol


def _initial_state_vector(obs, *, initial_state, initialization, angular_sigma_rad, prior):
    """Choose a supplied state or gravity seed in the observer's +Z-up frame."""
    u = directions(obs[:, 0], obs[:, 1])
    epoch = float(obs[0, 2])
    times = obs[:, 2]
    if initial_state is not None:
        if abs(initial_state.time - epoch) > 1e-9:
            raise ValueError('initial_state epoch must match first observation')
        # A caller-supplied estimate replaces initialization; do not solve a
        # discarded gravity-only optimization on every sequential update.
        x0 = initial_state.to_vector().copy()
    else:
        # Initialize range/velocity by linearizing ray constraints around a nominal range.
        # Gravity-only estimator provides a principled seed in the matching angle convention;
        # its downward-Z coordinates are reflected to this module's +Z-up frame.
        from ping_pong_sim.estimation.bearing_flight import estimate as gravity_estimate

        try:
            if initialization == 'gravity_linear':
                p0, v0 = _linear_gravity_seed(u, times - epoch)
            else:
                seed = gravity_estimate(obs, gravity=9.81, angular_sigma_rad=angular_sigma_rad)
                p0, v0 = seed.position.copy(), seed.velocity.copy()
                p0[2] *= -1
                v0[2] *= -1
        except (ValueError, np.linalg.LinAlgError):
            ranges = np.full(len(obs), 2.0)
            points = ranges[:, None] * u
            A = np.column_stack((np.ones(len(obs)), times - epoch))
            pv, *_ = np.linalg.lstsq(A, points, rcond=None)
            p0, v0 = pv[0], pv[1]
        if prior is not None:
            # A range-informed seed avoids starting on the wrong depth branch.
            v0 *= np.linalg.norm(prior) / max(np.linalg.norm(p0), 1e-8)
            p0 = prior.copy()
        x0 = np.r_[p0, v0, np.zeros(3)]
    return x0


def _geometry_uncertainty(J, scales):
    """Scale a private geometric Jacobian in place and report local uncertainty."""
    J *= scales
    singular = np.linalg.svd(J, compute_uv=False)
    threshold = singular[0] * 1e-8 if len(singular) and singular[0] else 0.0
    rank = int(np.sum(singular > threshold))
    condition = (
        float(singular[0] / singular[-1])
        if len(singular) and singular[-1] > threshold
        else float('inf')
    )
    _, _, vh = np.linalg.svd(J, full_matrices=False)
    std = None
    if rank == 9 and condition < 1e8:
        std = scales * np.sqrt(np.sum((vh.T / np.maximum(singular, 1e-300)) ** 2, axis=1))
    return rank, condition, std


def _robust_bearing_loss(z, *, n_bearing):
    # Gaussian position information stays quadratic, even during robust
    # bearing refinement. Do not silently downweight a trusted anchor.
    rho = np.vstack((2 * (np.sqrt(1 + z) - 1), 1 / np.sqrt(1 + z), -0.5 / (1 + z) ** 1.5))
    n_quadratic = len(z) - n_bearing
    if n_quadratic:
        rho[:, n_bearing:] = np.vstack((z[n_bearing:], np.ones(n_quadratic), np.zeros(n_quadratic)))
    return rho


def estimate(
    observations,
    *,
    angular_sigma_rad: float = 1e-3,
    aerodynamics: Aerodynamics = Aerodynamics(),
    dt: float = 0.01,
    max_nfev: int = 100,
    initial_position=None,
    initial_position_cov=None,
    jacobian='finite_difference',
    trace=None,
    min_range_m=None,
    range_sigma_m=None,
    initial_state=None,
    initialization='gravity',
    cache_trajectory=False,
    spin_sigma_rad_s=None,
    integration='rk4',
    integration_rtol=1e-8,
    integration_atol=1e-10,
    robust_refinement=True,
    first_stage_scale='physical',
    bearing_ar1_rho=0.0,
) -> BearingAeroEstimate:
    """Fit initial position, velocity and spin to Nx3 (theta, phi, timestamp).

    jacobian="sensitivity" propagates discrete RK4 state sensitivities and
    supplies the full residual Jacobian; "finite_difference" preserves the
    baseline. Diagnostics use the selected geometric derivative, not robust-loss
    weighting. The explicit path supports built-in Aerodynamics only.
    cache_trajectory=True shares a sensitivity rollout across residual/Jacobian
    calls at exactly the same state. Rejected trial points also pay sensitivity
    cost, so runtime benefit must be measured, not assumed.

    integration="adaptive" optionally uses a continuous RK45 dense-output ODE
    and variational Jacobian, not the discrete RK4 derivative. dt controls the
    original backend and returned forecast; adaptive fit tolerances are controlled
    by integration_rtol/atol (default1e-8/1e-10). This experiment is not default.
    initialization="gravity_linear" skips gravity-only nonlinear refinement;
    it supplies a linear ray/gravity seed before the same aerodynamic objective.

    bearing_ar1_rho optionally applies stationary AR1 innovations to the full
    sign-sensitive chord residual and Jacobian, without weighting priors. Zero
    exactly preserves the original objective. Nonzero is an approximate
    separable noise model, not exact moving-tangent covariance or inferred
    camera calibration. Index-based correlation assumes appropriate sampling.
    first_stage_scale="jac" optionally rescales the initial trust region using
    Jacobian column norms instead of fixed SI scales; objective/bounds unchanged.
    robust_refinement=False skips the robust stage, retaining Gaussian least
    squares and any specified quadratic priors. It assumes outlier-free bearings.
    Uses geometric least squares then robust angular refinement, with broad
    finite state bounds. Each stage is bounded by max_nfev evaluations. Local
    Jacobian rank/conditioning describe this fit only; a good fit cannot establish
    unique spin. `state_std` is a local linearized scale, not a full posterior.
    initialization="staged" first fits position/velocity with zero spin (up to
    30 extra evaluations) before the full fit. initial_state is an optional
    BallState optimizer seed at the first epoch, NOT a measurement or prior.
    Neither option changes the final objective or adds sensor information.
    spin_sigma_rad_s optionally adds a zero-mean isotropic Gaussian spin prior.
    Its penalty stays quadratic under robust refinement and is excluded from
    geometric rank/covariance diagnostics. This changes the inference assumption.
    Optional min_range_m and range_sigma_m add a soft hinge residual on each
    signed measured-ray projection; this is not a hard constraint.
    Optional initial_position (3,) and initial_position_cov (3,3), in metres
    and metres squared, describe a Gaussian position measurement at the FIRST
    observation timestamp, in observer-relative +Z-up coordinates. Supply both
    or neither. Covariance must be symmetric positive definite; this is a soft
    constraint, not fixed truth. Diagnostics include the prior information.
    """
    if not math.isfinite(bearing_ar1_rho) or not 0 <= bearing_ar1_rho < 0.99:
        raise ValueError('bearing_ar1_rho must be finite in [0,.99)')
    if first_stage_scale not in ('physical', 'jac'):
        raise ValueError('first_stage_scale must be physical or jac')
    if not isinstance(robust_refinement, bool):
        raise TypeError('robust_refinement must be bool')
    if integration not in ('rk4', 'adaptive'):
        raise ValueError('integration must be rk4 or adaptive')
    if not (
        math.isfinite(integration_rtol)
        and integration_rtol > 0
        and math.isfinite(integration_atol)
        and integration_atol > 0
    ):
        raise ValueError('integration tolerances must be positive and finite')
    sensitivity_prediction = predict_position_sensitivities
    if integration == 'adaptive':
        if type(aerodynamics) is not Aerodynamics:
            raise TypeError('adaptive integration requires built-in Aerodynamics')
        from ping_pong_sim.physics.adaptive_flight import (
            position_prediction,
            position_sensitivities,
        )

        def sensitivity_prediction(initial, times, *, aerodynamics, dt):
            return position_sensitivities(
                initial,
                times,
                aerodynamics=aerodynamics,
                rtol=integration_rtol,
                atol=integration_atol,
            )

    if spin_sigma_rad_s is not None and (
        not math.isfinite(spin_sigma_rad_s) or spin_sigma_rad_s <= 0
    ):
        raise ValueError('spin_sigma_rad_s must be positive and finite')
    if not isinstance(cache_trajectory, bool):
        raise TypeError('cache_trajectory must be bool')
    if cache_trajectory and jacobian != 'sensitivity':
        raise ValueError('cache_trajectory requires sensitivity Jacobian')
    if initialization not in ('gravity', 'staged', 'gravity_linear'):
        raise ValueError('initialization must be gravity, gravity_linear or staged')
    if initial_state is not None and not isinstance(initial_state, BallState):
        raise TypeError('initial_state must be a BallState optimizer seed, not a prior')
    if initial_state is not None and initialization != 'gravity':
        raise ValueError('initial_state requires gravity initialization')
    if (min_range_m is None) != (range_sigma_m is None):
        raise ValueError('min_range_m and range_sigma_m must be supplied together')
    if min_range_m is not None and (
        not math.isfinite(min_range_m)
        or min_range_m <= 0
        or not math.isfinite(range_sigma_m)
        or range_sigma_m <= 0
    ):
        raise ValueError('min_range_m and range_sigma_m must be positive and finite')
    started = perf_counter() if trace is not None else None
    if trace is not None:
        import inspect

        if 'callback' not in inspect.signature(least_squares).parameters:
            raise RuntimeError('iteration tracing requires SciPy >= 1.16')
    if jacobian not in ('finite_difference', 'sensitivity'):
        raise ValueError('jacobian must be finite_difference or sensitivity')
    if (jacobian == 'sensitivity' or initialization == 'staged') and type(
        aerodynamics
    ) is not Aerodynamics:
        raise TypeError('sensitivity Jacobian requires built-in Aerodynamics')
    obs = _prepare_observations(observations)
    if (
        not math.isfinite(angular_sigma_rad)
        or angular_sigma_rad <= 0
        or not math.isfinite(dt)
        or dt <= 0
    ):
        raise ValueError('angular_sigma_rad and dt must be positive and finite')
    if isinstance(max_nfev, bool) or not isinstance(max_nfev, (int, np.integer)) or max_nfev < 1:
        raise ValueError('max_nfev must be a positive integer')
    if not isinstance(aerodynamics, Aerodynamics):
        raise TypeError('aerodynamics must be an Aerodynamics instance')
    prior, chol = _prepare_position_prior(initial_position, initial_position_cov)

    u = directions(obs[:, 0], obs[:, 1])
    epoch = float(obs[0, 2])
    times = obs[:, 2]
    x0 = _initial_state_vector(
        obs,
        initial_state=initial_state,
        initialization=initialization,
        angular_sigma_rad=angular_sigma_rad,
        prior=prior,
    )
    # Broad physical/numerical bounds prevent pathological ranges and optimizer excursions.
    lower = np.array([-20.0, -20.0, -5.0, -80.0, -80.0, -50.0, -3000.0, -3000.0, -3000.0])
    upper = np.array([20.0, 20.0, 20.0, 80.0, 80.0, 50.0, 3000.0, 3000.0, 3000.0])
    x0 = np.clip(x0, lower + 1e-8, upper - 1e-8)

    counts = dict(flight_rollouts=0, sensitivity_rollouts=0)
    if initialization == 'staged':
        # A six-parameter zero-spin fit supplies a drag-aware initialization.
        # No launch truth or held-out prediction enters selection. Cache paired
        # residual/Jacobian evaluations at the same point in this seed stage.
        cached = {}

        def drag_objective(pv):
            if 'x' not in cached or not np.array_equal(pv, cached['x']):
                state = BallState(pv[:3], pv[3:], np.zeros(3), epoch)
                positions, tangent = sensitivity_prediction(
                    state, times, aerodynamics=aerodynamics, dt=dt
                )
                counts['sensitivity_rollouts'] += 1
                r = (
                    (positions / np.maximum(np.linalg.norm(positions, axis=1), 1e-12)[:, None] - u)
                    / angular_sigma_rad
                ).ravel()
                r = _ar1_whiten(r.reshape(len(obs), 3), bearing_ar1_rho).ravel()
                j = _bearing_jacobian(positions, tangent, angular_sigma_rad)[:, :6]
                j = _ar1_whiten(j.reshape(len(obs), 3, 6), bearing_ar1_rho).reshape(-1, 6)
                if prior is not None:
                    r = np.r_[r, np.linalg.solve(chol, pv[:3] - prior)]
                    j = np.vstack(
                        (j, np.column_stack((np.linalg.solve(chol, np.eye(3)), np.zeros((3, 3)))))
                    )
                if min_range_m is not None:
                    gap = min_range_m - np.sum(positions * u, axis=1)
                    r = np.r_[r, np.maximum(gap, 0.0) / range_sigma_m]
                    jr = -np.einsum('ni,nij->nj', u, tangent[:, :, :6]) / range_sigma_m
                    jr[gap <= 0.0] = 0.0
                    j = np.vstack((j, jr))
                cached.update(x=pv.copy(), residual=r, jacobian=j)
            return cached

        drag = least_squares(
            lambda pv: drag_objective(pv)['residual'],
            x0[:6],
            jac=lambda pv: drag_objective(pv)['jacobian'],
            bounds=(lower[:6], upper[:6]),
            x_scale='jac',
            max_nfev=min(30, max_nfev),
        )
        x0 = np.r_[drag.x, np.zeros(3)]
    iteration = 0
    stage = 'linear'

    def record_iterate(x, cost=None, event='iteration'):
        if trace is not None:
            trace.append(
                dict(
                    iteration=iteration,
                    elapsed_ms=(perf_counter() - started) * 1000,
                    stage=stage,
                    event=event,
                    x=np.asarray(x).tolist(),
                    cost=None if cost is None else float(cost),
                    evaluations=counts.copy(),
                )
            )

    def iteration_callback(intermediate_result):
        nonlocal iteration
        iteration += 1
        record_iterate(intermediate_result.x, intermediate_result.cost)

    callbacks = {} if trace is None else {'callback': iteration_callback}
    record_iterate(x0, event='initial')

    trajectory_cache = {}

    def joint_prediction(x):
        if (
            not cache_trajectory
            or 'x' not in trajectory_cache
            or not np.array_equal(x, trajectory_cache['x'])
        ):
            counts['sensitivity_rollouts'] += 1
            p, dp = sensitivity_prediction(
                BallState(x[:3], x[3:6], x[6:9], epoch), times, aerodynamics=aerodynamics, dt=dt
            )
            trajectory_cache.update(x=x.copy(), positions=p, tangent=dp)
        return trajectory_cache['positions'], trajectory_cache['tangent']

    def predicted(x):
        if integration == 'adaptive' and not cache_trajectory:
            counts['flight_rollouts'] += 1
            return position_prediction(
                BallState(x[:3], x[3:6], x[6:9], epoch),
                times,
                aerodynamics=aerodynamics,
                rtol=integration_rtol,
                atol=integration_atol,
            )
        if cache_trajectory:
            return joint_prediction(x)[0]
        counts['flight_rollouts'] += 1
        return np.asarray(
            [
                s.position
                for s in predict_states(
                    BallState(x[:3], x[3:6], x[6:9], epoch),
                    times,
                    aerodynamics=aerodynamics,
                    dt=dt,
                    gravity=GRAVITY,
                )
            ]
        )

    def residual(x):
        p = predicted(x)
        norm = np.maximum(np.linalg.norm(p, axis=1), 1e-12)
        q = p / norm[:, None]
        # Chord residual is sign-sensitive and locally equivalent to angular residual.
        bearing = _ar1_whiten((q - u) / angular_sigma_rad, bearing_ar1_rho).ravel()
        parts = [bearing]
        if prior is not None:
            parts.append(np.linalg.solve(chol, x[:3] - prior))
        if min_range_m is not None:
            parts.append(np.maximum(0.0, min_range_m - np.sum(p * u, axis=1)) / range_sigma_m)
        if spin_sigma_rad_s is not None:
            parts.append(x[6:9] / spin_sigma_rad_s)
        return np.concatenate(parts)

    prior_jac = None
    if prior is not None:
        prior_jac = np.zeros((3, 9))
        prior_jac[:, :3] = np.linalg.solve(chol, np.eye(3))

    def explicit_jacobian(x):
        p, dp = joint_prediction(x)
        J = _bearing_jacobian(p, dp, angular_sigma_rad)
        J = _ar1_whiten(J.reshape(len(obs), 3, 9), bearing_ar1_rho).reshape(-1, 9)
        parts = [J]
        if prior_jac is not None:
            parts.append(prior_jac)
        if min_range_m is not None:
            active = np.sum(p * u, axis=1) < min_range_m
            rj = np.zeros((len(p), 9))
            rj[active] = -(u[active, :, None] * dp[active]).sum(axis=1) / range_sigma_m
            parts.append(rj)
        if spin_sigma_rad_s is not None:
            parts.append(np.column_stack((np.zeros((3, 6)), np.eye(3) / spin_sigma_rad_s)))
        return np.vstack(parts)

    jac = explicit_jacobian if jacobian == 'sensitivity' else '2-point'

    # First solve the smooth geometric objective. Starting a robust loss at
    # tiny sensor sigma flattens large initialization errors and stalls depth/spin.
    fit = least_squares(
        residual,
        x0,
        jac=jac,
        bounds=(lower, upper),
        loss='linear',
        x_scale='jac'
        if first_stage_scale == 'jac'
        else np.array([5.0, 5.0, 5.0, 10.0, 10.0, 10.0, 100.0, 100.0, 100.0]),
        max_nfev=int(max_nfev),
        **callbacks,
    )
    record_iterate(fit.x, fit.cost, event='stage_end')
    solver_nfev, solver_njev = fit.nfev, fit.njev
    if robust_refinement and angular_sigma_rad >= 1e-5:
        stage = 'robust'
        refined = least_squares(
            residual,
            fit.x,
            jac=jac,
            bounds=(lower, upper),
            loss='soft_l1'
            if prior is None and min_range_m is None and spin_sigma_rad_s is None
            else partial(_robust_bearing_loss, n_bearing=len(obs) * 3),
            x_scale='jac',
            max_nfev=int(max_nfev),
            **callbacks,
        )
        record_iterate(refined.x, refined.cost, event='stage_end')
        solver_nfev += refined.nfev
        solver_njev += refined.njev
        fit = refined
    p = predicted(fit.x)
    norms = np.linalg.norm(p, axis=1)
    projections = np.sum(p * u, axis=1)
    if np.any(norms < 1e-8) or np.any(projections <= 0):
        raise ValueError('fit does not place observations on positive-range rays')
    if min_range_m is not None and np.any(projections < min_range_m - 1e-6):
        raise ValueError('fit violates min_range_m despite the soft range penalty')
    q = p / norms[:, None]
    angles = np.arctan2(np.linalg.norm(np.cross(q, u), axis=1), np.sum(q * u, axis=1))
    # Recompute geometric sensitivity, not scipy's robust-loss modified Jacobian.
    # Characteristic SI scales make conditioning independent of arbitrary units.
    scales = np.array([5.0, 5.0, 5.0, 10.0, 10.0, 10.0, 100.0, 100.0, 100.0])
    steps = 1e-5 * scales
    n_geometry = len(obs) * 3 + (3 if prior is not None else 0)
    if jacobian == 'sensitivity':
        J = explicit_jacobian(fit.x)[:n_geometry]
    else:

        def geometric_residual(x):
            p = predicted(x)
            q = p / np.maximum(np.linalg.norm(p, axis=1), 1e-12)[:, None]
            b = _ar1_whiten((q - u) / angular_sigma_rad, bearing_ar1_rho).ravel()
            return np.r_[b, np.linalg.solve(chol, x[:3] - prior)] if prior is not None else b

        J = np.column_stack(
            [
                (
                    geometric_residual(fit.x + np.eye(9)[i] * steps[i])
                    - geometric_residual(fit.x - np.eye(9)[i] * steps[i])
                )
                / (2 * steps[i])
                for i in range(9)
            ]
        )
    rank, condition, std = _geometry_uncertainty(J, scales)
    status = (
        'ill_conditioned'
        if rank < 9 or condition >= 1e8
        else ('ok' if fit.success else 'not_converged')
    )
    if aerodynamics.lift_slope == 0 or aerodynamics.max_lift_coefficient == 0:
        status = 'spin_unobservable'
    elif np.any(np.abs(fit.x[6:]) > 0.95 * upper[6:]):
        status = 'spin_at_bound'
    elif (
        status == 'ok'
        and std is not None
        and np.linalg.norm(std[6:]) > max(20.0, np.linalg.norm(fit.x[6:]))
    ):
        status = 'weak_spin'
    return BearingAeroEstimate(
        epoch,
        fit.x[:3].copy(),
        fit.x[3:6].copy(),
        fit.x[6:9].copy(),
        status,
        float(np.sqrt(np.mean(angles**2))),
        rank,
        condition,
        std,
        aerodynamics,
        dt,
        dict(counts, solver_nfev=solver_nfev, solver_njev=solver_njev),
    )
