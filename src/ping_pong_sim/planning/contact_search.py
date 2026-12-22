"""Bounded, scale-normalized inverse contact; analytical fast path then search.

Targets reuse the flight solver's four velocity/spin goals and angle semantics.
No global optimality, arm feasibility or hard-real-time guarantee is implied.
"""

from dataclasses import dataclass, fields
from functools import partial
import math
import time
import numpy as np
from scipy.optimize import minimize

from ping_pong_sim.physics.surface_contact import (
    BallProperties,
    ContactLaw,
    SurfaceContact,
    ContactResult,
    _vector,
)
from ping_pong_sim.planning.inverse_contact import solve_contact, impulse_frame
from ping_pong_sim.physics.calibrated_contact import (
    CalibratedContactLaw,
    predict_controller_contact,
)
from ping_pong_sim.planning.inverse_shot import ShotTarget, score_state
from ping_pong_sim.physics.forward_flight import BallState


@dataclass(frozen=True)
class ContactSearchConfig:
    max_surface_speed: float = 20.0
    max_evaluations: int = 512
    wall_time_s: float = 0.25
    starts: int = 5
    min_approach_speed: float = 1e-5
    min_direction_speed: float = 1e-6
    min_direction_spin: float = 1e-6

    def __post_init__(self):
        for name in (
            'max_surface_speed',
            'wall_time_s',
            'min_approach_speed',
            'min_direction_speed',
            'min_direction_spin',
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
        for name in ('max_evaluations', 'starts'):
            value = getattr(self, name)
            if (
                isinstance(value, bool)
                or not isinstance(value, int)
                or value < (2 if name == 'max_evaluations' else 1)
            ):
                raise ValueError(f'Invalid {name}')


@dataclass(frozen=True)
class ContactCandidate:
    surface: SurfaceContact
    replay: ContactResult
    cost: float
    errors: dict
    normalized_errors: dict


@dataclass(frozen=True)
class ContactSearchResult:
    status: str
    candidate: ContactCandidate | None
    termination: str
    evaluations: int
    elapsed_s: float
    method: str
    initial_cost: float | None = None


class _Budget(Exception):
    pass


def _validate_target(target):
    if (
        not isinstance(target, ShotTarget)
        or target.position is not None
        or target.arrival_time is not None
    ):
        raise ValueError(
            'Contact target must contain only speed/direction and spin rate/direction goals'
        )


def score_contact(velocity, spin, target):
    """Same sum of squared error/scale terms as flight; angles are radians.

    At zero achieved magnitude an active direction receives exploratory pi error;
    search never returns that undefined direction as a valid candidate.
    """
    _validate_target(target)
    return score_state(BallState(np.zeros(3), velocity, spin), 0.0, target)


def _target_met(candidate, target):
    goals = [
        (f.name, getattr(target, f.name))
        for f in fields(target)
        if getattr(target, f.name) is not None
    ]
    return all(
        g.tolerance is not None and abs(candidate.errors[name]) <= g.tolerance for name, g in goals
    )


def _verified_candidate(surface, replay, target, config):
    """Accept only finite, direction-defined impacts within the configured bounds."""
    if math.hypot(*surface.point_velocity) > config.max_surface_speed * (1 + 1e-12):
        return None
    if replay.normal_velocity_before > -config.min_approach_speed or replay.normal_impulse <= 0:
        return None
    if (
        target.velocity_direction is not None
        and math.hypot(*replay.velocity) < config.min_direction_speed
    ):
        return None
    if target.spin_direction is not None and math.hypot(*replay.spin) < config.min_direction_spin:
        return None
    cost, errors, normalized = score_contact(replay.velocity, replay.spin, target)
    if not math.isfinite(cost):
        return None
    return ContactCandidate(surface, replay, cost, errors, normalized)


@dataclass(frozen=True)
class _ContactCoordinates:
    """One shot-adapted basis shared by surface orientation and velocity."""

    frame: np.ndarray
    max_surface_speed: float

    def encode(self, normal, surface_velocity):
        local = self.frame.T @ normal
        return np.r_[
            math.atan2(local[1], local[0]),
            math.asin(float(np.clip(local[2], -1, 1))),
            self.frame.T @ (surface_velocity / self.max_surface_speed),
        ]

    def decode(self, parameters):
        azimuth, elevation = parameters[:2]
        normal = self.frame @ np.array(
            [
                math.cos(elevation) * math.cos(azimuth),
                math.cos(elevation) * math.sin(azimuth),
                math.sin(elevation),
            ]
        )
        return SurfaceContact(
            normal=normal,
            velocity=self.max_surface_speed * (self.frame @ np.asarray(parameters[2:])),
        )


def _shot_coordinates(velocity, desired_velocity, max_surface_speed):
    """Scale before subtraction to avoid overflowing opposite large velocities."""
    reference = desired_velocity if desired_velocity is not None else np.zeros(3)
    frame_scale = max(1.0, float(np.max(np.abs(velocity))), float(np.max(np.abs(reference))))
    delta = reference / frame_scale - velocity / frame_scale
    frame = impulse_frame(delta, velocity) if math.hypot(*delta) > 1e-12 else np.eye(3)
    return _ContactCoordinates(frame, max_surface_speed)


def _contact_seeds(exact, incoming_velocity, coordinates, starts, rng):
    """Construct analytical, incident-normal and randomized starts in order."""
    seeds = []
    if exact is not None and exact.surface is not None:
        surface_velocity = exact.surface.point_velocity
        seeds.append(
            coordinates.encode(
                exact.surface.normal,
                surface_velocity
                * min(
                    1.0, coordinates.max_surface_speed / max(1e-300, math.hypot(*surface_velocity))
                ),
            )
        )
    normal = (
        -incoming_velocity / math.hypot(*incoming_velocity)
        if math.hypot(*incoming_velocity) > 1e-10
        else np.array([0.0, 0.0, 1.0])
    )
    seeds.append(coordinates.encode(normal, normal * min(0.1, coordinates.max_surface_speed * 0.1)))
    for _ in range(starts):
        local_normal = rng.normal(size=3)
        local_normal /= math.hypot(*local_normal)
        normal = coordinates.frame @ local_normal
        if np.dot(incoming_velocity, normal) > 0:
            normal = -normal
        seeds.append(coordinates.encode(normal, np.zeros(3)))
    return seeds


def search_contact(
    velocity, spin, target, law, ball=BallProperties(), *, config=ContactSearchConfig(), seed=7
):
    """Find the best verified impact encountered, not a certified global optimum.

    Scales are preferences, tolerances are separate optional acceptance thresholds.
    Every active goal must have a tolerance and meet it for target_met. Otherwise
    return best_effort. Surface-speed bound is radial on the local contact-point
    velocity, not an actuator limit. A canonical exact solution outside this bound
    does not rule out other exact solutions; numerical search still runs.

    Evaluation slots include one conservative slot per analytical attempt (even
    if rejected before prediction), numerical predictions, and final replay.
    Numerical-range failures reject candidates, not the entire bounded search.
    Wall budget is cooperative: one native call/optimizer overhead may overrun it.
    """
    started = time.monotonic()
    _validate_target(target)
    if (
        not isinstance(config, ContactSearchConfig)
        or not isinstance(law, (ContactLaw, CalibratedContactLaw))
        or not isinstance(ball, BallProperties)
    ):
        raise ValueError('Invalid contact search configuration or law')
    if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed <= 2147483647:
        raise ValueError('seed must be an integer in [0,2147483647]')
    incoming_velocity, incoming_spin = _vector(velocity, 'velocity'), _vector(spin, 'spin')
    if not math.isfinite(math.hypot(*incoming_velocity)) or not math.isfinite(
        math.hypot(*incoming_spin)
    ):
        raise ValueError('Input magnitude exceeded floating-point range')
    best = None
    initial_cost = None
    evaluation_count = 0
    termination = 'finished'
    method = 'numerical'
    rng = np.random.default_rng(seed)
    max_surface_speed = config.max_surface_speed

    candidate = partial(_verified_candidate, target=target, config=config)

    # A complete target supplies the vectors needed for analytical inversion.
    desired = []
    for magnitude, direction in (
        (target.speed, target.velocity_direction),
        (target.spin_rate, target.spin_direction),
    ):
        desired.append(
            np.zeros(3)
            if magnitude is not None and magnitude.value == 0
            else magnitude.value * direction.value
            if magnitude is not None and direction is not None
            else None
        )
    exact = None
    if isinstance(law, ContactLaw) and all(x is not None for x in desired):
        try:
            exact = solve_contact(incoming_velocity, incoming_spin, *desired, law, ball)
        except ValueError:
            exact = None  # finite but numerically out-of-range candidate
        evaluation_count += 1  # conservative analytical-attempt slot
        if exact is not None and exact.surface is not None and exact.replay is not None:
            best = candidate(exact.surface, exact.replay)
            if best is not None:
                initial_cost = best.cost
                if exact.status == 'solved' and best.cost <= 1e-12:
                    method = 'analytical'

    coordinates = _shot_coordinates(incoming_velocity, desired[0], max_surface_speed)

    def check_budget():
        if evaluation_count >= config.max_evaluations - 1:
            raise _Budget('evaluation_budget')
        if time.monotonic() - started >= config.wall_time_s:
            raise _Budget('time_budget')

    def objective(x):
        nonlocal evaluation_count, best, initial_cost
        check_budget()
        surface = coordinates.decode(x)
        evaluation_count += 1
        try:
            replay = predict_controller_contact(
                incoming_velocity, incoming_spin, surface, law, ball
            )
            cost, _, _ = score_contact(replay.velocity, replay.spin, target)
            possible = candidate(surface, replay)
        except (ValueError, FloatingPointError, OverflowError):
            return 1e100
        if not math.isfinite(cost):
            return 1e100
        if possible is not None:
            if initial_cost is None:
                initial_cost = possible.cost
            if best is None or possible.cost < best.cost:
                best = possible
        # Smooth-ish infeasibility penalties guide exploratory points; never
        # mistake them for a physically valid or low-objective returned solution.
        speed_excess = max(0.0, math.hypot(*surface.point_velocity) / max_surface_speed - 1)
        approach_excess = max(
            0.0, (replay.normal_velocity_before + config.min_approach_speed) / max_surface_speed
        )
        penalty = 1e6 * (speed_excess**2 + approach_excess**2)
        if replay.normal_impulse <= 0:
            penalty += 1e4
        return min(1e100, cost + penalty)

    seeds = _contact_seeds(exact, incoming_velocity, coordinates, config.starts, rng)
    # Keep the analytical answer when exact and within bounds. Otherwise run a
    # bounded multistart optimization, including when exact canonical u is too fast.
    if method != 'analytical':
        try:
            for x in seeds[: config.starts]:
                objective(x)
                minimize(
                    objective,
                    x,
                    method='SLSQP',
                    bounds=[(-math.pi, math.pi), (-math.pi / 2, math.pi / 2)] + [(-1.0, 1.0)] * 3,
                    constraints=[{'type': 'ineq', 'fun': lambda z: 1.0 - np.dot(z[2:], z[2:])}],
                    options={'maxiter': 80, 'ftol': 1e-10},
                )
        except _Budget as exc:
            termination = str(exc)
    # Fresh forward replay is authoritative, even when the optimizer reports success.
    if best is not None:
        evaluation_count += 1
        try:
            best = candidate(
                best.surface,
                predict_controller_contact(
                    incoming_velocity, incoming_spin, best.surface, law, ball
                ),
            )
        except (ValueError, FloatingPointError, OverflowError):
            best = None
            termination = 'verification_failed'
    status = (
        'no_valid_candidate'
        if best is None
        else ('target_met' if _target_met(best, target) else 'best_effort')
    )
    return ContactSearchResult(
        status,
        best,
        termination,
        evaluation_count,
        time.monotonic() - started,
        method,
        initial_cost,
    )
