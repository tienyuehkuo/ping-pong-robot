"""Controller-only racket -> contact predictor -> free flight -> original target.

No world simulator, intermediate inverse launch search, net geometry or arm model.
The input is the controller's estimated ball state at a fixed contact instant.
Arrival duration is an optional sixth search variable, not interception timing.
"""

from dataclasses import dataclass, fields, replace
import math
import time
import numpy as np
from scipy.optimize import minimize
from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.forward_flight import BallState, predict_states, GRAVITY
from ping_pong_sim.planning.inverse_shot import (
    ShotTarget,
    PositionGoal,
    FlightFrame,
    score_state,
    _rotate_target,
    _RotatedAerodynamics,
)
from ping_pong_sim.physics.surface_contact import BallProperties, ContactLaw, SurfaceContact
from ping_pong_sim.physics.calibrated_contact import (
    CalibratedContactLaw,
    predict_controller_contact as predict_contact,
)
from ping_pong_sim.physics.literature_models import UnsupportedRegime


@dataclass(frozen=True)
class DirectContactConfig:
    max_surface_speed: float = 20.0
    time_bounds: tuple = (0.05, 1.0)
    starts: int = 5
    max_evaluations: int = 1400
    max_iterations: int = 100
    wall_time_s: float = 10.0
    dt: float = 0.004
    verify_dt: float = 0.001
    replay_error_limit: float = 0.05
    verification_candidates: int = 8
    min_approach_speed: float = 1e-5
    min_direction_magnitude: float = 1e-6

    def __post_init__(self):
        lo, hi = self.time_bounds
        if not (math.isfinite(lo) and math.isfinite(hi) and 0 < lo < hi):
            raise ValueError('time_bounds require 0 < lower < upper, finite')
        for name in (
            'max_surface_speed',
            'wall_time_s',
            'dt',
            'verify_dt',
            'replay_error_limit',
            'min_approach_speed',
            'min_direction_magnitude',
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' must be positive and finite')
        for name in ('starts', 'max_evaluations', 'max_iterations', 'verification_candidates'):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise ValueError(name + ' must be a positive integer')
        if self.max_evaluations < 3:
            raise ValueError('max_evaluations must be >= 3')
        if self.verify_dt >= self.dt:
            raise ValueError('verify_dt must be smaller than dt')


@dataclass(frozen=True)
class DirectContactCandidate:
    surface: SurfaceContact
    launch: BallState
    arrival: BallState
    duration: float
    cost: float
    errors: dict
    normalized_errors: dict
    replay_error: float


@dataclass(frozen=True)
class DirectContactResult:
    status: str
    candidate: DirectContactCandidate | None
    termination: str
    evaluations: int
    elapsed_s: float
    starts_completed: int
    rejected_replays: int
    optimizer_reports: tuple
    message: str = 'Predictor-only fixed-contact, collision-free flight; no global optimum or arm feasibility guarantee.'
    optimizer_iterations: int = 0
    optimizer_converged: bool = False


class _Budget(Exception):
    pass


def search_direct_contact(
    incoming: BallState,
    target: ShotTarget,
    law=ContactLaw(0.8, 0.3),
    ball=BallProperties(),
    *,
    config=DirectContactConfig(),
    seed=7,
    duration=None,
    initial_surfaces=(),
    aerodynamics=Aerodynamics(),
    on_feasible_candidate=None,
    warm_start=None,
):
    """Optimize racket normal/point velocity against the ORIGINAL final-state goals.

    Public inputs/results are world-frame. The entire search, contact predictor,
    flight predictor and objective use a fixed launch-origin, target-yaw frame.
    Racket angles and velocities are parameterized directly in those local axes.

    duration: fixed elapsed post-contact time, or None to optimize within time_bounds.
    Optional initial_surfaces are guesses, not intermediate targets. No world data
    may be used to choose them in deployment. Final candidates are freshly replayed
    at verify_dt; evaluations include optimization and verification rollouts.
    Bounds on point velocity do not establish feasible robot joint motion.
    Flight is deliberately collision-free; no net/table avoidance or bounce promise.
    Wall cap is cooperative; bounded fine replays still run after search stops.
    """
    started = time.monotonic()
    if not isinstance(incoming, BallState) or not isinstance(target, ShotTarget):
        raise ValueError('Expected BallState and ShotTarget')
    guesses = tuple(initial_surfaces)
    if any(not isinstance(s, SurfaceContact) for s in guesses):
        raise ValueError('initial_surfaces must contain SurfaceContact')
    if on_feasible_candidate is not None and not callable(on_feasible_candidate):
        raise ValueError('on_feasible_candidate must be callable or None')
    if warm_start is not None and not isinstance(
        warm_start, (DirectContactCandidate, SurfaceContact)
    ):
        raise ValueError('warm_start must be a DirectContactCandidate, SurfaceContact, or None')
    if warm_start is not None:
        guesses = (
            (warm_start.surface if isinstance(warm_start, DirectContactCandidate) else warm_start),
        ) + guesses
    origin = incoming.position
    displacement = target.position.value - origin if target.position else np.zeros(3)
    frame = FlightFrame.from_displacement(displacement)
    relative_target = (
        replace(
            target,
            position=PositionGoal(displacement, target.position.scale, target.position.tolerance),
        )
        if target.position
        else target
    )
    local_target = _rotate_target(relative_target, frame)
    local_incoming = BallState(
        np.zeros(3), frame.to_canonical(incoming.velocity), frame.to_canonical(incoming.spin)
    )
    local_guesses = tuple(_rotate_surface(s, frame.to_canonical) for s in guesses)
    # Arbitrary world-directed aerodynamic laws must retain their physical
    # direction. The isotropic default needs no adapter; gravity is yaw invariant.
    local_aero = (
        aerodynamics
        if aerodynamics is None or type(aerodynamics) is Aerodynamics or frame.yaw == 0.0
        else _RotatedAerodynamics(aerodynamics, frame)
    )

    def publish_local(candidate, metadata):
        def world_state(state):
            return BallState(
                origin + frame.from_canonical(state.position),
                frame.from_canonical(state.velocity),
                frame.from_canonical(state.spin),
                state.time,
            )

        callback_candidate = replace(
            candidate,
            surface=_rotate_surface(candidate.surface, frame.from_canonical),
            launch=world_state(candidate.launch),
            arrival=world_state(candidate.arrival),
        )
        on_feasible_candidate(callback_candidate, metadata)

    result = _search_local_contact(
        local_incoming,
        local_target,
        law,
        ball,
        config=config,
        seed=seed,
        duration=duration,
        initial_surfaces=local_guesses,
        aerodynamics=local_aero,
        _started=started,
        on_feasible_candidate=publish_local if on_feasible_candidate is not None else None,
    )
    candidate = result.candidate
    if candidate is not None:

        def world_state(state):
            return BallState(
                origin + frame.from_canonical(state.position),
                frame.from_canonical(state.velocity),
                frame.from_canonical(state.spin),
                state.time,
            )

        candidate = replace(
            candidate,
            surface=_rotate_surface(candidate.surface, frame.from_canonical),
            launch=world_state(candidate.launch),
            arrival=world_state(candidate.arrival),
        )
    return replace(result, candidate=candidate, elapsed_s=time.monotonic() - started)


def _rotate_surface(surface, rotate):
    """Rotate vectors, including offset (a displacement, not a position)."""
    return SurfaceContact(
        **{
            name: rotate(getattr(surface, name))
            for name in ('normal', 'velocity', 'angular_velocity', 'contact_offset')
        }
    )


def _search_local_contact(
    incoming,
    target,
    law,
    ball,
    *,
    config,
    seed,
    duration,
    initial_surfaces,
    aerodynamics,
    _started,
    on_feasible_candidate=None,
):
    """Entire contact/flight/objective chain in the fixed launch-yaw frame."""
    started = _started
    if not isinstance(incoming, BallState) or not isinstance(target, ShotTarget):
        raise ValueError('Expected BallState and ShotTarget')
    if (
        not isinstance(config, DirectContactConfig)
        or not isinstance(law, (ContactLaw, CalibratedContactLaw))
        or not isinstance(ball, BallProperties)
    ):
        raise ValueError('Invalid config/contact law/ball')
    if isinstance(seed, bool) or not isinstance(seed, int) or not 0 <= seed <= 2147483647:
        raise ValueError('seed must be integer in [0,2147483647]')
    lo, hi = config.time_bounds
    if duration is not None and (
        isinstance(duration, (bool, np.bool_))
        or not math.isfinite(duration)
        or not lo <= duration <= hi
    ):
        raise ValueError('fixed duration must be within time_bounds')
    if not math.isfinite(math.hypot(*incoming.velocity)) or not math.isfinite(
        math.hypot(*incoming.spin)
    ):
        raise ValueError('Input magnitude exceeded numerical range')
    guesses = tuple(initial_surfaces)
    if any(not isinstance(s, SurfaceContact) for s in guesses):
        raise ValueError('initial_surfaces must contain SurfaceContact')
    rng = np.random.default_rng(seed)
    max_u = config.max_surface_speed
    t0 = float(
        duration
        if duration is not None
        else np.clip(target.arrival_time.value if target.arrival_time else 0.3, lo, hi)
    )
    # A ballistic geometric guess only: no inverse-flight or inverse-contact search.
    desired = (
        (target.position.value - incoming.position) / t0 - 0.5 * GRAVITY * t0
        if target.position
        else -incoming.velocity
    )
    delta = desired - incoming.velocity

    def encode(surface, t=t0):
        n = surface.normal
        u = surface.point_velocity / max_u
        u = u / max(1.0, math.hypot(*u))
        x = [math.atan2(n[1], n[0]), math.asin(float(np.clip(n[2], -1, 1))), *u]
        return np.array(x + ([] if duration is not None else [(t - lo) / (hi - lo)]))

    def decode(x):
        az, el = x[:2]
        n = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
        surface = SurfaceContact(normal=n, velocity=max_u * np.asarray(x[2:5]))
        return surface, float(duration if duration is not None else lo + (hi - lo) * x[5])

    def roll(surface, t, dt):
        contact = predict_contact(incoming.velocity, incoming.spin, surface, law, ball)
        launch = BallState(incoming.position, contact.velocity, contact.spin)
        arrival = predict_states(
            launch, [t], aerodynamics=aerodynamics, dt=dt, mass=ball.mass, inertia=ball.inertia
        )[0]
        cost, errors, norm = score_state(arrival, t, target)
        valid = (
            math.hypot(*surface.point_velocity) <= max_u * (1 + 1e-10)
            and contact.normal_velocity_before <= -config.min_approach_speed
            and contact.normal_impulse > 0
        )
        if (
            target.velocity_direction is not None
            and math.hypot(*arrival.velocity) < config.min_direction_magnitude
        ):
            valid = False
        if (
            target.spin_direction is not None
            and math.hypot(*arrival.spin) < config.min_direction_magnitude
        ):
            valid = False
        if not math.isfinite(cost):
            raise ValueError('Nonfinite objective')
        return (
            DirectContactCandidate(surface, launch, arrival, t, cost, errors, norm, 0.0),
            valid,
            contact,
        )

    seeds = [encode(s) for s in guesses]
    n = delta / math.hypot(*delta) if math.hypot(*delta) > 1e-12 else np.array([-1.0, 0.0, 0.0])
    un = (float(np.dot(desired, n)) + law.restitution * float(np.dot(incoming.velocity, n))) / (
        1 + law.restitution
    )
    seeds.append(encode(SurfaceContact(normal=n, velocity=n * np.clip(un, -max_u, max_u))))
    n = (
        -incoming.velocity / math.hypot(*incoming.velocity)
        if math.hypot(*incoming.velocity) > 1e-10
        else np.array([0.0, 0.0, 1.0])
    )
    seeds.append(encode(SurfaceContact(normal=n, velocity=np.zeros(3))))
    while len(seeds) < config.starts:
        n = rng.normal(size=3)
        n /= math.hypot(*n)
        if np.dot(incoming.velocity, n) > 0:
            n = -n
        s = SurfaceContact(normal=n, velocity=n * rng.uniform(0, max_u * 0.15))
        seeds.append(encode(s, rng.uniform(lo, hi) if duration is None else duration))
    seeds = seeds[: config.starts]
    reserve = min(config.verification_candidates, max(1, config.max_evaluations // 4))
    search_limit = config.max_evaluations - reserve
    count = 0
    unsupported = 0
    completed = 0
    termination = 'finished'
    reports = []
    hall = []
    optimizer_iterations = 0
    optimizer_converged = False

    def remember(c):
        # Distinct nearby starts still compete; keep the lowest coarse costs.
        hall.append(c)
        hall.sort(key=lambda c: c.cost)
        del hall[reserve:]

    published_cost = float('inf')
    published_best = None
    checked = set()

    def publish_best(stage):
        nonlocal published_cost, published_best, count
        if on_feasible_candidate is None:
            return
        # Re-run against this invocation's fit; stale launch/arrival values are never reused.
        for coarse in hall:
            key = (*coarse.surface.normal, *coarse.surface.point_velocity, coarse.duration)
            if (
                key in checked
                or count >= search_limit
                or time.monotonic() - started >= config.wall_time_s
            ):
                continue
            checked.add(key)
            count += 1  # Fine replay for publication is real search work.
            try:
                fine, valid, _ = roll(coarse.surface, coarse.duration, config.verify_dt)
                difference = max(
                    abs(fine.normalized_errors[k] - coarse.normalized_errors[k])
                    for k in fine.normalized_errors
                )
                if (
                    not valid
                    or difference > config.replay_error_limit
                    or fine.cost >= published_cost
                ):
                    continue
                fine = replace(fine, replay_error=difference)
                published_cost = fine.cost
                published_best = fine
            except (UnsupportedRegime, ValueError, FloatingPointError, OverflowError):
                continue
            on_feasible_candidate(
                fine,
                dict(
                    provisional=True,
                    status='feasible_candidate',
                    quality_source='predictor_fine_replay_current_input_fit',
                    stage=stage,
                ),
            )

    def objective(x):
        nonlocal count, unsupported
        if count >= search_limit:
            raise _Budget('evaluation_budget')
        if time.monotonic() - started >= config.wall_time_s:
            raise _Budget('time_budget')
        if count >= local_limit:
            raise _Budget('start_budget')
        count += 1
        try:
            s, t = decode(x)
            c, valid, contact = roll(s, t, config.dt)
            if valid:
                remember(c)
            excess = max(0.0, math.hypot(*s.point_velocity) / max_u - 1.0)
            approach = max(
                0.0, (contact.normal_velocity_before + config.min_approach_speed) / max_u
            )
            return min(
                1e100,
                c.cost
                + 1e6 * (excess**2 + approach**2)
                + (1e4 if contact.normal_impulse <= 0 else 0.0),
            )
        except UnsupportedRegime:
            unsupported += 1
            return 1e100
        except (ValueError, FloatingPointError, OverflowError):
            return 1e100

    bounds = (
        [(-math.pi, math.pi), (-math.pi / 2, math.pi / 2)]
        + [(-1.0, 1.0)] * 3
        + ([] if duration is not None else [(0.0, 1.0)])
    )
    for index, x in enumerate(seeds):
        # Share the budget so one local minimum cannot starve every other start.
        local_limit = count + max(1, (search_limit - count) // (len(seeds) - index))
        try:
            objective(x)
            publish_best('optimizer_start')
            result = minimize(
                objective,
                x,
                method='SLSQP',
                bounds=bounds,
                constraints=[{'type': 'ineq', 'fun': lambda z: 1.0 - np.dot(z[2:5], z[2:5])}],
                callback=(
                    None
                    if on_feasible_candidate is None
                    else lambda x: publish_best('optimizer_iteration')
                ),
                options={'maxiter': config.max_iterations, 'ftol': 1e-10},
            )
            optimizer_iterations += int(result.nit)
            optimizer_converged = optimizer_converged or bool(result.success)
            reports.append(str(result.message))
            completed += 1
            publish_best('optimizer_boundary')
        except _Budget as exc:
            reason = str(exc)
            reports.append(reason)
            if reason == 'start_budget':
                continue
            termination = reason
            break
    if count >= search_limit:
        termination = 'evaluation_budget'
    best = published_best
    rejected = 0
    for coarse in hall:
        count += 1
        try:
            fine, valid, _ = roll(coarse.surface, coarse.duration, config.verify_dt)
            difference = max(
                abs(fine.normalized_errors[k] - coarse.normalized_errors[k])
                for k in fine.normalized_errors
            )
            if not valid or difference > config.replay_error_limit:
                rejected += 1
                continue
            fine = DirectContactCandidate(
                fine.surface,
                fine.launch,
                fine.arrival,
                fine.duration,
                fine.cost,
                fine.errors,
                fine.normalized_errors,
                difference,
            )
            if best is None or fine.cost < best.cost:
                best = fine
        except (UnsupportedRegime, ValueError, FloatingPointError, OverflowError):
            rejected += 1
    status = (
        'unsupported_regime'
        if best is None and unsupported
        else 'no_valid_candidate'
        if best is None
        else 'best_effort'
    )
    if best is not None and all(
        getattr(target, f.name).tolerance is not None
        and abs(best.errors[f.name]) <= getattr(target, f.name).tolerance
        for f in fields(target)
        if getattr(target, f.name) is not None
    ):
        status = 'target_met'
    return DirectContactResult(
        status,
        best,
        termination,
        count,
        time.monotonic() - started,
        completed,
        rejected,
        tuple(reports),
        optimizer_iterations=optimizer_iterations,
        optimizer_converged=optimizer_converged,
    )
