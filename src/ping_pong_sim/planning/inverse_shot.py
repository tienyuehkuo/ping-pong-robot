"""Generic inverse free-flight search. No racket/arm feasibility claim.

Scales express all soft priorities. Time is elapsed from launch, in seconds.
Geometry is a replay filter, not a smooth obstacle-avoidance planner.
"""

from __future__ import annotations

from dataclasses import dataclass, fields, replace
from collections import OrderedDict
import math
import time
from typing import Any

import numpy as np
from scipy.optimize import minimize

from ping_pong_sim.physics.ball_physics import Aerodynamics
from ping_pong_sim.physics.forward_flight import (
    BallState,
    GRAVITY,
    TableGeometry,
    predict_states,
    simulate_flight,
)
from ping_pong_sim.physics.literature_models import UnsupportedRegime


def _positive(value, name):
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f'{name} must be positive and finite')


def _vector(value):
    result = np.array(value, dtype=float, copy=True)
    if result.shape != (3,) or not np.isfinite(result).all():
        raise ValueError('Expected a finite 3-vector')
    result.setflags(write=False)
    return result


@dataclass(frozen=True)
class ScalarGoal:
    value: float
    scale: float
    tolerance: float | None = None

    def __post_init__(self):
        if not math.isfinite(self.value):
            raise ValueError('Goal must be finite')
        _positive(self.scale, 'scale')
        if self.tolerance is not None and (not math.isfinite(self.tolerance) or self.tolerance < 0):
            raise ValueError('tolerance must be finite and nonnegative')


@dataclass(frozen=True)
class PositionGoal:
    value: np.ndarray
    scale: float
    tolerance: float | None = None

    def __post_init__(self):
        object.__setattr__(self, 'value', _vector(self.value))
        ScalarGoal(0, self.scale, self.tolerance)


@dataclass(frozen=True)
class DirectionGoal(PositionGoal):
    """Oriented unit direction; scale/tolerance in radians, not Euler angles."""

    def __post_init__(self):
        super().__post_init__()
        largest = float(np.max(np.abs(self.value)))
        if largest == 0:
            raise ValueError('Direction must be nonzero')
        # Rescale before taking the norm: finite inputs can overflow v.dot(v).
        scaled = self.value / largest
        object.__setattr__(self, 'value', _vector(scaled / np.linalg.norm(scaled)))


@dataclass(frozen=True)
class ShotTarget:
    position: PositionGoal | None = None
    speed: ScalarGoal | None = None
    velocity_direction: DirectionGoal | None = None
    spin_rate: ScalarGoal | None = None
    spin_direction: DirectionGoal | None = None
    arrival_time: ScalarGoal | None = None

    def __post_init__(self):
        if not any(getattr(self, f.name) is not None for f in fields(self)):
            raise ValueError('At least one target objective is required')
        for field in fields(self):
            goal = getattr(self, field.name)
            expected = (
                DirectionGoal
                if field.name.endswith('direction')
                else PositionGoal
                if field.name == 'position'
                else ScalarGoal
            )
            if goal is not None and not isinstance(goal, expected):
                raise ValueError(f'{field.name}: incorrect goal type; expected {expected.__name__}')
        for name in ('speed', 'spin_rate', 'arrival_time'):
            goal = getattr(self, name)
            if goal is not None and goal.value < 0:
                raise ValueError(f'{name} must be nonnegative')
        for magnitude, direction in (
            (self.speed, self.velocity_direction),
            (self.spin_rate, self.spin_direction),
        ):
            if magnitude is not None and magnitude.value == 0 and direction is not None:
                raise ValueError('A zero magnitude target cannot specify a direction')


@dataclass(frozen=True)
class SearchConfig:
    time_bounds: tuple[float, float] = (0.05, 1.0)
    max_speed: float = 20.0
    max_spin: float = 1000.0
    starts: int = 5
    max_iterations: int = 80
    max_evaluations: int = 32
    wall_time_s: float = 0.020
    dt: float = 0.064
    verify_dt: float = 0.001
    # Only used if the corresponding direction is an active objective.
    min_direction_speed: float = 0.01
    min_direction_spin: float = 0.01
    min_net_clearance: float = 0.0
    # Max normalized objective change permitted under finer replay.
    replay_error_limit: float = 0.05
    gradient_mode: str = 'finite_difference'  # opt-in discrete reverse-mode: backprop
    optimizer: str = 'slsqp'  # experimental alternative: projected_gradient
    learning_rate: float = 1e-4  # fixed step in normalized parameter coordinates
    gradient_tolerance: float = 1e-8
    timestep_schedule: tuple[float, ...] = ()
    refinement_tolerance_multiplier: float = 4.0
    refinement_tolerance_multipliers: tuple[float, ...] = ()

    def __post_init__(self):
        if self.optimizer not in ('slsqp', 'projected_gradient'):
            raise ValueError('optimizer must be slsqp or projected_gradient')
        if self.optimizer == 'projected_gradient' and self.gradient_mode != 'backprop':
            raise ValueError('projected_gradient requires gradient_mode=backprop')
        _positive(self.refinement_tolerance_multiplier, 'refinement_tolerance_multiplier')
        if self.refinement_tolerance_multiplier < 1:
            raise ValueError('refinement_tolerance_multiplier must be >= 1')
        if not isinstance(self.timestep_schedule, tuple):
            raise ValueError('timestep_schedule must be a tuple')
        for step in self.timestep_schedule:
            _positive(step, 'timestep_schedule step')
            if step <= self.verify_dt:
                raise ValueError('schedule steps must exceed verify_dt')
        if any(a <= b for a, b in zip(self.timestep_schedule, self.timestep_schedule[1:])):
            raise ValueError('timestep_schedule must strictly decrease')
        if not isinstance(self.refinement_tolerance_multipliers, tuple):
            raise ValueError('refinement_tolerance_multipliers must be a tuple')
        if self.refinement_tolerance_multipliers:
            if len(self.refinement_tolerance_multipliers) != len(self.timestep_schedule) - 1:
                raise ValueError('one refinement multiplier is required per transition')
            for multiplier in self.refinement_tolerance_multipliers:
                _positive(multiplier, 'refinement multiplier')
                if multiplier < 1:
                    raise ValueError('refinement multipliers must be >= 1')
            if any(
                a < b
                for a, b in zip(
                    self.refinement_tolerance_multipliers, self.refinement_tolerance_multipliers[1:]
                )
            ):
                raise ValueError('refinement multipliers must not increase')
        _positive(self.learning_rate, 'learning_rate')
        _positive(self.gradient_tolerance, 'gradient_tolerance')
        if self.gradient_mode not in ('finite_difference', 'backprop'):
            raise ValueError('gradient_mode must be finite_difference or backprop')
        lo, hi = self.time_bounds
        if not (math.isfinite(lo) and math.isfinite(hi) and 0 < lo < hi):
            raise ValueError('time_bounds require 0 < lower < upper, finite')
        for name in (
            'max_speed',
            'max_spin',
            'wall_time_s',
            'dt',
            'verify_dt',
            'min_direction_speed',
            'min_direction_spin',
            'replay_error_limit',
        ):
            _positive(getattr(self, name), name)
        if self.verify_dt >= self.dt:
            raise ValueError('verify_dt must be smaller than dt')
        for name in ('starts', 'max_iterations', 'max_evaluations'):
            val = getattr(self, name)
            if isinstance(val, bool) or not isinstance(val, int) or val <= 0:
                raise ValueError(f'{name} must be a positive integer')
        if not math.isfinite(self.min_net_clearance) or self.min_net_clearance < 0:
            raise ValueError('min_net_clearance must be finite and nonnegative')


@dataclass(frozen=True)
class ShotCandidate:
    launch: BallState
    arrival: BallState
    duration: float
    cost: float
    errors: dict[str, float]
    normalized_errors: dict[str, float]
    net_clearance: float | None
    replay_error: float


@dataclass(frozen=True)
class SearchResult:
    status: str  # target_met, best_effort, no_valid_candidate, unsupported_regime
    candidate: ShotCandidate | None
    termination: str  # target_met, finished, evaluation_budget, time_budget
    evaluations: int
    elapsed_s: float
    starts_completed: int
    rejected_replays: int
    message: str
    optimizer_reports: tuple[str, ...] = ()
    gradient_evaluations: int = 0


def _angle(vector, target):
    norm = float(np.linalg.norm(vector))
    if norm < 1e-12:
        # Finite penalty for optimizer exploration, never accepted as a direction.
        return math.pi
    unit = vector / norm
    return math.atan2(
        float(np.linalg.norm(np.cross(unit, target))), float(np.clip(np.dot(unit, target), -1, 1))
    )


def score_state(state: BallState, duration: float, target: ShotTarget):
    """Return (cost, raw errors, normalized errors) at one common instant.

    Scalar errors are signed; position and angular errors are nonnegative.
    Zero-vector direction penalties are exploratory, not feasible solutions.
    """
    errors = {}
    if target.position is not None:
        errors['position'] = float(np.linalg.norm(state.position - target.position.value))
    if target.speed is not None:
        errors['speed'] = float(np.linalg.norm(state.velocity) - target.speed.value)
    if target.velocity_direction is not None:
        errors['velocity_direction'] = _angle(state.velocity, target.velocity_direction.value)
    if target.spin_rate is not None:
        errors['spin_rate'] = float(np.linalg.norm(state.spin) - target.spin_rate.value)
    if target.spin_direction is not None:
        errors['spin_direction'] = _angle(state.spin, target.spin_direction.value)
    if target.arrival_time is not None:
        errors['arrival_time'] = duration - target.arrival_time.value
    normalized = {name: error / getattr(target, name).scale for name, error in errors.items()}
    return sum(e * e for e in normalized.values()), errors, normalized


def _net_sweep_intersects(points, table, clearance):
    """Conservative piecewise-linear swept-sphere/AABB replay guard.

    Box expansion is conservative at corners; curvature within one verify_dt
    segment is still a numerical approximation, not exact collision detection.
    """
    lower = np.array(
        [
            -table.net_half_thickness - table.ball_radius,
            -table.net_half_width - table.ball_radius,
            -np.inf,
        ]
    )
    upper = np.array(
        [
            table.net_half_thickness + table.ball_radius,
            table.net_half_width + table.ball_radius,
            table.net_clear_z + clearance,
        ]
    )
    if len(points) == 1:
        return bool(np.all((points[0] >= lower) & (points[0] <= upper)))
    start, delta = points[:-1], np.diff(points, axis=0)
    parallel = np.abs(delta) < 1e-15
    outside = np.any(parallel & ((start < lower) | (start > upper)), axis=1)
    safe_delta = np.where(parallel, 1.0, delta)
    a, b = (lower - start) / safe_delta, (upper - start) / safe_delta
    enter = np.max(np.where(parallel, -np.inf, np.minimum(a, b)), axis=1)
    leave = np.min(np.where(parallel, np.inf, np.maximum(a, b)), axis=1)
    return bool(np.any(~outside & (np.maximum(enter, 0.0) <= np.minimum(leave, 1.0))))


@dataclass(frozen=True)
class FlightFrame:
    """Canonical yaw-aligned frame for pure flight.

    Origin is at launch; +x aligns with horizontal displacement so (Δx, Δy, Δz)
    reduces to (r, 0, Δz) while keeping gravity along -z.
    """

    yaw: float = 0.0

    @classmethod
    def from_displacement(cls, displacement) -> 'FlightFrame':
        dp = _vector(displacement)
        r = math.hypot(float(dp[0]), float(dp[1]))
        return cls(yaw=math.atan2(float(dp[1]), float(dp[0])) if r > 1e-12 else 0.0)

    def to_canonical(self, vector) -> np.ndarray:
        v = np.asarray(vector, dtype=float)
        if self.yaw == 0.0:
            return v.copy()
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2]], dtype=float)

    def from_canonical(self, vector) -> np.ndarray:
        v = np.asarray(vector, dtype=float)
        if self.yaw == 0.0:
            return v.copy()
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]], dtype=float)


class _RotatedAerodynamics:
    """Adapts an arbitrary aerodynamics model into a yaw-rotated canonical frame."""

    def __init__(self, base: Any, frame: FlightFrame):
        self._base = base
        self._frame = frame

    def wrench(self, velocity, spin):
        force, torque = self._base.wrench(
            self._frame.from_canonical(velocity),
            self._frame.from_canonical(spin),
        )
        return self._frame.to_canonical(force), self._frame.to_canonical(torque)


def _rotate_target(target: ShotTarget, frame: FlightFrame) -> ShotTarget:
    if frame.yaw == 0.0:
        return target
    pos = target.position
    vdir = target.velocity_direction
    sdir = target.spin_direction
    return ShotTarget(
        position=(
            PositionGoal(
                [math.hypot(float(pos.value[0]), float(pos.value[1])), 0.0, float(pos.value[2])],
                pos.scale,
                pos.tolerance,
            )
            if pos is not None
            else None
        ),
        speed=target.speed,
        velocity_direction=(
            DirectionGoal(frame.to_canonical(vdir.value), vdir.scale, vdir.tolerance)
            if vdir is not None
            else None
        ),
        spin_rate=target.spin_rate,
        spin_direction=(
            DirectionGoal(frame.to_canonical(sdir.value), sdir.scale, sdir.tolerance)
            if sdir is not None
            else None
        ),
        arrival_time=target.arrival_time,
    )


def _rotate_warm_start(
    warm_start: ShotCandidate | None, frame: FlightFrame
) -> ShotCandidate | None:
    if warm_start is None:
        return None
    launch = BallState(
        np.zeros(3),
        frame.to_canonical(warm_start.launch.velocity),
        frame.to_canonical(warm_start.launch.spin),
        warm_start.launch.time,
    )
    arrival = BallState(
        frame.to_canonical(warm_start.arrival.position - warm_start.launch.position),
        frame.to_canonical(warm_start.arrival.velocity),
        frame.to_canonical(warm_start.arrival.spin),
        warm_start.arrival.time,
    )
    return replace(warm_start, launch=launch, arrival=arrival)


def _map_result(
    result: SearchResult,
    *,
    frame: FlightFrame,
    origin: np.ndarray,
    target: ShotTarget,
) -> SearchResult:
    c = result.candidate
    if c is None:
        return result
    launch = BallState(
        origin,
        frame.from_canonical(c.launch.velocity),
        frame.from_canonical(c.launch.spin),
        c.launch.time,
    )
    arrival = BallState(
        origin + frame.from_canonical(c.arrival.position),
        frame.from_canonical(c.arrival.velocity),
        frame.from_canonical(c.arrival.spin),
        c.arrival.time,
    )
    cost, errors, normalized = score_state(arrival, c.duration, target)
    met = _target_met(target, errors)
    status = 'target_met' if met else 'best_effort'
    candidate = ShotCandidate(
        launch, arrival, c.duration, cost, errors, normalized, c.net_clearance, c.replay_error
    )
    return replace(result, status=status, candidate=candidate)


def _target_met(target: ShotTarget, errors: dict) -> bool:
    """Success requires explicit tolerances for every active objective."""
    return all(
        getattr(target, name).tolerance is not None
        and abs(error) <= getattr(target, name).tolerance
        for name, error in errors.items()
    )


class _TargetMet(Exception):
    """Unwind any optimizer and all remaining starts after verified success."""


class _BudgetExpired(Exception):
    pass


def search_relative_flight(
    target: ShotTarget,
    *,
    config: SearchConfig = SearchConfig(),
    aerodynamics: Any | None = Aerodynamics(),
    warm_start: ShotCandidate | None = None,
    trace: list[dict] | None = None,
) -> SearchResult:
    """Pure-flight inverse search parameterized by relative displacement Δp.

    target.position (if given) is the desired displacement from launch (origin).
    Internally rotates around gravity (+z) so Δp = (r, 0, Δz), eliminating
    redundant translation and yaw degrees of freedom, then maps the launch and
    arrival states back to the caller's frame.
    """
    frame = (
        FlightFrame.from_displacement(target.position.value)
        if target.position is not None
        else FlightFrame(0.0)
    )
    canon_target = _rotate_target(target, frame)
    canon_warm = _rotate_warm_start(warm_start, frame)
    canon_aero = (
        aerodynamics
        if aerodynamics is None or type(aerodynamics) is Aerodynamics or frame.yaw == 0.0
        else _RotatedAerodynamics(aerodynamics, frame)
    )
    result = _search_core(
        np.zeros(3),
        canon_target,
        config=config,
        aerodynamics=canon_aero,
        table=None,
        warm_start=canon_warm,
        trace=trace,
    )
    return _map_result(result, frame=frame, origin=np.zeros(3), target=target)


def search_shot(
    launch_position,
    target: ShotTarget,
    *,
    config: SearchConfig = SearchConfig(),
    aerodynamics: Any | None = Aerodynamics(),
    table: TableGeometry | None = None,
    warm_start: ShotCandidate | None = None,
    trace: list[dict] | None = None,
) -> SearchResult:
    """World-frame wrapper around pure-flight search (or opt-in legacy geometry).

    Pure flight is the default (table=None): shifts target.position by
    -launch_position and delegates to search_relative_flight, which solves in
    the canonical yaw-aligned (r, 0, Δz) frame and maps states back to world
    coordinates. Optional legacy geometry is opt-in via an explicit table.
    """
    position = _vector(launch_position)
    if table is None:
        rel_target = (
            replace(
                target,
                position=PositionGoal(
                    target.position.value - position,
                    target.position.scale,
                    target.position.tolerance,
                ),
            )
            if target.position is not None
            else target
        )
        result = search_relative_flight(
            rel_target,
            config=config,
            aerodynamics=aerodynamics,
            warm_start=warm_start,
            trace=trace,
        )
        return _map_result(result, frame=FlightFrame(0.0), origin=position, target=target)
    return _search_core(
        position,
        target,
        config=config,
        aerodynamics=aerodynamics,
        table=table,
        warm_start=warm_start,
        trace=trace,
    )


def _initial_launch_vectors(position, target, config, aerodynamics, *, index, duration):
    """Build gravity/drag-informed seed directions before bounded refinement."""
    velocity = np.zeros(3)
    if target.position is not None:
        velocity = (target.position.value - position) / duration - 0.5 * GRAVITY * duration
    elif target.velocity_direction is not None:
        speed = target.speed.value if target.speed else 0.5 * config.max_speed
        velocity = target.velocity_direction.value * speed - GRAVITY * duration
    elif target.speed is not None:
        velocity = np.array([target.speed.value, 0.0, 0.0]) - GRAVITY * duration
    spin_decay = (
        aerodynamics.spin_decay_per_second
        if type(aerodynamics) is Aerodynamics
        else getattr(aerodynamics, 'spin_decay_per_second', 0.0)
    )
    decay_comp = math.exp(spin_decay * duration) if spin_decay > 0 else 1.0
    spin = np.zeros(3)
    if target.spin_direction is not None:
        rate = (target.spin_rate.value * decay_comp) if target.spin_rate else 0.1 * config.max_spin
        spin = target.spin_direction.value * rate
    elif target.spin_rate is not None:
        spin = np.array([0.0, target.spin_rate.value * decay_comp, 0.0])
    elif index > 0:
        # Deterministic transverse variation gives Magnus searches nonzero seeds.
        spin = np.array([0.0, (-1) ** index * 0.1 * config.max_spin, 0.0])
    return velocity, spin


@dataclass(frozen=True)
class _CandidateVerifier:
    """Fine-replay acceptance rules for one target and predictor configuration."""

    target: ShotTarget
    config: SearchConfig
    aerodynamics: Any | None
    table: TableGeometry | None

    def verify(self, launch, duration, coarse_errors):
        fine = predict_states(
            launch,
            [duration],
            aerodynamics=self.aerodynamics,
            dt=self.config.verify_dt,
        )[0]
        cost, errors, normalized = score_state(fine, duration, self.target)
        replay_error = max(abs(normalized[name] - coarse_errors[name]) for name in normalized)
        if not self._directions_valid(fine) or not replay_error <= self.config.replay_error_limit:
            return None
        valid, clearance = (True, None)
        if self.table is not None:
            valid, clearance = self._verify_geometry(launch, duration, fine)
        if not valid:
            return None
        return ShotCandidate(
            launch,
            fine,
            duration,
            cost,
            errors,
            normalized,
            clearance,
            replay_error,
        )

    def _directions_valid(self, state):
        return (
            self.target.velocity_direction is None
            or np.linalg.norm(state.velocity) >= self.config.min_direction_speed
        ) and (
            self.target.spin_direction is None
            or np.linalg.norm(state.spin) >= self.config.min_direction_spin
        )

    def _verify_geometry(self, launch, duration, fine):
        """Reject intervening contacts and penetrations in opt-in legacy geometry."""
        table = self.table
        position = launch.position
        clearance = None
        valid = True
        # The flight predictor does not handle every embedded starting state.
        if table.is_on_table(*position[:2]) and position[2] < table.table_contact_z - 1e-9:
            valid = False
        if (
            abs(position[0]) <= table.net_half_thickness + table.ball_radius
            and abs(position[1]) <= table.net_half_width + table.ball_radius
            and position[2] < table.net_clear_z + self.config.min_net_clearance
        ):
            valid = False
        flight = simulate_flight(
            launch,
            aerodynamics=self.aerodynamics,
            table=table,
            bounce_model=None,
            max_time=duration,
            dt=self.config.verify_dt,
            record_trajectory=True,
        )
        # Plane crossings alone miss parallel/near-plane paths through the net.
        points = np.array([state.position for state in flight.samples])
        if _net_sweep_intersects(points, table, self.config.min_net_clearance):
            valid = False
        # Temporal event slack must not admit a penetrated endpoint.
        if fine.position[2] < table.floor_contact_z - 1e-9:
            valid = False
        if (
            table.is_on_table(*fine.position[:2])
            and fine.position[2] < table.table_contact_z - 1e-9
        ):
            valid = False
        if flight.status == 'unsupported_regime':
            raise UnsupportedRegime(flight.error or 'Unsupported geometry replay')
        valid = valid and flight.status != 'net_hit' and flight.final.time >= duration - 1e-7
        crossings = [
            event.net_clearance_m
            for event in flight.events
            if event.kind in ('net_crossing', 'net_hit')
            and abs(event.state.position[1]) <= table.net_half_width + table.ball_radius
        ]
        if crossings:
            clearance = min(crossings)
            valid = valid and clearance >= self.config.min_net_clearance
        return valid, clearance


def _search_core(
    launch_position,
    target: ShotTarget,
    *,
    config: SearchConfig = SearchConfig(),
    aerodynamics: Any | None = Aerodynamics(),
    table: TableGeometry | None = None,
    warm_start: ShotCandidate | None = None,
    trace: list[dict] | None = None,
) -> SearchResult:
    """Multi-start constrained search over launch velocity/spin and elapsed time.

    Pure flight is the default (table=None): no collision detection or filtering.
    Optional legacy geometry is opt-in only. With a supplied table, contacts
    before arrival invalidate a candidate; arrival at first table contact is
    allowed (pre-impact state). No bounce is ever propagated. Geometry follows
    the forward predictor's approximate net-plane/table model.

    Return immediately when a valid finer replay meets every explicit target
    tolerance, interrupting the optimizer and all remaining starts. Missing
    tolerances do not imply success; objective scales are not tolerances.

    Budgets cooperatively bound coarse objective evaluations, NOT a hard
    real-time deadline. Finer replay and geometry checks happen within each
    evaluation and can overrun the wall budget by one evaluation.
    """
    if config.gradient_mode == 'backprop':
        from ping_pong_sim.physics.flight_gradients import (
            record_flight,
            recorded_loss_gradient,
            validate_backend,
        )

        validate_backend(aerodynamics)
    position = _vector(launch_position)
    started = time.monotonic()
    cfg = config
    schedule = cfg.timestep_schedule or (cfg.dt,)
    stage = 0
    current_dt = schedule[0]

    class RefineStage(Exception):
        def __init__(self, x, reason):
            self.x = np.array(x, copy=True)
            self.reason = reason

    lo, hi = cfg.time_bounds
    span = hi - lo
    scales = np.array([cfg.max_speed] * 3 + [cfg.max_spin] * 3 + [span])
    offset = np.array([0.0] * 6 + [lo])
    bounds = [(-1.0, 1.0)] * 6 + [(0.0, 1.0)]
    best = None
    evaluations = completed = rejected = unsupported = 0
    gradient_evaluations = 0
    termination = 'finished'
    optimizer_reports = []
    cache_x = None
    cache_value = None
    # Search-local, exact-input LRU. Keep memory bounded even for long searches;
    # no recordings are shared across targets, dynamics, or search configurations.
    flight_cache = OrderedDict()

    def recorded_entry(x):
        key = tuple(x)
        if key not in flight_cache:
            launch, duration = decode(x)
            record = record_flight(launch, duration, aerodynamics=aerodynamics, dt=current_dt)
            # Recorded forward flight, lazy scaled gradient, verified objective.
            flight_cache[key] = [record, None, None]
            if len(flight_cache) > 8:
                flight_cache.popitem(last=False)
        flight_cache.move_to_end(key)
        return flight_cache[key]

    trace_costs = {} if trace is not None else None
    iteration = 0

    def record_trace(event, x, cost):
        if trace is not None:
            trace.append(
                dict(
                    event=event,
                    elapsed_ms=1000 * (time.monotonic() - started),
                    evaluations=evaluations,
                    gradient_evaluations=gradient_evaluations,
                    iteration=iteration,
                    start=completed,
                    cost=cost,
                    dt=current_dt,
                    stage=stage,
                    best_cost=best.cost if best is not None else None,
                    best_errors=dict(best.errors) if best is not None else None,
                    x=np.asarray(x).tolist(),
                )
            )

    def iteration_callback(x):
        nonlocal iteration
        iteration += 1
        # Never run a new rollout from instrumentation: SLSQP already evaluated x.
        record_trace('iteration', x, trace_costs.get(tuple(x)) if trace_costs is not None else None)
        if cfg.timestep_schedule and iteration >= cfg.max_iterations:
            raise _BudgetExpired('iteration_budget')

    def decode(x):
        values = np.asarray(x) * scales + offset
        return BallState(position, values[:3], values[3:6]), float(values[6])

    def inequalities(x):
        launch, duration = decode(x)
        return np.array(
            [
                1 - np.dot(launch.velocity, launch.velocity) / cfg.max_speed**2,
                1 - np.dot(launch.spin, launch.spin) / cfg.max_spin**2,
            ]
        )

    def inequality_jacobian(x):
        jac = np.zeros((2, 7))
        jac[0, :3] = -2 * np.asarray(x)[:3]
        jac[1, 3:6] = -2 * np.asarray(x)[3:6]
        return jac

    def objective_jacobian(x):
        nonlocal gradient_evaluations
        if time.monotonic() - started >= cfg.wall_time_s:
            raise _BudgetExpired('time_budget')
        entry = recorded_entry(x)
        if entry[1] is None:
            gradient = recorded_loss_gradient(entry[0], target)
            gradient_evaluations += 1
            if not np.isfinite(gradient).all():
                raise FloatingPointError('Nonfinite backprop gradient')
            entry[1] = gradient * scales
        # Do not expose the cached array to mutation by an optimizer/caller.
        return entry[1].copy()

    verifier = _CandidateVerifier(target, cfg, aerodynamics, table)

    def objective(x):
        nonlocal evaluations, rejected, unsupported, best, cache_x, cache_value
        if cache_x is not None and np.array_equal(x, cache_x):
            return cache_value
        if cfg.gradient_mode == 'backprop':
            entry = flight_cache.get(tuple(x))
            if entry is not None and entry[2] is not None:
                flight_cache.move_to_end(tuple(x))
                return entry[2]
        if evaluations >= cfg.max_evaluations:
            raise _BudgetExpired('evaluation_budget')
        if time.monotonic() - started >= cfg.wall_time_s:
            raise _BudgetExpired('time_budget')
        evaluations += 1
        launch, duration = decode(x)
        refinement_errors = {}
        try:
            if cfg.gradient_mode == 'backprop':
                coarse = recorded_entry(x)[0].arrival
            else:
                coarse = predict_states(
                    launch, [duration], aerodynamics=aerodynamics, dt=current_dt
                )[0]
            cost, errors, coarse_errors = score_state(coarse, duration, target)
            refinement_errors = errors.copy()
            if not math.isfinite(cost):
                raise FloatingPointError('Nonfinite objective')
            # Preserve only genuinely feasible, finer-replayed candidates. Skip
            # expensive fine replay on exploratory probes (e.g. finite-difference
            # perturbations) that cannot beat the current best candidate, unless
            # their coarse errors meet every tolerance and need verification.
            if np.min(inequalities(x)) >= -1e-9 and (
                best is None or cost < best.cost * 1.02 + 1e-6 or _target_met(target, errors)
            ):
                candidate = verifier.verify(launch, duration, coarse_errors)
                # A target hit wins even when an earlier lower aggregate cost
                # misses one explicit tolerance.
                if candidate is not None and (
                    _target_met(target, candidate.errors)
                    or best is None
                    or candidate.cost < best.cost
                ):
                    best = candidate
                elif candidate is None:
                    rejected += 1
        except UnsupportedRegime:
            unsupported += 1
            cost = 1e30
        except (FloatingPointError, OverflowError):
            rejected += 1
            cost = 1e30
        cache_x = np.array(x, copy=True)
        cache_value = cost
        if cfg.gradient_mode == 'backprop':
            entry = flight_cache.get(tuple(x))
            if entry is not None:
                entry[2] = cost
        if trace is not None:
            trace_costs[tuple(x)] = cost
            record_trace('evaluation', x, cost)
        if best is not None and _target_met(target, best.errors):
            raise _TargetMet
        if cfg.timestep_schedule and stage < len(schedule) - 1 and np.min(inequalities(x)) >= -1e-9:
            goals = [
                (f.name, getattr(target, f.name))
                for f in fields(target)
                if getattr(target, f.name) is not None
            ]
            multiplier = (
                cfg.refinement_tolerance_multipliers[stage]
                if cfg.refinement_tolerance_multipliers
                else cfg.refinement_tolerance_multiplier
            )
            if goals and all(
                g.tolerance is not None
                and k in refinement_errors
                and abs(refinement_errors[k]) <= multiplier * g.tolerance
                for k, g in goals
            ):
                raise RefineStage(x, 'near_tolerances')
        return cost

    def _project_bounds(velocity, spin):
        for vector, limit in ((velocity, cfg.max_speed), (spin, cfg.max_spin)):
            norm = float(np.linalg.norm(vector))
            if norm > limit:
                vector *= limit / norm

    def _build_seed(index, duration):
        velocity, spin = _initial_launch_vectors(
            position,
            target,
            cfg,
            aerodynamics,
            index=index,
            duration=duration,
        )
        _project_bounds(velocity, spin)
        # Compensate aerodynamic drag and Magnus deflection with up to two fast
        # coarse shooting steps so position-targeted seeds do not start far short.
        if (
            aerodynamics is not None
            and target.position is not None
            and evaluations < cfg.max_evaluations
            and time.monotonic() - started < cfg.wall_time_s
        ):
            dt_seed = max(current_dt, 0.01)
            for _ in range(2):
                if time.monotonic() - started >= cfg.wall_time_s:
                    break
                try:
                    pred = predict_states(
                        BallState(position, velocity, spin),
                        [duration],
                        aerodynamics=aerodynamics,
                        dt=dt_seed,
                    )[0]
                except (UnsupportedRegime, FloatingPointError, OverflowError):
                    break
                pos_err = target.position.value - pred.position
                velocity = velocity + pos_err / duration
                _project_bounds(velocity, spin)
                if float(np.linalg.norm(pos_err)) < 1e-3:
                    break
        return np.r_[velocity, spin, duration]

    seed_specs = []
    if warm_start is not None:
        velocity = np.array(warm_start.launch.velocity, copy=True)
        spin = np.array(warm_start.launch.spin, copy=True)
        _project_bounds(velocity, spin)
        seed_specs.append(('warm', np.r_[velocity, spin, np.clip(warm_start.duration, lo, hi)]))
    times = np.linspace(lo + 0.1 * span, hi - 0.1 * span, cfg.starts)
    if target.arrival_time is not None:
        times[0] = np.clip(target.arrival_time.value, lo, hi)
    for index, duration in enumerate(times):
        seed_specs.append(('generated', (index, float(duration))))
    try:
        for kind, spec in seed_specs:
            seed = spec if kind == 'warm' else _build_seed(*spec)
            x0 = np.clip((seed - offset) / scales, [-1.0] * 6 + [0.0], [1.0] * 7)
            while True:
                try:
                    objective(x0)
                    constraints = {'type': 'ineq', 'fun': inequalities}
                    gradient_options = {}
                    if trace is not None or cfg.timestep_schedule:
                        gradient_options['callback'] = iteration_callback
                    if cfg.gradient_mode == 'backprop':
                        constraints['jac'] = inequality_jacobian
                        gradient_options['jac'] = objective_jacobian
                    remaining = (
                        cfg.max_iterations - iteration
                        if cfg.timestep_schedule
                        else cfg.max_iterations
                    )
                    if remaining <= 0:
                        raise _BudgetExpired('iteration_budget')
                    if cfg.optimizer == 'projected_gradient':
                        from ping_pong_sim.planning.projected_gradient import minimize_projected

                        result = minimize_projected(
                            objective,
                            objective_jacobian,
                            x0,
                            learning_rate=cfg.learning_rate,
                            max_iterations=remaining,
                            tolerance=cfg.gradient_tolerance,
                            callback=iteration_callback
                            if trace is not None or cfg.timestep_schedule
                            else None,
                        )
                    else:
                        result = minimize(
                            objective,
                            x0,
                            method='SLSQP',
                            bounds=bounds,
                            **gradient_options,
                            constraints=[constraints],
                            options={'maxiter': remaining, 'ftol': 1e-9, 'eps': 1e-5},
                        )
                    optimizer_reports.append(
                        f'success={result.success}; status={result.status}; {result.message}'
                    )
                    objective(result.x)
                    if stage < len(schedule) - 1:
                        # A stalled/converged coarse solve still gets finer resolution.
                        next_x = result.x
                        if best is not None:
                            values = np.r_[best.launch.velocity, best.launch.spin, best.duration]
                            next_x = (values - offset) / scales
                        raise RefineStage(next_x, 'optimizer_finished')
                    completed += 1
                    break
                except RefineStage as refinement:
                    stage += 1
                    current_dt = schedule[stage]
                    x0 = refinement.x
                    # No cached loss, recording or gradient crosses a stage boundary.
                    cache_x = cache_value = None
                    flight_cache.clear()
                    if trace_costs is not None:
                        trace_costs.clear()
                    optimizer_reports.append(
                        f'refine stage={stage}; dt={current_dt}; reason={refinement.reason}'
                    )
                    record_trace('refinement', x0, None)
    except _TargetMet:
        termination = 'target_met'
    except _BudgetExpired as exc:
        termination = str(exc)
    elapsed = time.monotonic() - started
    if best is None:
        status = (
            'unsupported_regime'
            if unsupported > 0 and unsupported == evaluations
            else 'no_valid_candidate'
        )
        message = 'No verified candidate found; this is not proof of infeasibility.'
    else:
        met = _target_met(target, best.errors)
        status = 'target_met' if met else 'best_effort'
        message = (
            'Verified under the configured free-flight model, not physical or arm feasibility.'
        )
    return SearchResult(
        status,
        best,
        termination,
        evaluations,
        elapsed,
        completed,
        rejected,
        message,
        tuple(optimizer_reports),
        gradient_evaluations,
    )
