"""Standalone, simulator-independent forward ball-flight predictor.

Integrates 3D ball state (position, velocity, spin) in SI units using RK4 with
numerically refined event localization (net crossing/hit, table landing/bounce, target plane,
and floor contact). Has zero MuJoCo or Gazebo dependencies so the same module
can run inside the controller's inverse search and state estimator.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Sequence

import numpy as np

from ping_pong_sim.ball_physics import Aerodynamics, INERTIA, MASS, RADIUS
from ping_pong_sim.literature_models import UnsupportedRegime

GRAVITY = np.array([0.0, 0.0, -9.81], dtype=float)
DEFAULT_TABLE_RESTITUTION = math.exp(
    -math.pi * 0.05 / math.sqrt(1.0 - 0.05**2)
)  # ~0.85447, matching CONTACT_SOLREF="-100000000 -1000" underdamped reference.
DEFAULT_TABLE_FRICTION = 0.3


@dataclass(frozen=True)
class BallState:
    """World-frame ball state in SI units (m, m/s, rad/s, s)."""

    position: np.ndarray
    velocity: np.ndarray
    spin: np.ndarray
    time: float = 0.0

    def __post_init__(self) -> None:
        p = np.asarray(self.position, dtype=float).copy()
        v = np.asarray(self.velocity, dtype=float).copy()
        w = np.asarray(self.spin, dtype=float).copy()
        t = float(self.time)
        if p.shape != (3,) or v.shape != (3,) or w.shape != (3,):
            raise ValueError("position, velocity, and spin must be 3-vectors")
        if not (
            np.isfinite(p).all()
            and np.isfinite(v).all()
            and np.isfinite(w).all()
            and math.isfinite(t)
        ):
            raise ValueError("BallState fields must be finite")
        p.setflags(write=False)
        v.setflags(write=False)
        w.setflags(write=False)
        object.__setattr__(self, "position", p)
        object.__setattr__(self, "velocity", v)
        object.__setattr__(self, "spin", w)
        object.__setattr__(self, "time", t)

    def to_vector(self) -> np.ndarray:
        return np.concatenate((self.position, self.velocity, self.spin))

    @classmethod
    def from_vector(cls, vec: Sequence[float], time: float = 0.0) -> "BallState":
        arr = np.asarray(vec, dtype=float)
        if arr.shape != (9,):
            raise ValueError("Expected 9-element state vector [p(3), v(3), omega(3)]")
        return cls(arr[0:3], arr[3:6], arr[6:9], time=time)


@dataclass(frozen=True)
class TableGeometry:
    """Regulation ITTF table and net dimensions matching playground.py."""

    surface_z: float = 0.76
    half_length: float = 1.37
    half_width: float = 0.7625
    net_height: float = 0.1525
    net_half_width: float = 0.90
    net_half_thickness: float = 0.005
    floor_z: float = 0.0
    ball_radius: float = RADIUS

    def __post_init__(self) -> None:
        vals = (
            self.surface_z,
            self.half_length,
            self.half_width,
            self.net_height,
            self.net_half_width,
            self.net_half_thickness,
            self.floor_z,
            self.ball_radius,
        )
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("TableGeometry fields must be finite")
        if self.half_length <= 0 or self.half_width <= 0 or self.ball_radius <= 0:
            raise ValueError("Table dimensions and ball radius must be positive")
        if self.net_height < 0 or self.net_half_width < 0 or self.net_half_thickness < 0:
            raise ValueError("Net dimensions must be nonnegative")

    @property
    def table_contact_z(self) -> float:
        return self.surface_z + self.ball_radius

    @property
    def floor_contact_z(self) -> float:
        return self.floor_z + self.ball_radius

    @property
    def net_top_z(self) -> float:
        return self.surface_z + self.net_height

    @property
    def net_clear_z(self) -> float:
        return self.net_top_z + self.ball_radius

    def is_on_table(self, x: float, y: float) -> bool:
        return abs(x) <= self.half_length and abs(y) <= self.half_width

    def net_clearance(self, y: float, z: float) -> tuple[bool, float]:
        """Return (is_hit, clearance_above_net_m) at the x=0 net plane."""
        clearance = z - self.net_clear_z
        in_net_span = abs(y) <= (self.net_half_width + self.ball_radius)
        is_hit = in_net_span and clearance <= 0.0
        return is_hit, float(clearance)


@dataclass(frozen=True)
class TableBounceModel:
    """General 3D thin-shell rigid-body impulse table bounce (any 3D spin)."""

    restitution: float = DEFAULT_TABLE_RESTITUTION
    friction: float = DEFAULT_TABLE_FRICTION
    mass: float = MASS
    radius: float = RADIUS
    inertia: float = INERTIA

    def __post_init__(self) -> None:
        if not math.isfinite(self.restitution) or not (0.0 <= self.restitution <= 1.0):
            raise ValueError("restitution must be in [0, 1]")
        if not math.isfinite(self.friction) or self.friction < 0.0:
            raise ValueError("friction must be finite and nonnegative")
        if not all(math.isfinite(x) and x > 0 for x in (self.mass, self.radius, self.inertia)):
            raise ValueError("mass, radius, and inertia must be positive")

    def rebound(
        self, velocity: Sequence[float], spin: Sequence[float]
    ) -> tuple[np.ndarray, np.ndarray, dict[str, float | bool]]:
        """Compute post-bounce (velocity, spin, info) for an incoming ball (v_z < 0)."""
        v = np.asarray(velocity, dtype=float).copy()
        w = np.asarray(spin, dtype=float).copy()
        if v.shape != (3,) or w.shape != (3,) or not (
            np.isfinite(v).all() and np.isfinite(w).all()
        ):
            raise ValueError("Expected finite 3-vectors for velocity and spin")
        if v[2] >= 0.0:
            raise ValueError("Table rebound requires downward velocity (v_z < 0)")

        r_contact = np.array([0.0, 0.0, -self.radius], dtype=float)
        # Contact-point horizontal slip velocity: v_xy + (omega x r_contact)_xy
        slip = np.array(
            [
                v[0] - w[1] * self.radius,
                v[1] + w[0] * self.radius,
                0.0,
            ],
            dtype=float,
        )
        slip_speed = float(np.linalg.norm(slip))
        j_n = self.mass * (1.0 + self.restitution) * (-v[2])
        alpha = 1.0 + (self.mass * self.radius**2) / self.inertia
        j_stick = self.mass * slip_speed / alpha
        j_max = self.friction * j_n

        if slip_speed > 1e-12 and j_max > 0.0:
            sticking = j_stick <= j_max
            j_t = j_stick if sticking else j_max
            impulse_t = -j_t * (slip / slip_speed)
        else:
            sticking = True
            j_t = 0.0
            impulse_t = np.zeros(3, dtype=float)

        v_out = v + impulse_t / self.mass
        v_out[2] = -self.restitution * v[2]
        w_out = w + np.cross(r_contact, impulse_t) / self.inertia
        info: dict[str, float | bool] = {
            "restitution": float(self.restitution),
            "friction": float(self.friction),
            "normal_speed_m_s": float(-v[2]),
            "slip_speed_m_s": slip_speed,
            "sticking": sticking,
            "normal_impulse_N_s": float(j_n),
            "tangential_impulse_N_s": float(j_t),
        }
        return v_out, w_out, info


@dataclass(frozen=True)
class FlightEvent:
    """Numerically localized event along a forward-flight rollout."""

    kind: str
    state: BallState
    on_table: bool | None = None
    net_clearance_m: float | None = None
    post_bounce_state: BallState | None = None
    info: dict[str, Any] | None = None


@dataclass(frozen=True)
class FlightResult:
    """Structured output of a single forward-flight simulation."""

    initial: BallState
    final: BallState
    events: tuple[FlightEvent, ...]
    status: str
    steps: int
    error: str | None = None
    samples: tuple[BallState, ...] | None = None

    @property
    def bounces(self) -> tuple[FlightEvent, ...]:
        return tuple(e for e in self.events if e.kind == "table_bounce")

    @property
    def first_bounce(self) -> FlightEvent | None:
        for e in self.events:
            if e.kind == "table_bounce":
                return e
        return None

    @property
    def net_event(self) -> FlightEvent | None:
        for e in self.events:
            if e.kind in ("net_crossing", "net_hit"):
                return e
        return None

    @property
    def hit_net(self) -> bool:
        return any(e.kind == "net_hit" for e in self.events)


@dataclass(frozen=True)
class BatchFlightResult:
    """Vectorized free-flight rollout results for N launches."""

    position: np.ndarray  # (N, 3) final/landing position
    velocity: np.ndarray  # (N, 3) final/landing velocity
    spin: np.ndarray  # (N, 3) final/landing spin
    time: np.ndarray  # (N,) elapsed time to termination
    hit_table_plane: np.ndarray  # (N,) bool: crossed z = table_contact_z downward
    on_table: np.ndarray  # (N,) bool: crossed table plane inside table bounds
    hit_net: np.ndarray  # (N,) bool: hit net at x=0
    crossed_net: np.ndarray  # (N,) bool: crossed x=0
    net_clearance_m: np.ndarray  # (N,) float: clearance at x=0 (nan if never crossed)


def _state_derivative(
    vec: np.ndarray,
    aerodynamics: Any | None,
    gravity: np.ndarray,
    mass: float,
    inertia: float,
    aero_factor: float | None = None,
) -> np.ndarray:
    """Compute d/dt [p, v, omega] for a 9-element state vector."""
    v = vec[3:6]
    w = vec[6:9]
    if aerodynamics is None:
        return np.array(
            [v[0], v[1], v[2], gravity[0], gravity[1], gravity[2], 0.0, 0.0, 0.0],
            dtype=float,
        )

    if type(aerodynamics) is Aerodynamics:
        # Fast path mathematically identical to Aerodynamics.wrench(v, w).
        vx, vy, vz = float(v[0]), float(v[1]), float(v[2])
        wx, wy, wz = float(w[0]), float(w[1]), float(w[2])
        speed = math.sqrt(vx * vx + vy * vy + vz * vz)
        factor = (
            aero_factor
            if aero_factor is not None
            else 0.5 * aerodynamics.air_density * math.pi * RADIUS**2
        )
        drag_k = -factor * aerodynamics.drag_coefficient * speed
        fx = drag_k * vx
        fy = drag_k * vy
        fz = drag_k * vz

        cx = wy * vz - wz * vy
        cy = wz * vx - wx * vz
        cz = wx * vy - wy * vx
        cross_norm = math.sqrt(cx * cx + cy * cy + cz * cz)
        if speed > 1e-12 and cross_norm > 1e-12:
            spin_ratio = RADIUS * cross_norm / (speed * speed)
            cl = aerodynamics.lift_slope * spin_ratio
            if cl > aerodynamics.max_lift_coefficient:
                cl = aerodynamics.max_lift_coefficient
            lift_k = factor * cl * (speed * speed) / cross_norm
            fx += lift_k * cx
            fy += lift_k * cy
            fz += lift_k * cz

        inv_m = 1.0 / mass
        decay = -aerodynamics.spin_decay_per_second * INERTIA / inertia
        return np.array(
            [
                vx,
                vy,
                vz,
                fx * inv_m + gravity[0],
                fy * inv_m + gravity[1],
                fz * inv_m + gravity[2],
                decay * wx,
                decay * wy,
                decay * wz,
            ],
            dtype=float,
        )

    force, torque = aerodynamics.wrench(v, w)
    out = np.empty(9, dtype=float)
    out[0:3] = v
    out[3:6] = force / mass + gravity
    out[6:9] = torque / inertia
    return out


def _rk4_step(
    vec: np.ndarray,
    dt: float,
    aerodynamics: Any | None,
    gravity: np.ndarray,
    mass: float,
    inertia: float,
    aero_factor: float | None = None,
    *,
    record: list | None = None,
) -> np.ndarray:
    if aerodynamics is None:
        gx, gy, gz = float(gravity[0]), float(gravity[1]), float(gravity[2])
        px, py, pz, vx, vy, vz, wx, wy, wz = (float(x) for x in vec)
        h2 = 0.5 * dt * dt
        if record is not None:
            # The existing gravity-only fast path is analytical. Its backward
            # rule needs just the starting state, duration and gravity.
            record.append((vec, dt, gravity))
        return np.array(
            [
                px + vx * dt + gx * h2,
                py + vy * dt + gy * h2,
                pz + vz * dt + gz * h2,
                vx + gx * dt,
                vy + gy * dt,
                vz + gz * dt,
                wx,
                wy,
                wz,
            ],
            dtype=float,
        )

    if type(aerodynamics) is Aerodynamics:
        gx, gy, gz = float(gravity[0]), float(gravity[1]), float(gravity[2])
        inv_m = 1.0 / mass
        factor = (
            aero_factor
            if aero_factor is not None
            else 0.5 * aerodynamics.air_density * math.pi * RADIUS**2
        )
        drag_c = -factor * aerodynamics.drag_coefficient * inv_m
        lift_slope = aerodynamics.lift_slope
        cl_max = aerodynamics.max_lift_coefficient
        lift_scale = factor * inv_m
        decay = -aerodynamics.spin_decay_per_second * INERTIA / inertia
        sqrt = math.sqrt
        r_ball = RADIUS

        def _deriv(vx: float, vy: float, vz: float, wx: float, wy: float, wz: float):
            sp2 = vx * vx + vy * vy + vz * vz
            sp = sqrt(sp2)
            dk = drag_c * sp
            ax = dk * vx + gx
            ay = dk * vy + gy
            az = dk * vz + gz
            cx = wy * vz - wz * vy
            cy = wz * vx - wx * vz
            cz = wx * vy - wy * vx
            cn = sqrt(cx * cx + cy * cy + cz * cz)
            if sp > 1e-12 and cn > 1e-12:
                cl = lift_slope * (r_ball * cn / sp2)
                if cl > cl_max:
                    cl = cl_max
                lk = lift_scale * cl * sp2 / cn
                ax += lk * cx
                ay += lk * cy
                az += lk * cz
            return ax, ay, az, decay * wx, decay * wy, decay * wz

        px, py, pz, vx, vy, vz, wx, wy, wz = (float(x) for x in vec)
        h2 = 0.5 * dt
        h6 = dt / 6.0

        ax1, ay1, az1, dwx1, dwy1, dwz1 = _deriv(vx, vy, vz, wx, wy, wz)
        vx2, vy2, vz2 = vx + h2 * ax1, vy + h2 * ay1, vz + h2 * az1
        wx2, wy2, wz2 = wx + h2 * dwx1, wy + h2 * dwy1, wz + h2 * dwz1

        ax2, ay2, az2, dwx2, dwy2, dwz2 = _deriv(vx2, vy2, vz2, wx2, wy2, wz2)
        vx3, vy3, vz3 = vx + h2 * ax2, vy + h2 * ay2, vz + h2 * az2
        wx3, wy3, wz3 = wx + h2 * dwx2, wy + h2 * dwy2, wz + h2 * dwz2

        ax3, ay3, az3, dwx3, dwy3, dwz3 = _deriv(vx3, vy3, vz3, wx3, wy3, wz3)
        vx4, vy4, vz4 = vx + dt * ax3, vy + dt * ay3, vz + dt * az3
        wx4, wy4, wz4 = wx + dt * dwx3, wy + dt * dwy3, wz + dt * dwz3

        ax4, ay4, az4, dwx4, dwy4, dwz4 = _deriv(vx4, vy4, vz4, wx4, wy4, wz4)

        if record is not None:
            # Retain values ALREADY computed by the scalar fast path. One
            # allocation holds the three stage states and four RHS values.
            # No derivative calls, vectorized RK4, or second integration.
            working = np.array([
                [px+h2*vx, py+h2*vy, pz+h2*vz, vx2, vy2, vz2, wx2, wy2, wz2],
                [px+h2*vx2, py+h2*vy2, pz+h2*vz2, vx3, vy3, vz3, wx3, wy3, wz3],
                [px+dt*vx3, py+dt*vy3, pz+dt*vz3, vx4, vy4, vz4, wx4, wy4, wz4],
                [vx, vy, vz, ax1, ay1, az1, dwx1, dwy1, dwz1],
                [vx2, vy2, vz2, ax2, ay2, az2, dwx2, dwy2, dwz2],
                [vx3, vy3, vz3, ax3, ay3, az3, dwx3, dwy3, dwz3],
                [vx4, vy4, vz4, ax4, ay4, az4, dwx4, dwy4, dwz4],
            ], dtype=float)
            record.append((vec, dt, *working))

        return np.array(
            [
                px + h6 * (vx + 2.0 * vx2 + 2.0 * vx3 + vx4),
                py + h6 * (vy + 2.0 * vy2 + 2.0 * vy3 + vy4),
                pz + h6 * (vz + 2.0 * vz2 + 2.0 * vz3 + vz4),
                vx + h6 * (ax1 + 2.0 * ax2 + 2.0 * ax3 + ax4),
                vy + h6 * (ay1 + 2.0 * ay2 + 2.0 * ay3 + ay4),
                vz + h6 * (az1 + 2.0 * az2 + 2.0 * az3 + az4),
                wx + h6 * (dwx1 + 2.0 * dwx2 + 2.0 * dwx3 + dwx4),
                wy + h6 * (dwy1 + 2.0 * dwy2 + 2.0 * dwy3 + dwy4),
                wz + h6 * (dwz1 + 2.0 * dwz2 + 2.0 * dwz3 + dwz4),
            ],
            dtype=float,
        )

    k1 = _state_derivative(vec, aerodynamics, gravity, mass, inertia, aero_factor)
    k2 = _state_derivative(
        vec + 0.5 * dt * k1, aerodynamics, gravity, mass, inertia, aero_factor
    )
    k3 = _state_derivative(
        vec + 0.5 * dt * k2, aerodynamics, gravity, mass, inertia, aero_factor
    )
    k4 = _state_derivative(
        vec + dt * k3, aerodynamics, gravity, mass, inertia, aero_factor
    )
    if record is not None:
        record.append((vec, dt, vec + .5*dt*k1, vec + .5*dt*k2,
                       vec + dt*k3, k1, k2, k3, k4))
    return vec + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


def _bisect_event(
    vec_start: np.ndarray,
    dt: float,
    coord_idx: int,
    target_val: float,
    aerodynamics: Any | None,
    gravity: np.ndarray,
    mass: float,
    inertia: float,
    aero_factor: float | None,
    iterations: int = 24,
) -> tuple[float, np.ndarray]:
    """Find sub-step h in [0, dt] where vec(h)[coord_idx] == target_val."""
    lo = 0.0
    hi = dt
    f_lo = float(vec_start[coord_idx] - target_val)
    vec_mid = vec_start
    for _ in range(iterations):
        mid = 0.5 * (lo + hi)
        vec_mid = _rk4_step(
            vec_start, mid, aerodynamics, gravity, mass, inertia, aero_factor
        )
        f_mid = float(vec_mid[coord_idx] - target_val)
        if f_mid == 0.0:
            return mid, vec_mid
        if (f_lo > 0.0 and f_mid > 0.0) or (f_lo < 0.0 and f_mid < 0.0):
            lo = mid
            f_lo = f_mid
        else:
            hi = mid
    h_star = 0.5 * (lo + hi)
    vec_star = _rk4_step(
        vec_start, h_star, aerodynamics, gravity, mass, inertia, aero_factor
    )
    return h_star, vec_star


def _validate_dynamics(gravity, mass, inertia=INERTIA):
    g = np.asarray(gravity, dtype=float)
    if g.shape != (3,) or not np.isfinite(g).all():
        raise ValueError("gravity must be a finite 3-vector")
    if not all(math.isfinite(x) and x > 0 for x in (mass, inertia)):
        raise ValueError("mass and inertia must be positive and finite")
    return g


def predict_states(
    initial: BallState,
    times: Sequence[float],
    *,
    aerodynamics: Any | None = Aerodynamics(),
    dt: float = 0.001,
    gravity: Sequence[float] = GRAVITY,
    mass: float = MASS,
    inertia: float = INERTIA,
    record: list | None = None,
) -> tuple[BallState, ...]:
    """Integrate pure free flight and sample full states at absolute `times`.

    Optionally append per-step backward working to `record`. Recording uses the
    same integration kernel and arithmetic as the ordinary prediction; it only
    retains intermediate values. The default allocates no backward working.
    """
    if dt <= 0.0 or not math.isfinite(dt):
        raise ValueError("dt must be positive and finite")
    g = _validate_dynamics(gravity, mass, inertia)

    aero_factor = (
        0.5 * aerodynamics.air_density * math.pi * RADIUS**2
        if type(aerodynamics) is Aerodynamics
        else None
    )
    vec = initial.to_vector()
    now = initial.time
    results: list[BallState] = []
    for target in times:
        t_target = float(target)
        if not math.isfinite(t_target):
            raise ValueError("Prediction times must be finite")
        if t_target < now - 1e-12:
            raise ValueError("Prediction times must be nondecreasing and >= initial.time")
        while t_target - now > 1e-12:
            h = min(dt, t_target - now)
            vec = _rk4_step(vec, h, aerodynamics, g, mass, inertia, aero_factor, record=record)
            now += h
        results.append(BallState.from_vector(vec, time=now))
    return tuple(results)


def simulate_flight(
    initial: BallState,
    *,
    aerodynamics: Any | None = Aerodynamics(),
    table: TableGeometry = TableGeometry(),
    bounce_model: Any | None = TableBounceModel(),
    dt: float = 0.001,
    max_time: float = 2.0,
    max_bounces: int = 1,
    stop_on_bounce: bool = True,
    stop_on_net_hit: bool = True,
    stop_at_x: float | None = None,
    record_trajectory: bool = False,
    gravity: Sequence[float] = GRAVITY,
    mass: float = MASS,
    inertia: float = INERTIA,
) -> FlightResult:
    """Simulate ball flight with refined net-plane, table-bounce, target-plane, and floor events.

    Default behavior (`stop_on_bounce=True`, `max_bounces=1`) integrates to the
    numerically localized pre-bounce state on the table (or stops earlier on net hit / floor hit /
    `stop_at_x` / `max_time`). Set `stop_on_bounce=False` and `max_bounces >= 1`
    to chain `free flight -> table bounce -> post-bounce flight`.
    """
    if dt <= 0.0 or not math.isfinite(dt):
        raise ValueError("dt must be positive and finite")
    if max_time <= 0.0 or not math.isfinite(max_time):
        raise ValueError("max_time must be positive and finite")
    if isinstance(max_bounces, bool) or not isinstance(max_bounces, (int, np.integer)) or max_bounces < 0:
        raise ValueError("max_bounces must be a nonnegative integer")
    if stop_at_x is not None and not math.isfinite(stop_at_x):
        raise ValueError("stop_at_x must be finite when provided")

    g = _validate_dynamics(gravity, mass, inertia)

    aero_factor = (
        0.5 * aerodynamics.air_density * math.pi * RADIUS**2
        if type(aerodynamics) is Aerodynamics
        else None
    )

    vec = initial.to_vector()
    t0 = initial.time
    now = t0
    t_end = t0 + max_time
    events: list[FlightEvent] = []
    samples: list[BallState] | None = [initial] if record_trajectory else None
    steps = 0
    bounce_count = 0

    # Immediate geometry checks at t0.
    if vec[2] < table.floor_contact_z - 1e-12 or (
        vec[2] <= table.floor_contact_z + 1e-12 and vec[5] <= 0
    ):
        state_now = BallState.from_vector(vec, time=now)
        events.append(FlightEvent(kind="floor_hit", state=state_now, on_table=False))
        return FlightResult(
            initial=initial,
            final=state_now,
            events=tuple(events),
            status="out_of_bounds",
            steps=0,
            samples=tuple(samples) if samples is not None else None,
        )

    if stop_at_x is not None and abs(vec[0] - stop_at_x) <= 1e-12:
        event = FlightEvent(kind="target_plane", state=initial)
        return FlightResult(initial, initial, (event,), "ok", 0,
                            samples=tuple(samples) if samples is not None else None)

    if (
        abs(vec[2] - table.table_contact_z) <= 1e-12
        and vec[5] < 0.0
        and table.is_on_table(float(vec[0]), float(vec[1]))
    ):
        pre_state = BallState.from_vector(vec, time=now)
        if stop_on_bounce or bounce_model is None or max_bounces == 0:
            events.append(FlightEvent(kind="table_bounce", state=pre_state, on_table=True))
            return FlightResult(
                initial=initial,
                final=pre_state,
                events=tuple(events),
                status="ok",
                steps=0,
                samples=tuple(samples) if samples is not None else None,
            )
        try:
            v_post, w_post, b_info = bounce_model.rebound(vec[3:6], vec[6:9])
        except UnsupportedRegime as exc:
            return FlightResult(
                initial=initial,
                final=pre_state,
                events=tuple(events),
                status="unsupported_regime",
                steps=0,
                error=str(exc),
                samples=tuple(samples) if samples is not None else None,
            )
        vec = np.concatenate((vec[0:3], v_post, w_post))
        post_state = BallState.from_vector(vec, time=now)
        events.append(
            FlightEvent(
                kind="table_bounce",
                state=pre_state,
                on_table=True,
                post_bounce_state=post_state,
                info=b_info,
            )
        )
        bounce_count += 1

    # Track whether the ball can cross the net plane (avoid double-triggering right at x=0).
    net_cooldown = abs(vec[0]) <= 1e-12
    target_cooldown = stop_at_x is not None and abs(vec[0] - stop_at_x) <= 1e-12
    table_cooldown = False

    while now < t_end - 1e-12:
        h_step = min(dt, t_end - now)
        try:
            vec_next = _rk4_step(vec, h_step, aerodynamics, g, mass, inertia, aero_factor)
        except UnsupportedRegime as exc:
            return FlightResult(
                initial=initial,
                final=BallState.from_vector(vec, time=now),
                events=tuple(events),
                status="unsupported_regime",
                steps=steps,
                error=str(exc),
                samples=tuple(samples) if samples is not None else None,
            )
        steps += 1

        # Collect all candidate events in (0, h_step] and process the earliest one.
        candidates: list[tuple[float, str, np.ndarray]] = []

        # 1. Net plane crossing (x = 0)
        if not net_cooldown and (
            (vec[0] < 0.0 <= vec_next[0]) or (vec[0] > 0.0 >= vec_next[0])
        ):
            h_ev, v_ev = _bisect_event(
                vec, h_step, 0, 0.0, aerodynamics, g, mass, inertia, aero_factor
            )
            candidates.append((h_ev, "net", v_ev))

        # 2. Target plane crossing (x = stop_at_x)
        if (
            stop_at_x is not None
            and not target_cooldown
            and (
                (vec[0] < stop_at_x <= vec_next[0])
                or (vec[0] > stop_at_x >= vec_next[0])
            )
        ):
            h_ev, v_ev = _bisect_event(
                vec, h_step, 0, stop_at_x, aerodynamics, g, mass, inertia, aero_factor
            )
            candidates.append((h_ev, "target_plane", v_ev))

        # 3. Table top crossing from above (z = table_contact_z, moving downward)
        if (
            not table_cooldown
            and vec[2] >= table.table_contact_z - 1e-12
            and vec_next[2] < table.table_contact_z
        ):
            h_ev, v_ev = _bisect_event(
                vec,
                h_step,
                2,
                table.table_contact_z,
                aerodynamics,
                g,
                mass,
                inertia,
                aero_factor,
            )
            if v_ev[5] < 0.0 and table.is_on_table(float(v_ev[0]), float(v_ev[1])):
                candidates.append((h_ev, "table_bounce", v_ev))

        # 4. Floor crossing (z = floor_contact_z)
        if vec[2] >= table.floor_contact_z - 1e-12 and vec_next[2] < table.floor_contact_z:
            h_ev, v_ev = _bisect_event(
                vec,
                h_step,
                2,
                table.floor_contact_z,
                aerodynamics,
                g,
                mass,
                inertia,
                aero_factor,
            )
            candidates.append((h_ev, "floor_hit", v_ev))

        if not candidates:
            vec = vec_next
            now += h_step
            net_cooldown = False
            target_cooldown = False
            table_cooldown = False
            if samples is not None:
                samples.append(BallState.from_vector(vec, time=now))
            continue

        # Process the earliest event in this step.
        candidates.sort(key=lambda item: item[0])
        h_ev, ev_kind, v_ev = candidates[0]
        now += h_ev
        vec = v_ev
        ev_state = BallState.from_vector(vec, time=now)
        if samples is not None:
            samples.append(ev_state)

        if ev_kind == "net":
            is_hit, clearance = table.net_clearance(float(vec[1]), float(vec[2]))
            kind = "net_hit" if is_hit else "net_crossing"
            events.append(
                FlightEvent(
                    kind=kind,
                    state=ev_state,
                    net_clearance_m=clearance,
                )
            )
            net_cooldown = True
            if is_hit and stop_on_net_hit:
                return FlightResult(
                    initial=initial,
                    final=ev_state,
                    events=tuple(events),
                    status="net_hit",
                    steps=steps,
                    samples=tuple(samples) if samples is not None else None,
                )
            continue

        if ev_kind == "target_plane":
            events.append(FlightEvent(kind="target_plane", state=ev_state))
            return FlightResult(
                initial=initial,
                final=ev_state,
                events=tuple(events),
                status="ok",
                steps=steps,
                samples=tuple(samples) if samples is not None else None,
            )

        if ev_kind == "table_bounce":
            bounce_count += 1
            if stop_on_bounce or bounce_model is None or bounce_count > max_bounces:
                events.append(
                    FlightEvent(kind="table_bounce", state=ev_state, on_table=True)
                )
                return FlightResult(
                    initial=initial,
                    final=ev_state,
                    events=tuple(events),
                    status="ok",
                    steps=steps,
                    samples=tuple(samples) if samples is not None else None,
                )

            try:
                v_post, w_post, b_info = bounce_model.rebound(vec[3:6], vec[6:9])
            except UnsupportedRegime as exc:
                return FlightResult(
                    initial=initial,
                    final=ev_state,
                    events=tuple(events),
                    status="unsupported_regime",
                    steps=steps,
                    error=str(exc),
                    samples=tuple(samples) if samples is not None else None,
                )

            vec = np.concatenate((vec[0:3], v_post, w_post))
            vec[2] = table.table_contact_z
            post_state = BallState.from_vector(vec, time=now)
            events.append(
                FlightEvent(
                    kind="table_bounce",
                    state=ev_state,
                    on_table=True,
                    post_bounce_state=post_state,
                    info=b_info,
                )
            )
            if samples is not None:
                samples.append(post_state)
            table_cooldown = True
            net_cooldown = False
            target_cooldown = False
            if bounce_count >= max_bounces and stop_on_bounce:
                return FlightResult(
                    initial=initial,
                    final=post_state,
                    events=tuple(events),
                    status="ok",
                    steps=steps,
                    samples=tuple(samples) if samples is not None else None,
                )
            continue

        if ev_kind == "floor_hit":
            events.append(FlightEvent(kind="floor_hit", state=ev_state, on_table=False))
            status = "ok" if bounce_count > 0 else "out_of_bounds"
            return FlightResult(
                initial=initial,
                final=ev_state,
                events=tuple(events),
                status=status,
                steps=steps,
                samples=tuple(samples) if samples is not None else None,
            )

    final_state = BallState.from_vector(vec, time=now)
    events.append(FlightEvent(kind="max_time", state=final_state))
    return FlightResult(
        initial=initial,
        final=final_state,
        events=tuple(events),
        status="max_time",
        steps=steps,
        samples=tuple(samples) if samples is not None else None,
    )


def _batch_derivative(
    p: np.ndarray,
    v: np.ndarray,
    w: np.ndarray,
    aerodynamics: Aerodynamics | None,
    gravity: np.ndarray,
    mass: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    if aerodynamics is None:
        return (
            v,
            np.broadcast_to(gravity, v.shape).copy(),
            np.zeros_like(w),
        )
    speed2 = v[:, 0] * v[:, 0] + v[:, 1] * v[:, 1] + v[:, 2] * v[:, 2]
    speed = np.sqrt(speed2)
    factor = 0.5 * aerodynamics.air_density * math.pi * RADIUS**2
    inv_m = 1.0 / mass
    drag_k = (-factor * aerodynamics.drag_coefficient * inv_m) * speed

    # Inline cross product w x v (much faster than np.cross for (N, 3))
    cx = w[:, 1] * v[:, 2] - w[:, 2] * v[:, 1]
    cy = w[:, 2] * v[:, 0] - w[:, 0] * v[:, 2]
    cz = w[:, 0] * v[:, 1] - w[:, 1] * v[:, 0]
    cross_norm = np.sqrt(cx * cx + cy * cy + cz * cz)

    valid = (speed > 1e-12) & (cross_norm > 1e-12)
    safe_s2 = np.where(valid, speed2, 1.0)
    safe_cn = np.where(valid, cross_norm, 1.0)
    cl = np.minimum(
        aerodynamics.max_lift_coefficient,
        aerodynamics.lift_slope * (RADIUS * cross_norm / safe_s2),
    )
    lift_k = np.where(valid, factor * inv_m * cl * safe_s2 / safe_cn, 0.0)

    dv = np.empty_like(v)
    dv[:, 0] = drag_k * v[:, 0] + lift_k * cx + gravity[0]
    dv[:, 1] = drag_k * v[:, 1] + lift_k * cy + gravity[1]
    dv[:, 2] = drag_k * v[:, 2] + lift_k * cz + gravity[2]
    dw = -aerodynamics.spin_decay_per_second * w
    return v, dv, dw


def _batch_rk4_step(
    p: np.ndarray,
    v: np.ndarray,
    w: np.ndarray,
    dt: np.ndarray | float,
    aerodynamics: Aerodynamics | None,
    gravity: np.ndarray,
    mass: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    dp1, dv1, dw1 = _batch_derivative(p, v, w, aerodynamics, gravity, mass)
    half_dt = 0.5 * dt
    dp2, dv2, dw2 = _batch_derivative(
        p + half_dt * dp1, v + half_dt * dv1, w + half_dt * dw1, aerodynamics, gravity, mass
    )
    dp3, dv3, dw3 = _batch_derivative(
        p + half_dt * dp2, v + half_dt * dv2, w + half_dt * dw2, aerodynamics, gravity, mass
    )
    dp4, dv4, dw4 = _batch_derivative(
        p + dt * dp3, v + dt * dv3, w + dt * dw3, aerodynamics, gravity, mass
    )
    scale = dt / 6.0
    return (
        p + scale * (dp1 + 2.0 * dp2 + 2.0 * dp3 + dp4),
        v + scale * (dv1 + 2.0 * dv2 + 2.0 * dv3 + dv4),
        w + scale * (dw1 + 2.0 * dw2 + 2.0 * dw3 + dw4),
    )


def simulate_flight_batch(
    positions: np.ndarray,
    velocities: np.ndarray,
    spins: np.ndarray,
    *,
    aerodynamics: Aerodynamics | None = Aerodynamics(),
    table: TableGeometry = TableGeometry(),
    dt: float = 0.002,
    max_time: float = 1.5,
    gravity: Sequence[float] = GRAVITY,
    mass: float = MASS,
) -> BatchFlightResult:
    """Vectorized CPU free-flight rollout to first downward table-plane crossing.

    Designed for Step 2 inverse shot search: evaluates N candidate launches in
    parallel using vectorized NumPy RK4, with bisected refinement on both
    the x=0 net plane and the z=table_contact_z landing plane.
    """
    if aerodynamics is not None and type(aerodynamics) is not Aerodynamics:
        raise TypeError("simulate_flight_batch supports Aerodynamics or None")
    if dt <= 0.0 or not math.isfinite(dt):
        raise ValueError("dt must be positive and finite")
    if max_time <= 0.0 or not math.isfinite(max_time):
        raise ValueError("max_time must be positive and finite")

    p = np.asarray(positions, dtype=float).copy()
    v = np.asarray(velocities, dtype=float).copy()
    w = np.asarray(spins, dtype=float).copy()
    if p.ndim != 2 or p.shape[1] != 3 or v.shape != p.shape or w.shape != p.shape:
        raise ValueError("positions, velocities, and spins must have shape (N, 3)")
    if not (np.isfinite(p).all() and np.isfinite(v).all() and np.isfinite(w).all()):
        raise ValueError("Batch initial states must be finite")

    g = _validate_dynamics(gravity, mass)
    n = p.shape[0]
    t = np.zeros(n, dtype=float)
    active = np.ones(n, dtype=bool)
    hit_table_plane = np.zeros(n, dtype=bool)
    on_table = np.zeros(n, dtype=bool)
    hit_net = np.zeros(n, dtype=bool)
    crossed_net = np.zeros(n, dtype=bool)
    net_clearance = np.full(n, np.nan, dtype=float)

    z_contact = table.table_contact_z
    z_floor = table.floor_contact_z
    n_steps = int(math.ceil(max_time / dt))

    # Defer bisection to a single vectorized pass after stepping (avoids thousands
    # of tiny per-step bisection calls when N shots cross on different steps).
    net_p0 = np.empty_like(p)
    net_v0 = np.empty_like(v)
    net_w0 = np.empty_like(w)
    net_h = np.zeros(n, dtype=float)

    land_p0 = np.empty_like(p)
    land_v0 = np.empty_like(v)
    land_w0 = np.empty_like(w)
    land_h = np.zeros(n, dtype=float)

    for _ in range(n_steps):
        if not active.any():
            break
        idx = np.flatnonzero(active)
        p_a = p[idx]
        v_a = v[idx]
        w_a = w[idx]
        h = np.minimum(dt, max_time - t[idx])[:, None]
        p_n, v_n, w_n = _batch_rk4_step(p_a, v_a, w_a, h, aerodynamics, g, mass)

        # Record net-plane crossing step for deferred vectorized bisection.
        net_cross_mask = (~crossed_net[idx]) & (
            ((p_a[:, 0] < 0.0) & (p_n[:, 0] >= 0.0))
            | ((p_a[:, 0] > 0.0) & (p_n[:, 0] <= 0.0))
        )
        if net_cross_mask.any():
            nc = np.flatnonzero(net_cross_mask)
            g_idx = idx[nc]
            crossed_net[g_idx] = True
            net_p0[g_idx] = p_a[nc]
            net_v0[g_idx] = v_a[nc]
            net_w0[g_idx] = w_a[nc]
            net_h[g_idx] = h[nc, 0]

        # Record downward table-plane crossing step for deferred vectorized bisection.
        table_cross_mask = (p_a[:, 2] >= z_contact - 1e-12) & (p_n[:, 2] < z_contact)
        if table_cross_mask.any():
            tc = np.flatnonzero(table_cross_mask)
            g_idx = idx[tc]
            hit_table_plane[g_idx] = True
            land_p0[g_idx] = p_a[tc]
            land_v0[g_idx] = v_a[tc]
            land_w0[g_idx] = w_a[tc]
            land_h[g_idx] = h[tc, 0]
            active[g_idx] = False

        # Advance remaining active shots.
        still = ~table_cross_mask
        if still.any():
            st = np.flatnonzero(still)
            g_idx = idx[st]
            p[g_idx] = p_n[st]
            v[g_idx] = v_n[st]
            w[g_idx] = w_n[st]
            t[g_idx] += h[st, 0]
            done = (p_n[st, 2] <= z_floor) | (t[g_idx] >= max_time - 1e-12)
            if done.any():
                active[g_idx[done]] = False

    # Single vectorized bisection pass for all net crossings.
    net_idx = np.flatnonzero(crossed_net)
    if net_idx.size > 0:
        lo = np.zeros((net_idx.size, 1), dtype=float)
        hi = net_h[net_idx, None]
        p_sub = net_p0[net_idx]
        v_sub = net_v0[net_idx]
        w_sub = net_w0[net_idx]
        f_lo = p_sub[:, 0:1]
        for _ in range(16):
            mid = 0.5 * (lo + hi)
            pm, _, _ = _batch_rk4_step(p_sub, v_sub, w_sub, mid, aerodynamics, g, mass)
            same_sign = (f_lo * pm[:, 0:1]) > 0.0
            lo = np.where(same_sign, mid, lo)
            f_lo = np.where(same_sign, pm[:, 0:1], f_lo)
            hi = np.where(same_sign, hi, mid)
        h_net = 0.5 * (lo + hi)
        p_net, _, _ = _batch_rk4_step(p_sub, v_sub, w_sub, h_net, aerodynamics, g, mass)
        clr = p_net[:, 2] - table.net_clear_z
        net_clearance[net_idx] = clr
        in_span = np.abs(p_net[:, 1]) <= (table.net_half_width + table.ball_radius)
        hit_net[net_idx] = in_span & (clr <= 0.0)

    # Single vectorized bisection pass for all table-plane landings.
    land_idx = np.flatnonzero(hit_table_plane)
    if land_idx.size > 0:
        lo = np.zeros((land_idx.size, 1), dtype=float)
        hi = land_h[land_idx, None]
        p_sub = land_p0[land_idx]
        v_sub = land_v0[land_idx]
        w_sub = land_w0[land_idx]
        for _ in range(20):
            mid = 0.5 * (lo + hi)
            pm, _, _ = _batch_rk4_step(p_sub, v_sub, w_sub, mid, aerodynamics, g, mass)
            above = pm[:, 2:3] >= z_contact
            lo = np.where(above, mid, lo)
            hi = np.where(above, hi, mid)
        h_land = 0.5 * (lo + hi)
        p_land, v_land, w_land = _batch_rk4_step(
            p_sub, v_sub, w_sub, h_land, aerodynamics, g, mass
        )
        p[land_idx] = p_land
        v[land_idx] = v_land
        w[land_idx] = w_land
        t[land_idx] += h_land[:, 0]
        on_table[land_idx] = (np.abs(p_land[:, 0]) <= table.half_length) & (
            np.abs(p_land[:, 1]) <= table.half_width
        )

    return BatchFlightResult(
        position=p,
        velocity=v,
        spin=w,
        time=t,
        hit_table_plane=hit_table_plane,
        on_table=on_table,
        hit_net=hit_net,
        crossed_net=crossed_net,
        net_clearance_m=net_clearance,
    )
