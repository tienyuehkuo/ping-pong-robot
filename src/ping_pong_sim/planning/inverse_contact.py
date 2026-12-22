"""Analytical fixed-contact inversion of the explicit rigid sphere/plane law.

World-frame API, impulse-aligned internal basis. No trajectory, arm feasibility,
material fitting, speed-dependent restitution, or approximate-target search.
"""

from dataclasses import dataclass
import math
import numpy as np

from ping_pong_sim.physics.surface_contact import (
    BallProperties,
    ContactLaw,
    SurfaceContact,
    ContactResult,
    predict_contact,
    _vector,
)


@dataclass(frozen=True)
class InverseContactResult:
    status: str
    reason: str
    surface: SurfaceContact | None = None
    replay: ContactResult | None = None
    frame: np.ndarray | None = None
    velocity_error: float | None = None
    spin_error: float | None = None

    def __post_init__(self):
        if self.frame is not None:
            a = np.array(self.frame, dtype=float, copy=True)
            a.setflags(write=False)
            object.__setattr__(self, 'frame', a)


def impulse_frame(impulse, incoming_velocity):
    """Columns are right-handed world axes; local components = frame.T @ x.

    First axis follows impulse. Second follows the transverse incoming velocity
    when well-conditioned; parallel/antiparallel shots use a Cartesian fallback.
    The fallback is a coordinate choice, not a physical preferred direction.
    """
    j = _vector(impulse, 'impulse')
    v = _vector(incoming_velocity, 'incoming_velocity')
    length = math.hypot(*j)
    if length == 0 or not math.isfinite(length):
        raise ValueError('Frame requires a finite nonzero impulse magnitude')
    e1 = j / length
    speed = math.hypot(*v)
    if not math.isfinite(speed):
        raise ValueError('Incoming velocity magnitude exceeded floating-point range')
    scale = max(1.0, speed)
    reference = v / scale
    transverse = reference - np.dot(reference, e1) * e1
    if math.hypot(*transverse) < 1e-8:
        reference = np.eye(3)[int(np.argmin(np.abs(e1)))]
        transverse = reference - np.dot(reference, e1) * e1
    e2 = transverse / math.hypot(*transverse)
    e3 = np.cross(e1, e2)
    return np.column_stack((e1, e2, e3))


def solve_contact(
    velocity,
    spin,
    target_velocity,
    target_spin,
    law: ContactLaw,
    ball: BallProperties = BallProperties(),
    *,
    velocity_tolerance=1e-8,
    spin_tolerance=1e-6,
):
    """Return one canonical exact-target impact, checked by forward replay.

    Tolerances are absolute SI output errors, not optimizer weights. A target
    within both tolerances of unchanged state returns 'no_impact' with no surface
    (orientation is undetermined), not an invented racket hit.

    'incompatible' rejects the exact target under this constant-coefficient
    model (with numerical slack); it does NOT prove that no nearby target meets
    the output tolerances. 'verification_failed' is numerical
    failure, not an impossibility proof. Invalid/nonfinite inputs raise ValueError.
    The solution stops tangential slip at separation; saturated sliding admits
    additional solutions which are not enumerated. No arm/speed limits are tested.
    """
    if not isinstance(law, ContactLaw) or not isinstance(ball, BallProperties):
        raise ValueError('Expected ContactLaw and BallProperties')
    for value in (velocity_tolerance, spin_tolerance):
        if not math.isfinite(value) or value <= 0:
            raise ValueError('Output tolerances must be finite and positive')
    with np.errstate(over='raise', invalid='raise', divide='raise'):
        try:
            return _solve(
                velocity,
                spin,
                target_velocity,
                target_spin,
                law,
                ball,
                velocity_tolerance,
                spin_tolerance,
            )
        except (FloatingPointError, OverflowError, ZeroDivisionError) as exc:
            raise ValueError('Inverse contact exceeded floating-point range') from exc


def _solve(velocity, spin, target_velocity, target_spin, law, ball, vt, wt):
    v, w, goal_v, goal_w = [
        _vector(x, name)
        for x, name in (
            (velocity, 'velocity'),
            (spin, 'spin'),
            (target_velocity, 'target_velocity'),
            (target_spin, 'target_spin'),
        )
    ]
    dv, dw = goal_v - v, goal_w - w
    dv_size, dw_size = math.hypot(*dv), math.hypot(*dw)
    if dv_size <= vt and dw_size <= wt:
        return InverseContactResult(
            'no_impact',
            'Target is unchanged within output tolerances',
            velocity_error=dv_size,
            spin_error=dw_size,
        )
    j = ball.mass * dv
    magnitude = math.hypot(*j)
    if magnitude == 0:
        return InverseContactResult('incompatible', 'Spin change requires nonzero impulse')
    frame = impulse_frame(j, v)
    local_dw = frame.T @ dw
    if abs(local_dw[0]) > wt:
        return InverseContactResult(
            'incompatible', 'Spin change has an impulse-parallel component', frame=frame
        )
    factor = ball.inertia / (ball.radius * magnitude)
    n2, n3 = factor * local_dw[2], -factor * local_dw[1]
    transverse_squared = n2 * n2 + n3 * n3
    # Only clamp floating-point roundoff; do not turn a tangential-only impulse
    # into an artificial finite normal collision using an output tolerance.
    if transverse_squared > 1 + 64 * np.finfo(float).eps:
        return InverseContactResult(
            'incompatible', 'Required torque exceeds sphere contact lever arm', frame=frame
        )
    n1 = math.sqrt(max(0.0, 1 - transverse_squared))
    if n1 == 0:
        return InverseContactResult(
            'incompatible', 'Nonzero impact requires positive normal impulse', frame=frame
        )
    n = frame @ np.array([n1, n2, n3])
    n /= math.hypot(*n)
    jn = float(np.dot(j, n))
    jt = j - jn * n
    jt_size = math.hypot(*jt)
    available = law.friction * jn
    if jt_size > available + 64 * np.finfo(float).eps * magnitude:
        return InverseContactResult(
            'incompatible', 'Required tangential impulse exceeds Coulomb limit', frame=frame
        )
    inverse_mass = 1 / ball.mass + ball.radius**2 / ball.inertia
    r = -ball.radius * n
    # Canonical solution: initial slip = -inverse_mass * jt, final slip = 0.
    # The spin cross r term is tangential by construction.
    u = v + np.cross(w, r) + inverse_mass * jt + (jn / (ball.mass * (1 + law.restitution))) * n
    surface = SurfaceContact(normal=n, velocity=u)
    replay = predict_contact(v, w, surface, law, ball)
    ve = math.hypot(*(replay.velocity - goal_v))
    we = math.hypot(*(replay.spin - goal_w))
    ok = ve <= vt and we <= wt and replay.normal_impulse > 0
    return InverseContactResult(
        'solved' if ok else 'verification_failed',
        'Canonical stopping solution verified'
        if ok
        else 'Forward replay did not meet output tolerances',
        surface,
        replay,
        frame,
        ve,
        we,
    )
