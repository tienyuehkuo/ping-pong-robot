"""Instantaneous sphere/plane impact with prescribed surface motion.

Shared mechanics, NOT calibrated table/rubber material physics. SI/world frame.
The caller locates the impact; this module does not detect collisions.
"""

from dataclasses import dataclass
import math
import numpy as np

from ping_pong_sim.physics.ball_physics import MASS, RADIUS, INERTIA


def _vector(value, name):
    result = np.array(value, dtype=float, copy=True)
    if result.shape != (3,) or not np.isfinite(result).all():
        raise ValueError(f'{name} must be a finite 3-vector')
    result.setflags(write=False)
    return result


@dataclass(frozen=True)
class BallProperties:
    """Isotropic sphere inertia; defaults approximate a thin-shell ping-pong ball."""

    mass: float = MASS
    radius: float = RADIUS
    inertia: float = INERTIA

    def __post_init__(self):
        for name in ('mass', 'radius', 'inertia'):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')


@dataclass(frozen=True)
class ContactLaw:
    """Effective normal restitution and kinetic Coulomb friction at this impact.

    Coefficients are explicit, not universal material defaults. Once slip stops,
    no additional tangential impulse is needed in this uncoupled rigid model.
    There is therefore no independently identifiable static-friction coefficient.
    """

    restitution: float
    friction: float

    def __post_init__(self):
        if not math.isfinite(self.restitution) or not 0 <= self.restitution <= 1:
            raise ValueError('restitution must be finite and in [0, 1]')
        if not math.isfinite(self.friction) or self.friction < 0:
            raise ValueError('friction must be finite and nonnegative')


@dataclass(frozen=True)
class SurfaceContact:
    """Local plane at an already located contact, no surface recoil.

    normal points from surface toward ball center and must be unit length.
    velocity is that of a surface reference point; contact_offset points from
    that reference to the surface contact point. Angular velocity is world-frame.
    The resulting contact-point velocity and normal are frozen during impact.
    """

    normal: tuple = (0.0, 0.0, 1.0)
    velocity: tuple = (0.0, 0.0, 0.0)
    angular_velocity: tuple = (0.0, 0.0, 0.0)
    contact_offset: tuple = (0.0, 0.0, 0.0)

    def __post_init__(self):
        for name in ('normal', 'velocity', 'angular_velocity', 'contact_offset'):
            object.__setattr__(self, name, _vector(getattr(self, name), name))
        length = float(np.linalg.norm(self.normal))
        if not math.isclose(length, 1.0, rel_tol=0.0, abs_tol=1e-10):
            raise ValueError('normal must be unit length')
        object.__setattr__(self, 'normal', _vector(self.normal / length, 'normal'))
        # Check derived motion too, before it can reach the impulse solver.
        self.point_velocity

    @property
    def point_velocity(self):
        return _vector(
            self.velocity + np.cross(self.angular_velocity, self.contact_offset),
            'surface contact-point velocity',
        )


@dataclass(frozen=True)
class ContactResult:
    velocity: np.ndarray
    spin: np.ndarray
    impulse: np.ndarray
    normal_impulse: float
    tangential_impulse: np.ndarray
    surface_velocity: np.ndarray
    normal_velocity_before: float
    normal_velocity_after: float
    slip_before: np.ndarray
    slip_after: np.ndarray
    regime: str
    ball_energy_change: float
    relative_energy_change: float

    def __post_init__(self):
        for name in (
            'velocity',
            'spin',
            'impulse',
            'tangential_impulse',
            'surface_velocity',
            'slip_before',
            'slip_after',
        ):
            object.__setattr__(self, name, _vector(getattr(self, name), name))
        for name in (
            'normal_impulse',
            'normal_velocity_before',
            'normal_velocity_after',
            'ball_energy_change',
            'relative_energy_change',
        ):
            if not math.isfinite(getattr(self, name)):
                raise ValueError(f'Nonfinite contact result: {name}')


def predict_contact(
    velocity,
    spin,
    surface: SurfaceContact,
    law: ContactLaw,
    ball: BallProperties = BallProperties(),
) -> ContactResult:
    """Resolve one impact, with no gravity/aerodynamics during contact.

    Slip obeys d(slip)/d(J_t) = 1/m + R^2/I. While sliding, tangential
    impulse opposes slip and is limited by mu*J_n; stop accumulating at zero
    slip. This is the closed-form solution of that uncoupled impulse evolution,
    not a model of rubber deformation or a static-cone endpoint guess.

    Nonapproaching contacts return no_impact unchanged. This is an impact map,
    not a resting-contact solver; even e=0 does not simulate subsequent support.
    relative_energy_change uses a frame translating at the frozen local surface
    point velocity, NOT total ball/racket energy or a rotating-frame energy.
    """
    with np.errstate(over='raise', invalid='raise', divide='raise'):
        try:
            return _resolve_contact(velocity, spin, surface, law, ball)
        except (FloatingPointError, OverflowError, ZeroDivisionError) as exc:
            raise ValueError('Contact calculation exceeded floating-point range') from exc


def _resolve_contact(velocity, spin, surface, law, ball):
    v = _vector(velocity, 'velocity')
    w = _vector(spin, 'spin')
    n, u = surface.normal, surface.point_velocity
    r = -ball.radius * n
    relative = v - u
    un = float(np.dot(relative, n))
    contact = relative + np.cross(w, r)
    slip = contact - np.dot(contact, n) * n
    slip_speed = float(np.linalg.norm(slip))
    if not math.isfinite(un) or not math.isfinite(slip_speed):
        raise ValueError('Relative contact velocity exceeded floating-point range')
    jn = 0.0
    tangent = np.zeros(3)
    regime = 'no_impact'
    if un < 0:
        jn = -ball.mass * (1 + law.restitution) * un
        inverse_tangent_mass = 1 / ball.mass + ball.radius**2 / ball.inertia
        if not math.isfinite(inverse_tangent_mass) or inverse_tangent_mass <= 0:
            raise ValueError('Contact effective mass exceeded floating-point range')
        stopping_impulse = slip_speed / inverse_tangent_mass
        available_impulse = law.friction * jn
        if slip_speed == 0:
            regime = 'sticking'
        else:
            magnitude = min(stopping_impulse, available_impulse)
            tangent = -magnitude * (slip / slip_speed)
            regime = 'sliding_to_sticking' if stopping_impulse <= available_impulse else 'sliding'
    impulse = jn * n + tangent
    out_v = v + impulse / ball.mass
    out_w = w + np.cross(r, impulse) / ball.inertia
    out_contact = out_v - u + np.cross(out_w, r)
    out_slip = out_contact - np.dot(out_contact, n) * n
    # Work-energy identity avoids subtracting two large kinetic energies.
    angular_impulse = np.cross(r, impulse)
    delta = (
        np.dot(v, impulse)
        + np.dot(impulse, impulse) / (2 * ball.mass)
        + np.dot(w, angular_impulse)
        + np.dot(angular_impulse, angular_impulse) / (2 * ball.inertia)
    )
    return ContactResult(
        velocity=out_v,
        spin=out_w,
        impulse=impulse,
        normal_impulse=float(jn),
        tangential_impulse=tangent,
        surface_velocity=u,
        normal_velocity_before=un,
        normal_velocity_after=float(np.dot(out_v - u, n)),
        slip_before=slip,
        slip_after=out_slip,
        regime=regime,
        ball_energy_change=float(delta),
        relative_energy_change=float(delta - np.dot(u, impulse)),
    )
